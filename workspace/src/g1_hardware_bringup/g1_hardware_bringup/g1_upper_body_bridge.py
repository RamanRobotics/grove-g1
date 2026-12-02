#!/usr/bin/env python3
"""
g1_upper_body_bridge.py  (patched for payload / walking tests)
Joint-command interface for the Unitree G1 upper body (waist + arms) via the arm SDK
topic (/arm_sdk), while the built-in controller keeps balancing the legs.

Pure ROS 2 (unitree_ros2 messages), no unitree_sdk2py, so it does not conflict with
rmw_cyclonedds and can run next to g1_cmd_vel_bridge.py.

  Subscribes: /upper_body/joint_command   sensor_msgs/JointState
                  name + position [rad], optional effort [Nm] = feedforward torque
              /lowstate                   unitree_hg/LowState (robot measurements)
  Publishes:  /upper_body/joint_states    sensor_msgs/JointState (measured pose)
              /upper_body/joint_targets   sensor_msgs/JointState (sent q + feedforward tau)
              /arm_sdk                    unitree_hg/LowCmd (only while engaged)
  Services:   ~/engage    std_srvs/Trigger  take control of the arms (smooth ramp-in)
              ~/release   std_srvs/Trigger  hand the arms back to the robot (smooth ramp-out)

Changes vs. original:
  - EVERY upper-body joint of the chosen model is always commanded. Waist roll/pitch
    are no longer left at kp=0; unless allow_waist_roll_pitch:=true they are LOCKED
    at the pose measured on engage (commands for them are ignored).
  - Separate waist gains (waist_kp / waist_kd), stiffer than the arms by default.
  - Feedforward torque: fill JointState.effort (same length as name) to add a holding
    torque per joint, e.g. to carry a payload. Clamped to +-max_ff_tau and slewed at
    ff_tau_rate. Joints named in a command WITHOUT effort get feedforward 0.
  - Publishes the targets actually sent, so you can measure tracking error / sag.
  - ros2_control / MoveIt (joint_state_topic_hardware_interface):
      * commands accept URDF names too ("left_elbow_joint" == "left_elbow")
      * publish_urdf_joint_names:=true publishes joint_states/joint_targets with URDF
        names, which the hardware interface matches exactly
      * non-finite (NaN/inf) positions or efforts are dropped per joint. ros2_control
        command interfaces are NaN until a controller claims them, and clamp(NaN) would
        otherwise return the upper joint limit.

Usage (robot computer):
  source /opt/ros/foxy/setup.bash
  source ~/unitree_ros2/setup.sh
  python3 g1_upper_body_bridge.py --ros-args -p dof:=29   # MUST match your robot

Robot must be standing in Main Operation Control (R1+X), NOT debug mode.
"""

import math
import struct
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
from unitree_hg.msg import LowCmd, LowState

# G1 motor indices (unitree_hg). motor_cmd[29].q is the arm-SDK blend weight.
JOINTS_29DOF = {
    "waist_yaw": 12, "waist_roll": 13, "waist_pitch": 14,
    "left_shoulder_pitch": 15, "left_shoulder_roll": 16, "left_shoulder_yaw": 17,
    "left_elbow": 18, "left_wrist_roll": 19, "left_wrist_pitch": 20,
    "left_wrist_yaw": 21,
    "right_shoulder_pitch": 22, "right_shoulder_roll": 23, "right_shoulder_yaw": 24,
    "right_elbow": 25, "right_wrist_roll": 26, "right_wrist_pitch": 27,
    "right_wrist_yaw": 28,
}
# 23-DoF: single waist yaw, no wrist pitch/yaw.
JOINTS_23DOF = {k: v for k, v in JOINTS_29DOF.items()
                if k not in ("waist_roll", "waist_pitch",
                             "left_wrist_pitch", "left_wrist_yaw",
                             "right_wrist_pitch", "right_wrist_yaw")}
WEIGHT_INDEX = 29
URDF_SUFFIX = "_joint"   # Unitree URDF names = bridge names + "_joint"
WAIST_JOINTS = ("waist_yaw", "waist_roll", "waist_pitch")

# Approximate G1 joint limits [rad] from the official URDF. Verify against the URDF
# for your exact model; a safety margin is subtracted on top of these.
JOINT_LIMITS = {
    "waist_yaw": (-2.618, 2.618),
    "waist_roll": (-0.52, 0.52),
    "waist_pitch": (-0.52, 0.52),
    "left_shoulder_pitch": (-3.0892, 2.6704),
    "left_shoulder_roll": (-1.5882, 2.2515),
    "left_shoulder_yaw": (-2.618, 2.618),
    "left_elbow": (-1.0472, 2.0944),
    "left_wrist_roll": (-1.972, 1.972),
    "left_wrist_pitch": (-1.614, 1.614),
    "left_wrist_yaw": (-1.614, 1.614),
    "right_shoulder_pitch": (-3.0892, 2.6704),
    "right_shoulder_roll": (-2.2515, 1.5882),
    "right_shoulder_yaw": (-2.618, 2.618),
    "right_elbow": (-1.0472, 2.0944),
    "right_wrist_roll": (-1.972, 1.972),
    "right_wrist_pitch": (-1.614, 1.614),
    "right_wrist_yaw": (-1.614, 1.614),
}

# ---------- CRC (same result as Unitree's crc32_core, table-driven for speed) ----------
_POLY = 0x04C11DB7
_CRC_TABLE = []
for _i in range(256):
    _c = _i << 24
    for _ in range(8):
        _c = ((_c << 1) & 0xFFFFFFFF) ^ _POLY if _c & 0x80000000 else (_c << 1) & 0xFFFFFFFF
    _CRC_TABLE.append(_c)
# C layout of unitree_hg LowCmd without the trailing crc field: 250 uint32 words
_LOWCMD_FMT = "<2B2x" + "B3x5fI" * 35 + "4I"


def lowcmd_crc(cmd: LowCmd) -> int:
    vals = [cmd.mode_pr, cmd.mode_machine]
    for m in cmd.motor_cmd:
        vals += [m.mode, m.q, m.dq, m.tau, m.kp, m.kd, m.reserve]
    vals += list(cmd.reserve)
    raw = struct.pack(_LOWCMD_FMT, *vals)
    words = struct.unpack("<%dI" % (len(raw) // 4), raw)
    crc = 0xFFFFFFFF
    for b in struct.pack(">%dI" % len(words), *words):
        crc = ((crc << 8) & 0xFFFFFFFF) ^ _CRC_TABLE[((crc >> 24) ^ b) & 0xFF]
    return crc


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


class G1UpperBodyBridge(Node):
    IDLE, ENGAGED, RELEASING = "idle", "engaged", "releasing"

    def __init__(self):
        super().__init__("g1_upper_body_bridge")
        self.declare_parameter("dof", 23)                  # 23 or 29 - MUST match robot
        self.declare_parameter("rate_hz", 50.0)
        self.declare_parameter("kp", 40.0)                 # arms; start soft
        self.declare_parameter("kd", 1.5)
        self.declare_parameter("waist_kp", 60.0)           # waist; stiffer for balance
        self.declare_parameter("waist_kd", 1.5)
        self.declare_parameter("max_joint_vel", 0.5)       # rad/s target rate limit
        self.declare_parameter("ramp_time", 2.0)           # s for weight 0 <-> 1
        self.declare_parameter("limit_margin", 0.1)        # rad kept away from limits
        self.declare_parameter("allow_waist_roll_pitch", False)
        self.declare_parameter("auto_engage", False)
        self.declare_parameter("tracking_warn", 0.5)       # rad error -> warning
        self.declare_parameter("max_ff_tau", 5.0)          # Nm feedforward clamp
        self.declare_parameter("ff_tau_rate", 5.0)         # Nm/s feedforward slew
        # true: joint_states / joint_targets carry URDF names (left_elbow_joint), as
        # ros2_control's joint_state_topic_hardware_interface needs. Commands take both forms.
        self.declare_parameter("publish_urdf_joint_names", False)

        dof = self.get_parameter("dof").value
        if dof not in (23, 29):
            raise ValueError("dof must be 23 or 29")
        # All joints of the model are always sent, so none is left at kp=0.
        self.joints = dict(JOINTS_29DOF if dof == 29 else JOINTS_23DOF)
        self.locked = set()
        if not self.get_parameter("allow_waist_roll_pitch").value:
            self.locked = {"waist_roll", "waist_pitch"} & set(self.joints)

        self.rate_hz = self.get_parameter("rate_hz").value
        self.dt = 1.0 / self.rate_hz
        kp, kd = self.get_parameter("kp").value, self.get_parameter("kd").value
        wkp, wkd = self.get_parameter("waist_kp").value, self.get_parameter("waist_kd").value
        self.gains = {n: ((wkp, wkd) if n in WAIST_JOINTS else (kp, kd)) for n in self.joints}
        self.max_step = self.get_parameter("max_joint_vel").value * self.dt
        self.ramp_time = self.get_parameter("ramp_time").value
        margin = self.get_parameter("limit_margin").value
        self.limits = {n: (lo + margin, hi - margin)
                       for n, (lo, hi) in JOINT_LIMITS.items() if n in self.joints}
        self.tracking_warn = self.get_parameter("tracking_warn").value
        self.max_ff = self.get_parameter("max_ff_tau").value
        self.ff_step = self.get_parameter("ff_tau_rate").value * self.dt
        suffix = URDF_SUFFIX if self.get_parameter("publish_urdf_joint_names").value else ""
        self.out_names = [n + suffix for n in self.joints]

        self.cmd = LowCmd()
        self.arm_pub = self.create_publisher(LowCmd, "/arm_sdk", 10)
        self.low_state = None
        self.create_subscription(LowState, "/lowstate", self.on_low_state, 10)

        self.goal = {}       # requested targets from ROS (clamped)
        self.target = {}     # rate-limited targets actually sent
        self.ff_goal = {n: 0.0 for n in self.joints}   # requested feedforward [Nm]
        self.ff = {n: 0.0 for n in self.joints}        # slewed feedforward sent
        self.weight = 0.0
        self.state = self.IDLE
        self.engage_requested = self.get_parameter("auto_engage").value

        self.create_subscription(
            JointState, "upper_body/joint_command", self.on_command, 10)
        self.state_pub = self.create_publisher(
            JointState, "upper_body/joint_states", 10)
        self.target_pub = self.create_publisher(
            JointState, "upper_body/joint_targets", 10)
        self.create_service(Trigger, "~/engage", self.on_engage)
        self.create_service(Trigger, "~/release", self.on_release)
        self.create_timer(self.dt, self.on_timer)
        self.get_logger().info(
            f"Upper-body bridge, {dof}-DoF, joints: {self.out_names}, "
            f"locked: {sorted(self.locked)}. DISENGAGED - call ~/engage to take control.")

    # ---------- callbacks ----------
    def on_low_state(self, msg: LowState):
        self.low_state = msg

    def on_command(self, msg: JointState):
        if self.state != self.ENGAGED:
            self.get_logger().warn("Command ignored: bridge not engaged",
                                   throttle_duration_sec=5.0)
            return
        has_effort = len(msg.effort) == len(msg.name)
        if len(msg.position) != len(msg.name):
            self.get_logger().warn("Command ignored: position and name lengths differ")
            return
        for i, (raw_name, pos) in enumerate(zip(msg.name, msg.position)):
            name = raw_name[:-len(URDF_SUFFIX)] if raw_name.endswith(URDF_SUFFIX) else raw_name
            if name not in self.joints or name in self.locked:
                self.get_logger().warn(f"Unknown or locked joint '{raw_name}' ignored",
                                       throttle_duration_sec=5.0)
                continue
            if not math.isfinite(pos):
                # e.g. ros2_control before a controller is active: keep the previous goal.
                self.get_logger().warn(f"{name}: non-finite position ignored",
                                       throttle_duration_sec=5.0)
                continue
            lo, hi = self.limits[name]
            clamped = clamp(pos, lo, hi)
            if clamped != pos:
                self.get_logger().warn(f"{name}: {pos:.2f} clamped to {clamped:.2f}",
                                       throttle_duration_sec=2.0)
            self.goal[name] = clamped
            tau = float(msg.effort[i]) if has_effort else 0.0
            if not math.isfinite(tau):
                tau = 0.0
            tau_c = clamp(tau, -self.max_ff, self.max_ff)
            if tau_c != tau:
                self.get_logger().warn(f"{name}: tau {tau:.2f} clamped to {tau_c:.2f}",
                                       throttle_duration_sec=2.0)
            self.ff_goal[name] = tau_c

    def on_engage(self, request, response):
        if self.low_state is None:
            response.success, response.message = False, "No /lowstate yet"
        elif self.state == self.ENGAGED:
            response.success, response.message = True, "Already engaged"
        else:
            self.engage_requested = True
            response.success, response.message = True, "Engaging (ramping in)"
        return response

    def on_release(self, request, response):
        self.engage_requested = False
        if self.state == self.ENGAGED:
            self.state = self.RELEASING
            self.get_logger().info("Releasing arms (ramping weight to 0)")
        response.success, response.message = True, "Releasing"
        return response

    def measured(self, name):
        return self.low_state.motor_state[self.joints[name]].q

    def on_timer(self):
        if self.low_state is None:
            self.get_logger().info("Waiting for /lowstate...", throttle_duration_sec=2.0)
            return
        self.publish_state()

        if self.state == self.IDLE:
            if not self.engage_requested:
                return
            # Seed targets and goals from the measured pose -> nothing moves on engage
            for name in self.joints:
                self.target[name] = self.measured(name)
                self.goal[name] = self.target[name]
                self.ff_goal[name] = 0.0
                self.ff[name] = 0.0
            self.weight = 0.0
            self.state = self.ENGAGED
            self.get_logger().info("Engaged: seeded from measured pose, ramping weight up")

        if self.state == self.ENGAGED:
            self.weight = min(1.0, self.weight + self.dt / self.ramp_time)
            for name in self.joints:
                err = self.goal[name] - self.target[name]
                self.target[name] += clamp(err, -self.max_step, self.max_step)
                ferr = self.ff_goal[name] - self.ff[name]
                self.ff[name] += clamp(ferr, -self.ff_step, self.ff_step)
                if self.weight >= 1.0 and abs(self.measured(name) - self.target[name]) > self.tracking_warn:
                    self.get_logger().warn(
                        f"{name} far from target (blocked or overloaded?) - "
                        "consider ~/release", throttle_duration_sec=2.0)
            self.send(self.weight)

        elif self.state == self.RELEASING:
            self.weight = max(0.0, self.weight - self.dt / self.ramp_time)
            self.send(self.weight)
            if self.weight <= 0.0:
                self.state = self.IDLE
                self.get_logger().info("Released: robot controls the arms again")

        if self.state != self.IDLE:
            self.publish_targets()

    # ---------- helpers ----------
    def send(self, weight):
        self.cmd.motor_cmd[WEIGHT_INDEX].q = float(weight)
        for name, idx in self.joints.items():
            mc = self.cmd.motor_cmd[idx]
            kp, kd = self.gains[name]
            mc.q = float(self.target[name])
            mc.dq = 0.0
            mc.tau = float(self.ff[name])
            mc.kp = float(kp)
            mc.kd = float(kd)
        self.cmd.crc = lowcmd_crc(self.cmd)
        self.arm_pub.publish(self.cmd)

    def publish_state(self):
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = list(self.out_names)
        js.position = [float(self.measured(n)) for n in self.joints]
        js.velocity = [float(self.low_state.motor_state[i].dq) for i in self.joints.values()]
        js.effort = [float(self.low_state.motor_state[i].tau_est) for i in self.joints.values()]
        self.state_pub.publish(js)

    def publish_targets(self):
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = list(self.out_names)
        js.position = [float(self.target[n]) for n in self.joints]
        js.effort = [float(self.ff[n]) for n in self.joints]
        self.target_pub.publish(js)

    def release_blocking(self):
        """Best-effort ramp-out on shutdown. Prefer calling ~/release before Ctrl+C."""
        if self.state == self.IDLE or self.weight <= 0.0:
            return
        self.get_logger().info("Shutdown: ramping weight to 0")
        steps = max(1, int(self.ramp_time * self.rate_hz))
        start = self.weight
        for i in range(steps + 1):
            self.send(start * (1.0 - i / steps))
            time.sleep(self.dt)


def main():
    rclpy.init()
    node = G1UpperBodyBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.release_blocking()
        except Exception as e:  # context may already be shut down after Ctrl+C
            print(f"Release on shutdown failed ({e}). Use ~/release before Ctrl+C next time.")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
