#!/usr/bin/env python3
"""
g1_upper_body_bridge.py
Joint-command interface for the Unitree G1 upper body (waist + arms) via the arm SDK
topic (/arm_sdk), while the built-in controller keeps balancing the legs.

Pure ROS 2 (unitree_ros2 messages), no unitree_sdk2py, so it does not conflict with
rmw_cyclonedds and can run next to g1_cmd_vel_bridge.py.

  Subscribes: /upper_body/joint_command   sensor_msgs/JointState (name + position [rad])
              /lowstate                   unitree_hg/LowState (robot measurements)
  Publishes:  /upper_body/joint_states    sensor_msgs/JointState (measured upper-body pose)
              /arm_sdk                    unitree_hg/LowCmd (only while engaged)
  Services:   ~/engage    std_srvs/Trigger  take control of the arms (smooth ramp-in)
              ~/release   std_srvs/Trigger  hand the arms back to the robot (smooth ramp-out)

Usage (robot computer):
  source /opt/ros/foxy/setup.bash
  source ~/unitree_ros2/setup.sh
  python3 g1_upper_body_bridge.py --ros-args -p dof:=23

Robot must be standing in Main Operation Control (R1+X), NOT debug mode.

Safety behaviour:
  - Starts DISENGAGED: only publishes measured joint states. Nothing moves until
    you call ~/engage (or set auto_engage:=true).
  - On engage, every target AND goal is reset to the MEASURED pose, then the blend
    weight ramps 0 -> 1 slowly, so the arms do not move on engage.
  - Goals are clamped to joint limits (minus a margin) and targets are rate-limited
    (max_joint_vel), so a bad command can't fling the arms.
  - Waist roll/pitch are excluded by default (they matter for balance).
  - If commands stop, it HOLDS the last target.
  - ~/release (and Ctrl+C, best effort) ramps the weight back to 0.
"""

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


class G1UpperBodyBridge(Node):
    IDLE, ENGAGED, RELEASING = "idle", "engaged", "releasing"

    def __init__(self):
        super().__init__("g1_upper_body_bridge")
        self.declare_parameter("dof", 23)                  # 23 or 29
        self.declare_parameter("rate_hz", 50.0)
        self.declare_parameter("kp", 40.0)                 # start soft; raise carefully
        self.declare_parameter("kd", 1.5)
        self.declare_parameter("max_joint_vel", 0.5)       # rad/s target rate limit
        self.declare_parameter("ramp_time", 2.0)           # s for weight 0 <-> 1
        self.declare_parameter("limit_margin", 0.1)        # rad kept away from limits
        self.declare_parameter("allow_waist_roll_pitch", False)
        self.declare_parameter("auto_engage", False)
        self.declare_parameter("tracking_warn", 0.5)       # rad error -> warning

        dof = self.get_parameter("dof").value
        joints = dict(JOINTS_29DOF if dof == 29 else JOINTS_23DOF)
        if not self.get_parameter("allow_waist_roll_pitch").value:
            joints.pop("waist_roll", None)
            joints.pop("waist_pitch", None)
        self.joints = joints

        self.rate_hz = self.get_parameter("rate_hz").value
        self.dt = 1.0 / self.rate_hz
        self.kp = self.get_parameter("kp").value
        self.kd = self.get_parameter("kd").value
        self.max_step = self.get_parameter("max_joint_vel").value * self.dt
        self.ramp_time = self.get_parameter("ramp_time").value
        margin = self.get_parameter("limit_margin").value
        self.limits = {n: (lo + margin, hi - margin)
                       for n, (lo, hi) in JOINT_LIMITS.items() if n in self.joints}
        self.tracking_warn = self.get_parameter("tracking_warn").value

        self.cmd = LowCmd()
        self.arm_pub = self.create_publisher(LowCmd, "/arm_sdk", 10)
        self.low_state = None
        self.create_subscription(LowState, "/lowstate", self.on_low_state, 10)

        self.goal = {}       # requested targets from ROS (clamped)
        self.target = {}     # rate-limited targets actually sent
        self.weight = 0.0
        self.state = self.IDLE
        self.engage_requested = self.get_parameter("auto_engage").value

        self.create_subscription(
            JointState, "upper_body/joint_command", self.on_command, 10)
        self.state_pub = self.create_publisher(
            JointState, "upper_body/joint_states", 10)
        self.create_service(Trigger, "~/engage", self.on_engage)
        self.create_service(Trigger, "~/release", self.on_release)
        self.create_timer(self.dt, self.on_timer)
        self.get_logger().info(
            f"Upper-body bridge, {dof}-DoF, joints: {list(self.joints)}. "
            "DISENGAGED - call ~/engage to take control.")

    # ---------- callbacks ----------
    def on_low_state(self, msg: LowState):
        self.low_state = msg

    def on_command(self, msg: JointState):
        if self.state != self.ENGAGED:
            self.get_logger().warn("Command ignored: bridge not engaged",
                                   throttle_duration_sec=5.0)
            return
        for name, pos in zip(msg.name, msg.position):
            if name in self.joints:
                lo, hi = self.limits[name]
                clamped = max(lo, min(hi, pos))
                if clamped != pos:
                    self.get_logger().warn(
                        f"{name}: {pos:.2f} clamped to {clamped:.2f}",
                        throttle_duration_sec=2.0)
                self.goal[name] = clamped
            else:
                self.get_logger().warn(f"Unknown or disabled joint '{name}' ignored",
                                       throttle_duration_sec=5.0)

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
            self.weight = 0.0
            self.state = self.ENGAGED
            self.get_logger().info("Engaged: seeded from measured pose, ramping weight up")

        if self.state == self.ENGAGED:
            self.weight = min(1.0, self.weight + self.dt / self.ramp_time)
            for name in self.joints:
                err = self.goal[name] - self.target[name]
                self.target[name] += max(-self.max_step, min(self.max_step, err))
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

    # ---------- helpers ----------
    def send(self, weight):
        self.cmd.motor_cmd[WEIGHT_INDEX].q = float(weight)
        for name, idx in self.joints.items():
            mc = self.cmd.motor_cmd[idx]
            mc.q = float(self.target[name])
            mc.dq = 0.0
            mc.tau = 0.0
            mc.kp = float(self.kp)
            mc.kd = float(self.kd)
        self.cmd.crc = lowcmd_crc(self.cmd)
        self.arm_pub.publish(self.cmd)

    def publish_state(self):
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = list(self.joints)
        js.position = [float(self.measured(n)) for n in self.joints]
        js.velocity = [float(self.low_state.motor_state[i].dq) for i in self.joints.values()]
        self.state_pub.publish(js)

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
