#!/usr/bin/env python3
"""Offline stand-in for the real G1's g1_joint_state_publisher + g1_upper_body_bridge (engaged).

For a dry run of g1_23dof_real.launch.py with no robot. It speaks the same topics:

  Publishes:  /joint_states               all 23 joints, URDF names (as g1_joint_state_publisher)
              /upper_body/joint_states    waist + arms, URDF names, position/velocity/effort
                                          (as the bridge with publish_urdf_joint_names:=true)
  Subscribes: /upper_body/joint_command   follows it at the bridge's 0.5 rad/s rate limit,
                                          dropping non-finite values (as the bridge does)

  Parameter follow_commands (default true): set false at runtime to imitate a bridge that is
  not engaged, and watch MoveIt report CONTROL_FAILED:
      ros2 param set /fake_g1_upper_body follow_commands false

It is NOT a robot: also run robot_state_publisher with g1_hardware_bringup's URDF. Use an
isolated ROS_DOMAIN_ID so nothing it publishes can reach a real robot on the network.
"""

import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

LEGS = [
    f"{s}_{j}_joint"
    for s in ("left", "right")
    for j in ("hip_pitch", "hip_roll", "hip_yaw", "knee", "ankle_pitch", "ankle_roll")
]
UPPER = ["waist_yaw_joint"] + [
    f"{s}_{j}_joint"
    for s in ("left", "right")
    for j in ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll")
]
# Starts in the SRDF's "home" posture.
INIT = {
    "left_shoulder_pitch_joint": -0.7,
    "right_shoulder_pitch_joint": -0.7,
    "left_shoulder_roll_joint": 0.15,
    "right_shoulder_roll_joint": -0.15,
    "left_elbow_joint": 1.5,
    "right_elbow_joint": 1.5,
}
RATE_HZ = 50.0
MAX_VEL = 0.5  # rad/s, g1_upper_body_bridge's max_joint_vel


class FakeG1UpperBody(Node):
    def __init__(self):
        super().__init__("fake_g1_upper_body")
        self.declare_parameter("follow_commands", True)
        self.q = {j: INIT.get(j, 0.0) for j in LEGS + UPPER}
        self.goal = {j: self.q[j] for j in UPPER}
        self.dq = dict.fromkeys(UPPER, 0.0)
        self.n_cmd = 0
        self.n_nan = 0
        self.js_pub = self.create_publisher(JointState, "/joint_states", 10)
        self.ub_pub = self.create_publisher(JointState, "/upper_body/joint_states", 10)
        self.create_subscription(JointState, "/upper_body/joint_command", self.on_cmd, 10)
        self.create_timer(1.0 / RATE_HZ, self.tick)
        self.create_timer(2.0, self.report)
        self.get_logger().info("Fake G1 upper body up (offline dry run only)")

    def on_cmd(self, msg):
        self.n_cmd += 1
        if not self.get_parameter("follow_commands").value:
            return
        for name, pos in zip(msg.name, msg.position, strict=False):
            if not math.isfinite(pos):
                self.n_nan += 1
                continue
            if name in self.goal:
                self.goal[name] = pos

    def tick(self):
        dt = 1.0 / RATE_HZ
        step = MAX_VEL * dt
        for j in UPPER:
            d = max(-step, min(step, self.goal[j] - self.q[j]))
            self.q[j] += d
            self.dq[j] = d / dt
        now = self.get_clock().now().to_msg()
        full = JointState()
        full.header.stamp = now
        full.name = LEGS + UPPER
        full.position = [self.q[j] for j in full.name]
        self.js_pub.publish(full)
        upper = JointState()
        upper.header.stamp = now
        upper.name = list(UPPER)
        upper.position = [self.q[j] for j in UPPER]
        upper.velocity = [self.dq[j] for j in UPPER]
        upper.effort = [0.0] * len(UPPER)
        self.ub_pub.publish(upper)

    def report(self):
        self.get_logger().info(
            f"commands={self.n_cmd} nan_values_dropped={self.n_nan} "
            f"L_elbow={self.q['left_elbow_joint']:.3f} R_elbow={self.q['right_elbow_joint']:.3f}"
        )


def main():
    rclpy.init()
    node = FakeG1UpperBody()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
