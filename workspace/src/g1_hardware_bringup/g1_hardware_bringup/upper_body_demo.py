#!/usr/bin/env python3
"""
upper_body_demo.py
Safe test motion for g1_upper_body_bridge.py: gently swings ONE joint around its
current position, then returns it exactly to where it started.

Usage (bridge running and engaged):
  python3 upper_body_demo.py --ros-args -p joint:=right_elbow -p amplitude:=0.2
Parameters:
  joint      joint name (see bridge log for the list)       default right_elbow
  amplitude  swing size in rad (capped at 0.5)               default 0.2
  period     seconds per back-and-forth (min 2.0)            default 4.0
  cycles     number of swings                                default 3
"""

import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


class UpperBodyDemo(Node):
    def __init__(self):
        super().__init__("upper_body_demo")
        self.declare_parameter("joint", "right_elbow")
        self.declare_parameter("amplitude", 0.2)
        self.declare_parameter("period", 4.0)
        self.declare_parameter("cycles", 3)

        self.joint = self.get_parameter("joint").value
        self.amp = min(0.5, abs(self.get_parameter("amplitude").value))
        self.period = max(2.0, self.get_parameter("period").value)
        self.cycles = self.get_parameter("cycles").value

        self.start_pos = None
        self.t0 = None
        self.done = False
        self.pub = self.create_publisher(JointState, "upper_body/joint_command", 10)
        self.create_subscription(JointState, "upper_body/joint_states", self.on_state, 10)
        self.create_timer(0.02, self.on_timer)
        self.get_logger().info(
            f"Will swing '{self.joint}' by +/-{self.amp:.2f} rad, "
            f"{self.cycles} x {self.period:.1f} s")

    def on_state(self, msg):
        # The bridge may publish URDF names ("<joint>_joint"); accept either form.
        names = [n[:-len("_joint")] if n.endswith("_joint") else n for n in msg.name]
        if self.start_pos is None and self.joint in names:
            self.start_pos = msg.position[names.index(self.joint)]
            self.t0 = self.get_clock().now()
            self.get_logger().info(f"Start position {self.start_pos:.3f} rad")

    def command(self, pos):
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = [self.joint]
        js.position = [float(pos)]
        self.pub.publish(js)

    def on_timer(self):
        if self.start_pos is None or self.done:
            return
        t = (self.get_clock().now() - self.t0).nanoseconds * 1e-9
        total = self.period * self.cycles
        if t >= total:
            self.command(self.start_pos)   # return exactly to start
            self.done = True
            self.get_logger().info("Done, returned to start position")
            return
        # sin starts and ends at 0 -> smooth start/stop around the start pose
        self.command(self.start_pos + self.amp * math.sin(2 * math.pi * t / self.period))


def main():
    rclpy.init()
    node = UpperBodyDemo()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
        # keep sending the start pose briefly so it is received
        for _ in range(10):
            node.command(node.start_pos)
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        if node.start_pos is not None:
            node.command(node.start_pos)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
