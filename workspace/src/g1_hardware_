#!/usr/bin/env python3
"""
scan_restamp.py
Republish sensor_msgs/LaserScan from /scan to /scan1 with the header stamped
with the current ROS time.

Usage:
  python3 scan_restamp.py
  python3 scan_restamp.py --ros-args -p input_topic:=/scan -p output_topic:=/scan1
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class ScanRestamp(Node):
    def __init__(self):
        super().__init__("scan_restamp")

        self.declare_parameter("input_topic", "/scan1")
        self.declare_parameter("output_topic", "/scan")

        in_topic = self.get_parameter("input_topic").value
        out_topic = self.get_parameter("output_topic").value

        # Best-effort in (accepts any publisher, never builds a backlog).
        # Reliable out (works for both reliable and best-effort subscribers).
        out_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                             history=HistoryPolicy.KEEP_LAST, depth=10)
        self.pub = self.create_publisher(LaserScan, out_topic, out_qos)
        self.create_subscription(LaserScan, in_topic, self.on_scan, qos_profile_sensor_data)

        self.get_logger().info(f"Restamping {in_topic} -> {out_topic} with ROS time")

    def on_scan(self, msg: LaserScan):
        msg.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = ScanRestamp()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
