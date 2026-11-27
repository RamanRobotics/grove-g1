#!/usr/bin/env python3
"""
restamp_node.py
Republish sensor_msgs/LaserScan and nav_msgs/Odometry with the header stamped
with the current ROS time, all in a single node.

Usage:
  python3 restamp_node.py
  python3 restamp_node.py --ros-args -p scan_input_topic:=/scan1 -p scan_output_topic:=/scan
  python3 restamp_node.py --ros-args -p publish_tf:=true      # also broadcast the restamped odom TF
  python3 restamp_node.py --ros-args -p enable_scan:=false    # odometry only

Parameters:
  enable_scan        restamp the LaserScan topic                 (default true)
  scan_input_topic   source LaserScan topic                      (default /scan1)
  scan_output_topic  restamped LaserScan topic                   (default /scan)
  enable_odom        restamp the Odometry topic                  (default true)
  odom_input_topic   source Odometry topic                       (default /Odometry_loc)
  odom_output_topic  restamped Odometry topic                    (default /Odometry_loc1)
  publish_tf         also broadcast header.frame_id -> child_frame_id with the new stamp.
                     Only enable this if NO other node publishes that same transform,
                     otherwise TF gets two conflicting publishers.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


class RestampNode(Node):
    def __init__(self):
        super().__init__("restamp_node")

        # ---- Parameters ----
        self.declare_parameter("enable_scan", True)
        self.declare_parameter("scan_input_topic", "/scan1")
        self.declare_parameter("scan_output_topic", "/scan")
        self.declare_parameter("enable_odom", True)
        self.declare_parameter("odom_input_topic", "/Odometry_loc")
        self.declare_parameter("odom_output_topic", "/Odometry_loc1")
        self.declare_parameter("publish_tf", False)

        reliable_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                                  history=HistoryPolicy.KEEP_LAST, depth=10)

        # ---- LaserScan ----
        if self.get_parameter("enable_scan").value:
            scan_in = self.get_parameter("scan_input_topic").value
            scan_out = self.get_parameter("scan_output_topic").value
            # Best-effort in (accepts any publisher, never builds a backlog).
            # Reliable out (works for both reliable and best-effort subscribers).
            self.scan_pub = self.create_publisher(LaserScan, scan_out, reliable_qos)
            self.create_subscription(LaserScan, scan_in, self.on_scan, qos_profile_sensor_data)
            self.get_logger().info(f"Restamping scan: {scan_in} -> {scan_out}")

        # ---- Odometry ----
        self.tf_broadcaster = None
        if self.get_parameter("enable_odom").value:
            odom_in = self.get_parameter("odom_input_topic").value
            odom_out = self.get_parameter("odom_output_topic").value
            self.odom_pub = self.create_publisher(Odometry, odom_out, reliable_qos)
            self.create_subscription(Odometry, odom_in, self.on_odom, reliable_qos)
            if self.get_parameter("publish_tf").value:
                self.tf_broadcaster = TransformBroadcaster(self)
            self.get_logger().info(
                f"Restamping odom: {odom_in} -> {odom_out}"
                + (" (and broadcasting TF)" if self.tf_broadcaster else ""))

    def on_scan(self, msg: LaserScan):
        msg.header.stamp = self.get_clock().now().to_msg()
        self.scan_pub.publish(msg)

    def on_odom(self, msg: Odometry):
        stamp = self.get_clock().now().to_msg()
        msg.header.stamp = stamp
        self.odom_pub.publish(msg)

        if self.tf_broadcaster is not None:
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = msg.header.frame_id
            t.child_frame_id = msg.child_frame_id
            t.transform.translation.x = msg.pose.pose.position.x
            t.transform.translation.y = msg.pose.pose.position.y
            t.transform.translation.z = msg.pose.pose.position.z
            t.transform.rotation = msg.pose.pose.orientation
            self.tf_broadcaster.sendTransform(t)


def main():
    rclpy.init()
    node = RestampNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
