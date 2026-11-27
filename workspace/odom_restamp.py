#!/usr/bin/env python3
"""
odom_restamp.py
Republish nav_msgs/Odometry from /Odometry_loc to /Odometry_loc1 with the header
stamped with the current ROS time.

Usage:
  python3 odom_restamp.py
  python3 odom_restamp.py --ros-args -p input_topic:=/Odometry_loc -p output_topic:=/Odometry_loc1
  python3 odom_restamp.py --ros-args -p publish_tf:=true   # also broadcast the restamped TF

Parameters:
  input_topic   source odometry topic                (default /Odometry_loc)
  output_topic  restamped odometry topic             (default /Odometry_loc1)
  publish_tf    also broadcast header.frame_id -> child_frame_id with the new stamp.
                Only enable this if NO other node publishes that same transform,
                otherwise TF gets two conflicting publishers.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


class OdomRestamp(Node):
    def __init__(self):
        super().__init__("odom_restamp")

        self.declare_parameter("input_topic", "/Odometry_loc")
        self.declare_parameter("output_topic", "/Odometry_loc1")
        self.declare_parameter("publish_tf", False)

        in_topic = self.get_parameter("input_topic").value
        out_topic = self.get_parameter("output_topic").value
        self.publish_tf = self.get_parameter("publish_tf").value

        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                         history=HistoryPolicy.KEEP_LAST, depth=10)
        self.pub = self.create_publisher(Odometry, out_topic, qos)
        self.create_subscription(Odometry, in_topic, self.on_odom, qos)
        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None

        self.get_logger().info(
            f"Restamping {in_topic} -> {out_topic} with ROS time"
            + (" (and broadcasting TF)" if self.publish_tf else ""))

    def on_odom(self, msg: Odometry):
        stamp = self.get_clock().now().to_msg()
        msg.header.stamp = stamp
        self.pub.publish(msg)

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
    node = OdomRestamp()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
