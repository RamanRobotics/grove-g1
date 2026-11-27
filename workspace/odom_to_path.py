#!/usr/bin/env python3
# Simple node: subscribes /odom, publishes /odom_path (nav_msgs/Path) for Foxglove.
# Run: python3 odom_path.py
import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path


class OdomPath(Node):
    def __init__(self):
        super().__init__("odom_path")
        self.path = Path()
        self.sub = self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.pub = self.create_publisher(Path, "/odom_path", 10)

    def on_odom(self, msg):
        p = msg.pose.pose.position
        if self.path.poses:
            last = self.path.poses[-1].pose.position
            if math.hypot(p.x - last.x, p.y - last.y) < 0.02:  # skip if moved < 2 cm
                return

        pose = PoseStamped()
        pose.header = msg.header
        pose.pose = msg.pose.pose
        self.path.poses.append(pose)

        self.path.header = msg.header
        self.pub.publish(self.path)


def main():
    rclpy.init()
    node = OdomPath()
    rclpy.spin(node)


if __name__ == "__main__":
    main()
