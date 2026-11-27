#!/usr/bin/env python3
"""
/look_ahead_point (geometry_msgs/PointStamped) -> /look_ahead_pose (geometry_msgs/PoseStamped)
for Foxglove's 3D panel.

The pose is placed at the lookahead point and its arrow points along the
robot->lookahead direction, so in Foxglove you can see at a glance how hard
the follower is steering (the angle between this arrow and the robot's heading
is the pure-pursuit alpha).

If /odom is not available, the arrow keeps the identity orientation (points along +x).

Foxglove: 3D panel -> Topics -> enable /look_ahead_pose (display as Arrow),
          plus /path, /odom and the TF tree for context.
"""
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped, PoseStamped
from nav_msgs.msg import Odometry


class LookAheadToPose(Node):
    def __init__(self):
        super().__init__('look_ahead_to_pose')
        self.in_topic = self.declare_parameter('input_topic', '/lookahead_point').value
        self.out_topic = self.declare_parameter('output_topic', '/look_ahead_pose').value
        self.odom_topic = self.declare_parameter('odom_topic', '/odom').value
        self.z_offset = self.declare_parameter('z_offset', 0.0).value  # lift it above the floor if wanted

        self.robot_xy = None
        self.pub = self.create_publisher(PoseStamped, self.out_topic, 10)
        self.create_subscription(PointStamped, self.in_topic, self.on_point, 10)
        self.create_subscription(Odometry, self.odom_topic, self.on_odom, 10)
        self.get_logger().info(f'{self.in_topic} -> {self.out_topic}')

    def on_odom(self, msg):
        self.robot_xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def on_point(self, msg):
        pose = PoseStamped()
        pose.header = msg.header
        pose.pose.position.x = msg.point.x
        pose.pose.position.y = msg.point.y
        pose.pose.position.z = msg.point.z + self.z_offset

        yaw = 0.0
        if self.robot_xy is not None:
            dx = msg.point.x - self.robot_xy[0]
            dy = msg.point.y - self.robot_xy[1]
            if math.hypot(dx, dy) > 1e-3:
                yaw = math.atan2(dy, dx)
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        self.pub.publish(pose)


def main():
    rclpy.init()
    node = LookAheadToPose()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
