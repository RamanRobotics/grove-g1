#!/usr/bin/env python3
"""
Republish Livox CustomMsg (/livox/lidar) as standard sensor_msgs/PointCloud2 (/livox/points).

Lets you keep the Livox custom format (for FAST-LIO etc.) AND get a PointCloud2
for RViz / PCL at the same time.

Run (in a terminal with ROS 2 Foxy + ws_livox sourced):
    python3 livox_to_pointcloud2.py
Optional topic remap:
    python3 livox_to_pointcloud2.py --ros-args -p input_topic:=/livox/lidar -p output_topic:=/livox/points
"""
import array

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField
from livox_ros_driver2.msg import CustomMsg

FIELDS = [
    PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
    PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
    PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
    PointField(name='intensity', offset=12, datatype=PointField.FLOAT32, count=1),
]
POINT_STEP = 16  # 4 x float32


class LivoxToPointCloud2(Node):
    def __init__(self):
        super().__init__('livox_to_pointcloud2')
        self.declare_parameter('input_topic', '/livox/lidar')
        self.declare_parameter('output_topic', '/livox/points')
        in_topic = self.get_parameter('input_topic').value
        out_topic = self.get_parameter('output_topic').value

        self.pub = self.create_publisher(PointCloud2, out_topic, 10)
        self.sub = self.create_subscription(CustomMsg, in_topic, self.callback, 10)
        self.get_logger().info(f'Converting {in_topic} (CustomMsg) -> {out_topic} (PointCloud2)')

    def callback(self, msg: CustomMsg):
        n = len(msg.points)
        if n == 0:
            return

        data = np.empty((n, 4), dtype=np.float32)
        for i, p in enumerate(msg.points):
            data[i, 0] = p.x
            data[i, 1] = p.y
            data[i, 2] = p.z
            data[i, 3] = p.reflectivity

        cloud = PointCloud2()
        cloud.header = msg.header          # keeps frame_id (livox_frame) and timestamp
        cloud.height = 1
        cloud.width = n
        cloud.fields = FIELDS
        cloud.is_bigendian = False
        cloud.point_step = POINT_STEP
        cloud.row_step = POINT_STEP * n
        cloud.is_dense = True
        # array.array('B') is the fast path for uint8[] fields in rclpy
        cloud.data = array.array('B', data.tobytes())
        self.pub.publish(cloud)


def main():
    rclpy.init()
    node = LivoxToPointCloud2()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
