#!/usr/bin/env python3
"""Dummy object detector: publishes one object on /objects in the odom frame, with noise.

At startup it reads the robot pose (odom -> base_frame) once and places the object at
(offset_x, offset_y) in the robot's frame at that moment, rotated by offset_yaw from the
robot's heading. After that the object is fixed in odom; only measurement noise moves it.

Noise model, per message:
  - white noise whose std grows with the robot-object range (like a depth camera)
  - a slow bias that wanders and decays back to zero (calibration / odom drift)
  - occasional dropouts, published as an empty array

Example:
  ros2 run <your_pkg> dummy_object_publisher --ros-args \
      -p offset_x:=1.2 -p offset_y:=-0.3 -p offset_yaw:=0.5 -p base_frame:=pelvis
"""
import math
import random

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose
from visualization_msgs.msg import Marker, MarkerArray


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class DummyObjectPublisher(Node):
    def __init__(self):
        super().__init__('dummy_object_publisher')
        p = lambda name, default: self.declare_parameter(name, default).value

        self.odom_frame = p('odom_frame', 'odom')
        self.base_frame = p('base_frame', 'base_footprint')
        self.class_id = p('class_id', 'bin')
        self.offset_x = p('offset_x', 1.0)      # m, ahead of the robot at startup
        self.offset_y = p('offset_y', 0.0)      # m, to the robot's left at startup
        self.offset_yaw = p('offset_yaw', 0.0)  # rad, relative to the robot's heading
        self.z = p('z', 0.5)                    # object centre height in odom, m
        self.size = p('size', [0.4, 0.3, 0.4])  # bbox x, y, z, m
        rate_hz = p('rate_hz', 10.0)

        self.pos_std_base = p('pos_std_base', 0.005)    # m, at zero range
        self.pos_std_per_m = p('pos_std_per_m', 0.01)   # m of std per m of range
        self.yaw_std = p('yaw_std', 0.03)               # rad
        self.bias_std = p('bias_std', 0.01)             # m, steady-state std of the slow bias
        self.bias_tau = p('bias_tau', 3.0)              # s, how fast the bias wanders
        self.dropout_prob = p('dropout_prob', 0.05)     # 0..1

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pub = self.create_publisher(Detection3DArray, 'objects', 10)
        self.marker_pub = self.create_publisher(MarkerArray, 'objects_markers', 10)

        self.object = None          # (x, y, yaw) in odom, set once from TF
        self.bias = [0.0, 0.0]
        self.dt = 1.0 / rate_hz
        self.timer = self.create_timer(self.dt, self.tick)

    def robot_pose(self):
        """(x, y, yaw) of base_frame in odom, or None if TF isn't available yet."""
        try:
            tf = self.tf_buffer.lookup_transform(self.odom_frame, self.base_frame, Time())
        except TransformException as e:
            self.get_logger().warn(
                f'waiting for {self.odom_frame} -> {self.base_frame}: {e}',
                throttle_duration_sec=2.0)
            return None
        t = tf.transform.translation
        return t.x, t.y, yaw_from_quat(tf.transform.rotation)

    def place_object(self):
        robot = self.robot_pose()
        if robot is None:
            return False
        rx, ry, ryaw = robot
        c, s = math.cos(ryaw), math.sin(ryaw)
        ox = rx + c * self.offset_x - s * self.offset_y
        oy = ry + s * self.offset_x + c * self.offset_y
        oyaw = math.atan2(math.sin(ryaw + self.offset_yaw), math.cos(ryaw + self.offset_yaw))
        self.object = (ox, oy, oyaw)
        self.get_logger().info(
            f"'{self.class_id}' placed at x={ox:.3f} y={oy:.3f} yaw={oyaw:.3f} in {self.odom_frame} "
            f'(robot was at x={rx:.3f} y={ry:.3f} yaw={ryaw:.3f})')
        return True

    def update_bias(self):
        # Ornstein-Uhlenbeck: wanders slowly, stays around bias_std, decays back to 0.
        a = self.dt / self.bias_tau
        k = self.bias_std * math.sqrt(2.0 * a)
        self.bias = [b - b * a + k * random.gauss(0.0, 1.0) for b in self.bias]

    def tick(self):
        if self.object is None and not self.place_object():
            return

        ox, oy, oyaw = self.object
        self.update_bias()

        msg = Detection3DArray()
        msg.header.frame_id = self.odom_frame
        msg.header.stamp = self.get_clock().now().to_msg()

        if random.random() < self.dropout_prob:
            self.pub.publish(msg)  # detector ran but saw nothing
            self.publish_markers(msg.header)
            return

        # Range-dependent noise; falls back to the startup offset if TF drops out.
        robot = self.robot_pose()
        rng = (math.hypot(ox - robot[0], oy - robot[1]) if robot
               else math.hypot(self.offset_x, self.offset_y))
        pos_std = self.pos_std_base + self.pos_std_per_m * rng

        x = ox + self.bias[0] + random.gauss(0.0, pos_std)
        y = oy + self.bias[1] + random.gauss(0.0, pos_std)
        z = self.z + random.gauss(0.0, pos_std)
        yaw = oyaw + random.gauss(0.0, self.yaw_std)

        det = Detection3D()
        det.header = msg.header
        det.id = self.class_id

        hyp = ObjectHypothesisWithPose()
        hyp.hypothesis.class_id = self.class_id
        hyp.hypothesis.score = min(1.0, max(0.0, random.gauss(0.9, 0.03)))
        pose = hyp.pose.pose
        pose.position.x, pose.position.y, pose.position.z = x, y, z
        pose.orientation.z = math.sin(yaw / 2.0)
        pose.orientation.w = math.cos(yaw / 2.0)
        var = pos_std ** 2 + self.bias_std ** 2
        cov = [0.0] * 36
        cov[0] = cov[7] = cov[14] = var   # x, y, z
        cov[21] = cov[28] = 1e3           # roll, pitch: not estimated
        cov[35] = self.yaw_std ** 2       # yaw
        hyp.pose.covariance = cov
        det.results.append(hyp)

        det.bbox.center = pose
        det.bbox.size.x, det.bbox.size.y, det.bbox.size.z = (float(v) for v in self.size)

        msg.detections.append(det)
        self.pub.publish(msg)
        self.publish_markers(msg.header, pose, hyp.hypothesis.score)

    def publish_markers(self, header, noisy_pose=None, score=0.0):
        """Ground truth always; the noisy detection only when there is one.

        Noisy markers expire after a few periods, so dropouts show up as flicker.
        """
        sx, sy, sz = (float(v) for v in self.size)
        lifetime = Duration(seconds=3.0 * self.dt).to_msg()

        def marker(mid, mtype, r, g, b, a):
            m = Marker()
            m.header = header
            m.ns = self.class_id
            m.id = mid
            m.type = mtype
            m.action = Marker.ADD
            m.color.r, m.color.g, m.color.b, m.color.a = r, g, b, a
            return m

        markers = MarkerArray()

        # 0: ground truth, green translucent box (persistent)
        ox, oy, oyaw = self.object
        truth = marker(0, Marker.CUBE, 0.1, 0.9, 0.2, 0.25)
        truth.pose.position.x, truth.pose.position.y, truth.pose.position.z = ox, oy, self.z
        truth.pose.orientation.z = math.sin(oyaw / 2.0)
        truth.pose.orientation.w = math.cos(oyaw / 2.0)
        truth.scale.x, truth.scale.y, truth.scale.z = sx, sy, sz
        markers.markers.append(truth)

        if noisy_pose is not None:
            # 1: noisy detection, orange box
            box = marker(1, Marker.CUBE, 1.0, 0.5, 0.0, 0.6)
            box.pose = noisy_pose
            box.scale.x, box.scale.y, box.scale.z = sx, sy, sz
            box.lifetime = lifetime
            markers.markers.append(box)

            # 2: detected yaw, arrow along the object's +x
            arrow = marker(2, Marker.ARROW, 1.0, 0.2, 0.2, 1.0)
            arrow.pose = noisy_pose
            arrow.scale.x, arrow.scale.y, arrow.scale.z = max(sx, 0.3), 0.04, 0.04
            arrow.lifetime = lifetime
            markers.markers.append(arrow)

            # 3: label with score, above the box
            text = marker(3, Marker.TEXT_VIEW_FACING, 1.0, 1.0, 1.0, 1.0)
            text.pose.position.x = noisy_pose.position.x
            text.pose.position.y = noisy_pose.position.y
            text.pose.position.z = noisy_pose.position.z + sz / 2.0 + 0.15
            text.pose.orientation.w = 1.0
            text.scale.z = 0.12
            text.text = f'{self.class_id} {score:.2f}'
            text.lifetime = lifetime
            markers.markers.append(text)

        self.marker_pub.publish(markers)


def main():
    rclpy.init()
    node = DummyObjectPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
