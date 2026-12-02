#!/usr/bin/env python3
"""Desk-edge detector: publishes where the robot's x axis meets the desk, from /scan.

Every scan is transformed into the base frame. Points in a narrow corridor straight
ahead (|y| < corridor_half_width) give the edge distance; points in a wider band around
the edge are line-fitted to get the edge's normal. The result is published on /objects
as a Detection3DArray in odom:

  position  = the desk edge on the robot's x axis
  yaw       = the desk normal, pointing into the desk (the heading that faces it square)

The pose is in odom, so it stays valid when the desk leaves the scan at close range:
the last good detection is re-published for hold_last_s seconds.

  ros2 run <your_pkg> desk_edge_publisher --ros-args -p base_frame:=pelvis
  then send ApproachObject with object_id:=desk
"""
import math

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose
from visualization_msgs.msg import Marker, MarkerArray


def tf_to_matrix(tf):
    t, q = tf.transform.translation, tf.transform.rotation
    x, y, z, w = q.x, q.y, q.z, q.w
    m = np.eye(4)
    m[:3, :3] = [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]
    m[:3, 3] = [t.x, t.y, t.z]
    return m


class DeskEdgePublisher(Node):
    def __init__(self):
        super().__init__('desk_edge_publisher')
        p = lambda name, default: self.declare_parameter(name, default).value

        self.odom_frame = p('odom_frame', 'odom')
        self.base_frame = p('base_frame', 'base_footprint')
        self.class_id = p('class_id', 'desk')
        scan_topic = p('scan_topic', 'scan')

        self.min_x = p('min_x', 0.05)                    # m, ignore points closer than this
        self.max_x = p('max_x', 3.0)                     # m, ignore points beyond this
        self.corridor_half_width = p('corridor_half_width', 0.05)  # m, "on the x axis"
        self.edge_band = p('edge_band', 0.04)            # m, depth of the edge slice
        self.min_points = p('min_points', 3)
        self.fit_half_width = p('fit_half_width', 0.3)   # m, edge length used for the yaw fit
        self.fit_band = p('fit_band', 0.2)               # m, distance from edge kept for the fit
        self.min_fit_points = p('min_fit_points', 8)
        self.max_edge_yaw = p('max_edge_yaw', 0.6)       # rad, larger fits are treated as bad
        self.hold_last_s = p('hold_last_s', 3.0)         # s, 0 disables

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pub = self.create_publisher(Detection3DArray, 'objects', 10)
        self.marker_pub = self.create_publisher(MarkerArray, 'objects_markers', 10)
        self.create_subscription(LaserScan, scan_topic, self.on_scan, qos_profile_sensor_data)

        self.last = None        # (x, y, z, yaw, var) in odom
        self.last_time = None

    # --- TF -------------------------------------------------------------------------

    def lookup(self, target, source, stamp):
        """Transform at the scan's stamp, falling back to the latest one."""
        try:
            return tf_to_matrix(self.tf_buffer.lookup_transform(target, source, stamp))
        except TransformException:
            return tf_to_matrix(self.tf_buffer.lookup_transform(target, source, Time()))

    # --- detection ------------------------------------------------------------------

    def find_edge(self, x, y, z):
        """Edge on the x axis in the base frame: (x, z, yaw, std), or None."""
        ahead = (x > self.min_x) & (x < self.max_x)
        corridor = ahead & (np.abs(y) < self.corridor_half_width)
        if corridor.sum() < self.min_points:
            return None

        # 10th percentile rather than min: one noisy short return shouldn't move the edge.
        x0 = np.percentile(x[corridor], 10)
        edge = corridor & (x < x0 + self.edge_band)
        ex = float(np.median(x[edge]))
        ez = float(np.median(z[edge]))
        std = float(np.std(x[edge]))

        yaw = 0.0
        band = ahead & (np.abs(y) < self.fit_half_width) & (np.abs(x - ex) < self.fit_band)
        if band.sum() >= self.min_fit_points:
            pts = np.column_stack([x[band], y[band]])
            pts -= pts.mean(axis=0)
            _, s, vt = np.linalg.svd(pts, full_matrices=False)
            normal = np.array([vt[0][1], -vt[0][0]])
            if normal[0] < 0:
                normal = -normal
            fit_yaw = math.atan2(normal[1], normal[0])
            if abs(fit_yaw) <= self.max_edge_yaw:
                yaw = fit_yaw
                std = max(std, float(s[1] / math.sqrt(len(pts))))
            else:
                self.get_logger().warn(
                    f'edge fit yaw {fit_yaw:.2f} rad out of range (corner?), using 0',
                    throttle_duration_sec=2.0)
        return ex, ez, yaw, std

    def on_scan(self, scan):
        stamp = Time.from_msg(scan.header.stamp)
        try:
            T_base_laser = self.lookup(self.base_frame, scan.header.frame_id, stamp)
            T_odom_base = self.lookup(self.odom_frame, self.base_frame, stamp)
        except TransformException as e:
            self.get_logger().warn(f'TF: {e}', throttle_duration_sec=2.0)
            self.publish_held()
            return

        r = np.asarray(scan.ranges, dtype=float)
        a = scan.angle_min + np.arange(r.size) * scan.angle_increment
        ok = np.isfinite(r) & (r > scan.range_min) & (r < scan.range_max)
        r, a = r[ok], a[ok]
        pts = np.vstack([r * np.cos(a), r * np.sin(a), np.zeros_like(r), np.ones_like(r)])
        x, y, z = (T_base_laser @ pts)[:3]

        found = self.find_edge(x, y, z)
        if found is None:
            self.get_logger().warn('no desk edge on the x axis', throttle_duration_sec=2.0)
            self.publish_held()
            return

        ex, ez, edge_yaw, std = found
        px, py, pz, _ = T_odom_base @ np.array([ex, 0.0, ez, 1.0])
        yaw = math.atan2(T_odom_base[1, 0], T_odom_base[0, 0]) + edge_yaw
        yaw = math.atan2(math.sin(yaw), math.cos(yaw))
        var = std ** 2 + 0.01 ** 2

        self.last = (float(px), float(py), float(pz), yaw, var)
        self.last_time = self.get_clock().now()
        self.publish(scan.header.stamp, self.last, score=1.0)
        self.get_logger().info(
            f'edge {ex:.3f} m ahead, edge yaw {edge_yaw:+.3f} rad',
            throttle_duration_sec=1.0)

    def publish_held(self):
        now = self.get_clock().now()
        if (self.last is not None and self.hold_last_s > 0.0
                and now - self.last_time < Duration(seconds=self.hold_last_s)):
            self.publish(now.to_msg(), self.last, score=0.5)
        else:
            msg = Detection3DArray()
            msg.header.frame_id = self.odom_frame
            msg.header.stamp = now.to_msg()
            self.pub.publish(msg)

    # --- output ---------------------------------------------------------------------

    def publish(self, stamp, pose, score):
        x, y, z, yaw, var = pose

        msg = Detection3DArray()
        msg.header.frame_id = self.odom_frame
        msg.header.stamp = stamp

        det = Detection3D()
        det.header = msg.header
        det.id = self.class_id
        hyp = ObjectHypothesisWithPose()
        hyp.hypothesis.class_id = self.class_id
        hyp.hypothesis.score = score
        p = hyp.pose.pose
        p.position.x, p.position.y, p.position.z = x, y, z
        p.orientation.z = math.sin(yaw / 2.0)
        p.orientation.w = math.cos(yaw / 2.0)
        cov = [0.0] * 36
        cov[0] = cov[7] = cov[14] = var
        cov[21] = cov[28] = 1e3
        cov[35] = 0.05 ** 2
        hyp.pose.covariance = cov
        det.results.append(hyp)
        det.bbox.center = p
        det.bbox.size.x, det.bbox.size.y, det.bbox.size.z = 0.02, 0.6, 0.02
        msg.detections.append(det)
        self.pub.publish(msg)

        # Foxglove: green when fresh, grey when holding the last detection.
        rgb = (0.1, 0.9, 0.2) if score >= 1.0 else (0.6, 0.6, 0.6)
        markers = MarkerArray()
        for mid, mtype, scale in ((0, Marker.SPHERE, (0.05, 0.05, 0.05)),
                                  (1, Marker.ARROW, (0.3, 0.03, 0.03))):
            m = Marker()
            m.header = msg.header
            m.ns = self.class_id
            m.id = mid
            m.type = mtype
            m.action = Marker.ADD
            m.pose = p
            m.scale.x, m.scale.y, m.scale.z = scale
            m.color.r, m.color.g, m.color.b = rgb
            m.color.a = 1.0
            m.lifetime = Duration(seconds=0.5).to_msg()
            markers.markers.append(m)
        self.marker_pub.publish(markers)


def main():
    rclpy.init()
    node = DeskEdgePublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
