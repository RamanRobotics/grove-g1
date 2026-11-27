#!/usr/bin/env python3
"""
g1_odom_publisher

Turns the Unitree G1's onboard leg-inertial odometry (DDS rt/odommodestate,
seen in ROS 2 as /odommodestate, or /lf/odommodestate at low rate) into:

  * nav_msgs/Odometry on /odom   (pose and twist of base_footprint in odom)
  * TF  odom -> base_footprint -> pelvis

Frame layout follows REP-105 and the grove-g1 g1_state_estimation package:
  odom -> base_footprint   : x, y, yaw only (z = 0, level). What Nav2 steers on.
  base_footprint -> pelvis : pelvis height + roll/pitch (no x, y, yaw).
Both edges go out in a single sendTransform so they are always consistent.

ASSUMPTIONS TO VERIFY ON YOUR ROBOT (all are parameters):
  * message type   : msg_package/msg_type (check: ros2 topic info /odommodestate)
  * fields used    : position[3], velocity[3], yaw_speed, imu_state.rpy[3],
                     imu_state.gyroscope[3]
                     (check: ros2 interface show <pkg>/msg/SportModeState)
  * velocity frame : body on the G1 (confirmed on hardware). The node still compares both against the
                     differentiated pose while walking and warns if the chosen
                     one fits worse.
  * pelvis height  : default height_mode "fixed" always uses start_height_m,
                     so the pelvis never bobs up and down in TF.
"""
import importlib
import math
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Quaternion, TransformStamped
from nav_msgs.msg import Odometry
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster


def quat_from_rpy(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    q = Quaternion()
    q.w = cr * cp * cy + sr * sp * sy
    q.x = sr * cp * cy - cr * sp * sy
    q.y = cr * sp * cy + sr * cp * sy
    q.z = cr * cp * sy - sr * sp * cy
    return q


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def rot(x, y, yaw):
    """Express world vector (x, y) in a frame whose heading is yaw."""
    c, s = math.cos(yaw), math.sin(yaw)
    return c * x + s * y, -s * x + c * y


PARAMS = {
    "input_topic": "/odommodestate",
    "msg_package": "unitree_go",
    "msg_type": "SportModeState",
    "odom_topic": "/odom",
    "odom_frame_id": "odom",
    "base_frame_id": "base_footprint",
    "pelvis_frame_id": "pelvis",      # empty: publish a single odom -> base_frame edge
    "publish_tf": True,
    "publish_rate_hz": 50.0,
    "latch_origin": True,             # odom starts at (0, 0, yaw 0) where the robot first is
    "height_mode": "fixed",           # "fixed": always start_height_m; "latched": start_height_m + (z - z0); "source": z as published
    "start_height_m": 0.73,           # MEASURE: standing pelvis height above the floor (used as-is in "fixed" mode)
    "max_latch_tilt_deg": 20.0,       # do not latch the origin while tilted (e.g. getting up)
    "velocity_source": "body",        # "world" | "body" | "differentiate" (G1: body, verified by frame check)
    "yaw_rate_source": "yaw_speed",   # "yaw_speed" | "gyro" | "differentiate"
    "diff_window_s": 0.1,
    "source_timeout_s": 0.5,
    "pose_cov_xy": 1.0e-3,
    "pose_cov_yaw": 1.0e-3,
    "twist_cov_lin": 1.0e-2,
    "twist_cov_ang": 1.0e-2,
}


class G1OdomPublisher(Node):
    def __init__(self):
        super().__init__("g1_odom_publisher")
        for name, default in PARAMS.items():
            self.declare_parameter(name, default)
        c = self.cfg = {name: self.get_parameter(name).value for name in PARAMS}

        if c["base_frame_id"] == c["pelvis_frame_id"]:
            raise ValueError("base_frame_id and pelvis_frame_id must differ")
        for name, allowed in (("velocity_source", ("world", "body", "differentiate")),
                              ("yaw_rate_source", ("yaw_speed", "gyro", "differentiate")),
                              ("height_mode", ("fixed", "latched", "source"))):
            if c[name] not in allowed:
                raise ValueError(f"{name} must be one of {allowed}")

        msg_cls = getattr(importlib.import_module(f"{c['msg_package']}.msg"), c["msg_type"])
        self.create_subscription(msg_cls, c["input_topic"], self.on_state, qos_profile_sensor_data)
        self.odom_pub = self.create_publisher(Odometry, c["odom_topic"], 10)
        self.tf_br = TransformBroadcaster(self) if c["publish_tf"] else None
        self.create_service(Trigger, "~/reset_origin", self.on_reset)
        self.create_timer(1.0, self.on_watchdog)

        self.origin = None          # (x0, y0, z0, yaw0) in the source frame
        self.history = deque()      # (t, ox, oy, oyaw) in odom, for differentiation
        self.last_rx = None
        self.last_pub = 0.0
        self.min_period = 1.0 / c["publish_rate_hz"] if c["publish_rate_hz"] > 0 else 0.0
        self.frame_check = {"world": 0.0, "body": 0.0, "n": 0}
        self.get_logger().info(f"Waiting for {c['input_topic']} ({c['msg_package']}/{c['msg_type']})")

    # ---------------------------------------------------------------- callbacks
    def on_reset(self, _req, res):
        self.origin = None
        self.history.clear()
        res.success = True
        res.message = "Origin will re-latch on the next upright sample"
        self.get_logger().warn("Origin reset: odom will jump; localization must re-converge")
        return res

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_watchdog(self):
        if self.last_rx is None:
            self.get_logger().warn(f"No message on {self.cfg['input_topic']} yet",
                                   throttle_duration_sec=5.0)
            return
        age = self.now_s() - self.last_rx
        if age > self.cfg["source_timeout_s"]:
            self.get_logger().warn(f"No odometry input for {age:.1f} s: not publishing",
                                   throttle_duration_sec=5.0)

    def on_state(self, m):
        c = self.cfg
        stamp = self.get_clock().now()   # robot clock is not synced to ROS time; stamp on receipt
        t = stamp.nanoseconds * 1e-9
        self.last_rx = t
        x, y, z = (float(v) for v in m.position[:3])
        roll, pitch, yaw = (float(v) for v in m.imu_state.rpy[:3])

        if self.origin is None:
            if c["latch_origin"]:
                tilt = math.degrees(max(abs(roll), abs(pitch)))
                if tilt > c["max_latch_tilt_deg"]:
                    self.get_logger().warn(f"Robot tilted {tilt:.0f} deg: waiting to latch origin",
                                           throttle_duration_sec=2.0)
                    return
                self.origin = (x, y, z, yaw)
                self.get_logger().info(
                    f"Origin latched at source ({x:.3f}, {y:.3f}), yaw {math.degrees(yaw):.1f} deg")
            else:
                self.origin = (0.0, 0.0, 0.0, 0.0)
        x0, y0, z0, yaw0 = self.origin

        # Pose of base_footprint in odom
        ox, oy = rot(x - x0, y - y0, yaw0)
        oyaw = wrap(yaw - yaw0)
        if c["height_mode"] == "fixed":
            h = c["start_height_m"]
        elif c["height_mode"] == "latched":
            h = c["start_height_m"] + (z - z0)
        else:
            h = z

        # Differentiated body twist (always computed: also used for the frame check)
        self.history.append((t, ox, oy, oyaw))
        while len(self.history) > 2 and t - self.history[1][0] >= c["diff_window_s"]:
            self.history.popleft()
        d_vx = d_vy = d_wz = None
        t_a, ax, ay, ayaw = self.history[0]
        dt = t - t_a
        if dt >= 0.5 * c["diff_window_s"]:
            dyaw = wrap(oyaw - ayaw)
            d_vx, d_vy = rot((ox - ax) / dt, (oy - ay) / dt, ayaw + dyaw / 2)
            d_wz = dyaw / dt

        # Source velocity, interpreted as world-frame and as body-frame
        svx, svy = float(m.velocity[0]), float(m.velocity[1])
        world_vx, world_vy = rot(svx, svy, yaw)
        self.check_velocity_frame((world_vx, world_vy), (svx, svy), (d_vx, d_vy))

        vs = c["velocity_source"]
        if vs == "world":
            vx, vy = world_vx, world_vy
        elif vs == "body":
            vx, vy = svx, svy
        else:
            if d_vx is None:
                return
            vx, vy = d_vx, d_vy

        ys = c["yaw_rate_source"]
        if ys == "yaw_speed" and hasattr(m, "yaw_speed"):
            wz = float(m.yaw_speed)
        elif ys == "differentiate" and d_wz is not None:
            wz = d_wz
        else:
            wz = float(m.imu_state.gyroscope[2])

        # Throttle output (input can be several hundred Hz)
        if t - self.last_pub < self.min_period:
            return
        self.last_pub = t
        self.publish(stamp.to_msg(), ox, oy, oyaw, h, roll, pitch, vx, vy, wz)

    # ---------------------------------------------------------------- helpers
    def check_velocity_frame(self, world_v, body_v, diff_v):
        if diff_v[0] is None or math.hypot(diff_v[0], diff_v[1]) < 0.1:
            return
        fc = self.frame_check
        fc["world"] += math.hypot(world_v[0] - diff_v[0], world_v[1] - diff_v[1])
        fc["body"] += math.hypot(body_v[0] - diff_v[0], body_v[1] - diff_v[1])
        fc["n"] += 1
        if fc["n"] < 500:
            return
        ew, eb = fc["world"] / fc["n"], fc["body"] / fc["n"]
        better = "world" if ew < eb else "body"
        chosen = self.cfg["velocity_source"]
        msg = (f"Velocity frame check while walking: mean error world={ew:.3f}, body={eb:.3f} m/s "
               f"-> source velocity looks like the '{better}' frame")
        if chosen in ("world", "body") and chosen != better and min(ew, eb) * 1.5 < max(ew, eb):
            self.get_logger().warn(msg + f", but velocity_source is '{chosen}'. Consider changing it.")
        else:
            self.get_logger().info(msg)
        self.frame_check = {"world": 0.0, "body": 0.0, "n": 0}

    def publish(self, stamp, ox, oy, oyaw, h, roll, pitch, vx, vy, wz):
        c = self.cfg
        split = bool(c["pelvis_frame_id"])

        if self.tf_br is not None:
            t1 = TransformStamped()
            t1.header.stamp = stamp
            t1.header.frame_id = c["odom_frame_id"]
            t1.child_frame_id = c["base_frame_id"]
            t1.transform.translation.x = ox
            t1.transform.translation.y = oy
            if split:
                t1.transform.rotation = quat_from_rpy(0.0, 0.0, oyaw)
                t2 = TransformStamped()
                t2.header.stamp = stamp
                t2.header.frame_id = c["base_frame_id"]
                t2.child_frame_id = c["pelvis_frame_id"]
                t2.transform.translation.z = h
                t2.transform.rotation = quat_from_rpy(roll, pitch, 0.0)
                self.tf_br.sendTransform([t1, t2])
            else:
                t1.transform.translation.z = h
                t1.transform.rotation = quat_from_rpy(roll, pitch, oyaw)
                self.tf_br.sendTransform([t1])

        od = Odometry()
        od.header.stamp = stamp
        od.header.frame_id = c["odom_frame_id"]
        od.child_frame_id = c["base_frame_id"]
        od.pose.pose.position.x = ox
        od.pose.pose.position.y = oy
        if split:
            od.pose.pose.orientation = quat_from_rpy(0.0, 0.0, oyaw)
        else:
            od.pose.pose.position.z = h
            od.pose.pose.orientation = quat_from_rpy(roll, pitch, oyaw)
        od.twist.twist.linear.x = vx
        od.twist.twist.linear.y = vy
        od.twist.twist.angular.z = wz
        small = 1.0e-6
        pc = [0.0] * 36
        pc[0] = pc[7] = c["pose_cov_xy"]
        pc[14] = pc[21] = pc[28] = small
        pc[35] = c["pose_cov_yaw"]
        tc = [0.0] * 36
        tc[0] = tc[7] = c["twist_cov_lin"]
        tc[14] = tc[21] = tc[28] = small
        tc[35] = c["twist_cov_ang"]
        od.pose.covariance = pc
        od.twist.covariance = tc
        self.odom_pub.publish(od)


def main():
    rclpy.init()
    node = G1OdomPublisher()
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
