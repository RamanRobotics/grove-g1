#!/usr/bin/env python3
"""
waypoint_recorder.py

RECORD mode: reads the robot pose from TF (map -> base_footprint) and writes
waypoints to a YAML file. A waypoint is added automatically whenever the robot
has moved min_distance or turned min_angle since the last one, and on demand
through a service. The file is rewritten after every new waypoint, so nothing
is lost if the node is stopped.

REPLAY mode: loads the YAML file and sends the waypoints one by one to Nav2's
navigate_to_pose action, waiting for each to finish before sending the next.
After each reached waypoint it pauses for wait_time seconds.
Ctrl+C cancels the active goal so the robot stops.

Usage:
  # Record (drive the robot around with teleop / the remote)
  python3 waypoint_recorder.py --ros-args -p mode:=record -p file:=~/waypoints.yaml

  # Add a waypoint at the current pose manually (works with auto_record on or off)
  ros2 service call /waypoint_recorder/add_waypoint std_srvs/srv/Trigger

  # Replay
  python3 waypoint_recorder.py --ros-args -p mode:=replay -p file:=~/waypoints.yaml
  python3 waypoint_recorder.py --ros-args -p mode:=replay -p loop:=true -p start_index:=3
  python3 waypoint_recorder.py --ros-args -p mode:=replay -p wait_time:=10.0

Parameters:
  mode           "record" or "replay"
  file           YAML file path (~ is expanded)
  map_frame      global frame                                   (default map)
  base_frame     robot frame                                    (default base_footprint)
  -- record --
  auto_record    add waypoints automatically by distance/angle  (default true)
  min_distance   metres between automatic waypoints             (default 0.5)
  min_angle      radians of turn that also adds a waypoint      (default 0.785)
  record_rate    Hz at which TF is checked                      (default 5.0)
  -- replay --
  action_name    Nav2 action                                    (default navigate_to_pose)
  start_index    first waypoint to send                         (default 0)
  loop           start over after the last waypoint            (default false)
  max_retries    extra attempts per failed waypoint             (default 1)
  skip_failed    continue with the next waypoint after failing  (default false)
  wait_time      seconds to pause at each reached waypoint      (default 5.0)
  behavior_tree  optional BT XML path for the goals             (default "": Nav2's default)

YAML format:
  frame_id: map
  waypoints:
    - {x: 1.234, y: -0.567, yaw: 1.571}
"""

import math
import os
import time

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def angle_diff(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


STATUS_NAMES = {
    GoalStatus.STATUS_SUCCEEDED: "succeeded",
    GoalStatus.STATUS_ABORTED: "aborted",
    GoalStatus.STATUS_CANCELED: "canceled",
}


class WaypointRecorder(Node):
    def __init__(self):
        super().__init__("waypoint_recorder")

        self.declare_parameter("mode", "record")
        self.declare_parameter("file", "~/waypoints.yaml")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("base_frame", "base_footprint")
        self.declare_parameter("auto_record", True)
        self.declare_parameter("min_distance", 0.5)
        self.declare_parameter("min_angle", 0.785)
        self.declare_parameter("record_rate", 5.0)
        self.declare_parameter("action_name", "navigate_to_pose")
        self.declare_parameter("start_index", 0)
        self.declare_parameter("loop", False)
        self.declare_parameter("max_retries", 1)
        self.declare_parameter("skip_failed", False)
        self.declare_parameter("wait_time", 5.0)
        self.declare_parameter("behavior_tree", "")

        p = lambda name: self.get_parameter(name).value
        self.mode = p("mode")
        self.file = os.path.expanduser(p("file"))
        self.map_frame = p("map_frame")
        self.base_frame = p("base_frame")

        self.waypoints = []
        self.current_goal = None  # active goal handle in replay mode

        if self.mode == "record":
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
            self.auto_record = p("auto_record")
            self.min_distance = p("min_distance")
            self.min_angle = p("min_angle")
            self.create_service(Trigger, "~/add_waypoint", self.on_add_waypoint)
            self.create_timer(1.0 / p("record_rate"), self.on_record_timer)
            self.get_logger().info(
                f"RECORD: {self.map_frame} -> {self.base_frame} into {self.file} "
                f"(auto={'every %.2f m / %.2f rad' % (self.min_distance, self.min_angle) if self.auto_record else 'off'}; "
                f"manual: ros2 service call /waypoint_recorder/add_waypoint std_srvs/srv/Trigger)")
        elif self.mode == "replay":
            self.nav_client = ActionClient(self, NavigateToPose, p("action_name"))
        else:
            raise RuntimeError("mode must be 'record' or 'replay'")

    # ------------------------------------------------------------------ record

    def current_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
        except TransformException as e:
            self.get_logger().warn(f"No TF {self.map_frame} -> {self.base_frame}: {e}",
                                   throttle_duration_sec=5.0)
            return None
        t = tf.transform.translation
        return {"x": t.x, "y": t.y, "yaw": yaw_from_quaternion(tf.transform.rotation)}

    def on_record_timer(self):
        if not self.auto_record:
            return
        pose = self.current_pose()
        if pose is None:
            return
        if not self.waypoints:
            self.add_waypoint(pose)
            return
        last = self.waypoints[-1]
        dist = math.hypot(pose["x"] - last["x"], pose["y"] - last["y"])
        turn = abs(angle_diff(pose["yaw"], last["yaw"]))
        if dist >= self.min_distance or turn >= self.min_angle:
            self.add_waypoint(pose)

    def on_add_waypoint(self, request, response):
        pose = self.current_pose()
        if pose is None:
            response.success = False
            response.message = f"No TF {self.map_frame} -> {self.base_frame}"
        else:
            self.add_waypoint(pose)
            response.success = True
            response.message = f"Waypoint {len(self.waypoints) - 1} added"
        return response

    def add_waypoint(self, pose):
        wp = {k: round(float(v), 3) for k, v in pose.items()}
        self.waypoints.append(wp)
        self.save()
        self.get_logger().info(
            f"Waypoint {len(self.waypoints) - 1}: x={wp['x']:.2f} y={wp['y']:.2f} "
            f"yaw={math.degrees(wp['yaw']):.0f} deg")

    def save(self):
        data = {"frame_id": self.map_frame, "waypoints": self.waypoints}
        os.makedirs(os.path.dirname(self.file) or ".", exist_ok=True)
        tmp = self.file + ".tmp"
        with open(tmp, "w") as f:
            yaml.safe_dump(data, f, default_flow_style=None, sort_keys=False)
        os.replace(tmp, self.file)  # atomic: never leaves a half-written file

    # ------------------------------------------------------------------ replay

    def wait_for(self, future):
        # Short spins keep Ctrl+C responsive.
        while rclpy.ok() and not future.done():
            rclpy.spin_once(self, timeout_sec=0.1)
        return future.result()

    def pause(self, seconds):
        if seconds <= 0.0:
            return
        self.get_logger().info(f"   waiting {seconds:.1f} s")
        end = time.monotonic() + seconds
        # Short spins keep Ctrl+C responsive during the wait.
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=min(0.1, max(0.0, end - time.monotonic())))

    def replay(self):
        p = lambda name: self.get_parameter(name).value
        with open(self.file) as f:
            data = yaml.safe_load(f) or {}
        waypoints = data.get("waypoints") or []
        frame = data.get("frame_id", self.map_frame)
        if not waypoints:
            self.get_logger().error(f"No waypoints in {self.file}")
            return False

        self.get_logger().info(f"Waiting for action server '{p('action_name')}'...")
        while rclpy.ok() and not self.nav_client.wait_for_server(timeout_sec=2.0):
            self.get_logger().info("...still waiting (is Nav2 active?)")

        start = max(0, min(p("start_index"), len(waypoints) - 1))
        self.get_logger().info(f"REPLAY: {len(waypoints)} waypoints from {self.file}, "
                               f"starting at {start}, waiting {float(p('wait_time')):.1f} s at each")
        while rclpy.ok():
            for i in range(start, len(waypoints)):
                if self.go_to_with_retries(i, len(waypoints), waypoints[i], frame):
                    is_last = i == len(waypoints) - 1 and not p("loop")
                    if not is_last:
                        self.pause(float(p("wait_time")))
                    continue
                if not p("skip_failed"):
                    self.get_logger().error(
                        f"Stopping at waypoint {i}. Resume with -p start_index:={i}")
                    return False
                self.get_logger().warn(f"Skipping waypoint {i}")
            if not p("loop"):
                self.get_logger().info("All waypoints done")
                return True
            start = 0
            self.get_logger().info("Looping back to waypoint 0")
        return False

    def go_to_with_retries(self, i, total, wp, frame):
        attempts = 1 + max(0, self.get_parameter("max_retries").value)
        for attempt in range(1, attempts + 1):
            suffix = f" (attempt {attempt}/{attempts})" if attempt > 1 else ""
            self.get_logger().info(
                f"-> waypoint {i + 1}/{total}: x={wp['x']:.2f} y={wp['y']:.2f} "
                f"yaw={math.degrees(wp['yaw']):.0f} deg{suffix}")
            status = self.go_to(wp, frame)
            if status == GoalStatus.STATUS_SUCCEEDED:
                return True
            self.get_logger().warn(
                f"Waypoint {i} {STATUS_NAMES.get(status, f'failed (status {status})')}")
            if not rclpy.ok() or status == GoalStatus.STATUS_CANCELED:
                return False
        return False

    def go_to(self, wp, frame):
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = frame
        # Stamp left at zero: Nav2 then uses the latest TF instead of a specific time.
        goal.pose.pose.position.x = float(wp["x"])
        goal.pose.pose.position.y = float(wp["y"])
        goal.pose.pose.orientation.z = math.sin(float(wp["yaw"]) / 2.0)
        goal.pose.pose.orientation.w = math.cos(float(wp["yaw"]) / 2.0)
        bt = self.get_parameter("behavior_tree").value
        if bt:
            goal.behavior_tree = bt

        handle = self.wait_for(
            self.nav_client.send_goal_async(goal, feedback_callback=self.on_feedback))
        if handle is None or not handle.accepted:
            self.get_logger().error("Goal rejected by Nav2")
            return GoalStatus.STATUS_ABORTED
        self.current_goal = handle
        result = self.wait_for(handle.get_result_async())
        self.current_goal = None
        return result.status if result is not None else GoalStatus.STATUS_UNKNOWN

    def on_feedback(self, msg):
        fb = msg.feedback
        self.get_logger().info(
            f"   {fb.distance_remaining:.2f} m remaining, recoveries: {fb.number_of_recoveries}",
            throttle_duration_sec=2.0)

    def cancel_active_goal(self):
        if self.current_goal is None:
            return
        self.get_logger().warn("Canceling active goal")
        future = self.current_goal.cancel_goal_async()
        end = self.get_clock().now().nanoseconds + 3_000_000_000
        while not future.done() and self.get_clock().now().nanoseconds < end:
            rclpy.spin_once(self, timeout_sec=0.1)


def main():
    # Keep the ROS context alive on Ctrl+C so the active goal can still be canceled.
    try:
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    except ImportError:
        rclpy.init()

    node = WaypointRecorder()
    try:
        if node.mode == "record":
            rclpy.spin(node)
        else:
            node.replay()
    except KeyboardInterrupt:
        if node.mode == "record":
            node.get_logger().info(f"Saved {len(node.waypoints)} waypoints to {node.file}")
        else:
            node.cancel_active_goal()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
