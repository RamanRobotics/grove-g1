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

VISUALIZATION (both modes):
  /way_points         geometry_msgs/PoseArray    all waypoints (transient local, latched)
  /way_points/active  geometry_msgs/PoseStamped  the goal currently being driven to (replay)
  Add both as displays in RViz / Foxglove. The node deliberately does NOT publish on
  /goal_pose: bt_navigator subscribes to it and would start a second navigation.

BAG RECORDING (optional, record_bag:=true):
  Starts `ros2 bag record` as a child process before the first goal and stops it cleanly
  (SIGINT) when the run finishes or on Ctrl+C, after the goal has been canceled.
  Each run creates <bag_dir>/<YYYYmmdd_HHMMSS>_<label>/ with:
    bag/                     MCAP bag, zstd compressed
    waypoints.yaml           copy of the waypoint file used
    controller_server.yaml   live controller params at start (if the node is up)
    run_info.yaml            this node's params and the recorded topic list
    rosbag.log               output of the recorder

Usage:
  # Record (drive the robot around with teleop / the remote)
  python3 waypoint_recorder.py --ros-args -p mode:=record -p file:=~/waypoints.yaml

  # Add a waypoint at the current pose manually (works with auto_record on or off)
  ros2 service call /waypoint_recorder/add_waypoint std_srvs/srv/Trigger

  # Replay
  python3 waypoint_recorder.py --ros-args -p mode:=replay -p file:=~/waypoints.yaml
  python3 waypoint_recorder.py --ros-args -p mode:=replay -p loop:=true -p start_index:=3
  python3 waypoint_recorder.py --ros-args -p mode:=replay -p wait_time:=10.0

  # Replay and record a bag of the run
  python3 waypoint_recorder.py --ros-args -p mode:=replay -p file:=~/waypoints.yaml \
      -p record_bag:=true -p bag_label:=approach_1.0
  # Extra topics on top of the defaults
  ... -p bag_extra_topics:="/navigate_to_pose/_action/status,/odom"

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
  -- bag --
  record_bag        start/stop a rosbag with the run            (default false)
  bag_dir           root folder for runs                        (default ~/nav_bags)
  bag_label         suffix for the run folder                   (default: mode)
  bag_topics        string array of topics                      (default: see DEFAULT_BAG_TOPICS)
  bag_extra_topics  comma-separated topics added to bag_topics  (default "")
  bag_startup_wait  seconds to let the recorder subscribe       (default 2.0)
  bag_tail_time     seconds to keep recording after the last
                    goal, to capture the robot coming to rest   (default 3.0)

YAML format:
  frame_id: map
  waypoints:
    - {x: 1.234, y: -0.567, yaw: 1.571}
"""

import atexit
import math
import os
import shutil
import signal
import subprocess
import time
from datetime import datetime

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Pose, PoseArray, PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

# Names as Nav2 Jazzy publishes them (RPP: lookahead_point, lookahead_collision_arc;
# controller: received_global_plan).
DEFAULT_BAG_TOPICS = [
    "/tf", "/tf_static",
    "/amcl_pose",
    "/scan",
    "/goal_pose",
    "/plan", "/received_global_plan",
    "/lookahead_point", "/lookahead_collision_arc",
    "/cmd_vel_nav", "/cmd_vel",
    "/way_points", "/way_points/active",
]


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def angle_diff(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


def pose_from_wp(wp):
    pose = Pose()
    pose.position.x = float(wp["x"])
    pose.position.y = float(wp["y"])
    pose.orientation.z = math.sin(float(wp["yaw"]) / 2.0)
    pose.orientation.w = math.cos(float(wp["yaw"]) / 2.0)
    return pose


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
        self.declare_parameter("record_bag", False)
        self.declare_parameter("bag_dir", "~/workspace")
        self.declare_parameter("bag_label", "")
        self.declare_parameter("bag_topics", DEFAULT_BAG_TOPICS)
        self.declare_parameter("bag_extra_topics", "")
        self.declare_parameter("bag_startup_wait", 2.0)
        self.declare_parameter("bag_tail_time", 3.0)

        p = lambda name: self.get_parameter(name).value
        self.mode = p("mode")
        self.file = os.path.expanduser(p("file"))
        self.map_frame = p("map_frame")
        self.base_frame = p("base_frame")

        self.waypoints = []
        self.current_goal = None  # active goal handle in replay mode
        self.bag_proc = None
        self.bag_log = None
        self.run_dir = None

        # Latched so RViz / the bag get the waypoints even if they subscribe later.
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.wp_pub = self.create_publisher(PoseArray, "/way_points", latched)
        self.active_pub = self.create_publisher(PoseStamped, "/way_points/active", latched)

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

    # ------------------------------------------------------------------ visualization

    def publish_waypoints(self, waypoints, frame):
        msg = PoseArray()
        msg.header.frame_id = frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.poses = [pose_from_wp(wp) for wp in waypoints]
        self.wp_pub.publish(msg)

    def publish_active(self, wp, frame):
        msg = PoseStamped()
        msg.header.frame_id = frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose = pose_from_wp(wp)
        self.active_pub.publish(msg)

    # ------------------------------------------------------------------ bag

    def start_bag(self):
        p = lambda name: self.get_parameter(name).value
        if shutil.which("ros2") is None:
            self.get_logger().error("record_bag: 'ros2' not on PATH, bag not started")
            return False

        label = p("bag_label") or self.mode
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.run_dir = os.path.join(os.path.expanduser(p("bag_dir")), f"{stamp}_{label}")
        os.makedirs(self.run_dir, exist_ok=True)

        topics = list(p("bag_topics"))
        topics += [t.strip() for t in p("bag_extra_topics").split(",") if t.strip()]
        topics = list(dict.fromkeys(topics))  # de-duplicate, keep order

        # Snapshot of what this run used.
        if os.path.exists(self.file):
            shutil.copy(self.file, os.path.join(self.run_dir, "waypoints.yaml"))
        run_info = {
            "started": stamp,
            "node_params": {name: self.get_parameter(name).value
                            for name in ("mode", "file", "map_frame", "base_frame",
                                         "start_index", "loop", "max_retries",
                                         "skip_failed", "wait_time", "behavior_tree")},
            "bag_topics": topics,
        }
        with open(os.path.join(self.run_dir, "run_info.yaml"), "w") as f:
            yaml.safe_dump(run_info, f, sort_keys=False)
        self.dump_params("/controller_server")

        cmd = [
            "ros2", "bag", "record",
            "-o", os.path.join(self.run_dir, "bag"),
            "-s", "mcap", "--storage-preset-profile", "zstd_fast",
            "--include-hidden-topics", "--include-unpublished-topics",
            *topics,
        ]
        self.bag_log = open(os.path.join(self.run_dir, "rosbag.log"), "w")
        # Own session: the terminal's Ctrl+C reaches only this node, which then cancels
        # the goal first and stops the recorder itself, so the stop is in the bag.
        self.bag_proc = subprocess.Popen(cmd, stdout=self.bag_log, stderr=subprocess.STDOUT,
                                         start_new_session=True)
        atexit.register(self.stop_bag)  # never leave an orphan recorder behind

        self.spin_for(float(p("bag_startup_wait")))
        if self.bag_proc.poll() is not None:
            self.get_logger().error(
                f"ros2 bag record exited early, see {os.path.join(self.run_dir, 'rosbag.log')}")
            self.bag_proc = None
            return False
        self.get_logger().info(f"Recording {len(topics)} topics into {self.run_dir}")
        return True

    def dump_params(self, node_name):
        try:
            out = subprocess.run(["ros2", "param", "dump", node_name],
                                 capture_output=True, text=True, timeout=15)
        except (subprocess.TimeoutExpired, OSError):
            self.get_logger().warn(f"Could not dump params of {node_name}")
            return
        if out.returncode == 0 and out.stdout.strip():
            with open(os.path.join(self.run_dir, f"{node_name.strip('/')}.yaml"), "w") as f:
                f.write(out.stdout)

    def stop_bag(self):
        if self.bag_proc is None or self.bag_proc.poll() is not None:
            return
        self.get_logger().info("Stopping bag recorder...")
        try:
            os.killpg(self.bag_proc.pid, signal.SIGINT)  # clean close, writes metadata
            self.bag_proc.wait(timeout=15)
        except subprocess.TimeoutExpired:
            self.get_logger().warn("Recorder did not stop on SIGINT, terminating")
            os.killpg(self.bag_proc.pid, signal.SIGTERM)
            self.bag_proc.wait(timeout=5)
        except ProcessLookupError:
            pass
        if self.bag_log:
            self.bag_log.close()
        self.get_logger().info(f"Bag saved: {os.path.join(self.run_dir, 'bag')}")
        self.bag_proc = None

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
        self.publish_waypoints(self.waypoints, self.map_frame)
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

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        # Short spins keep Ctrl+C responsive during the wait.
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=min(0.1, max(0.0, end - time.monotonic())))

    def pause(self, seconds):
        if seconds <= 0.0:
            return
        self.get_logger().info(f"   waiting {seconds:.1f} s")
        self.spin_for(seconds)

    def replay(self):
        p = lambda name: self.get_parameter(name).value
        with open(self.file) as f:
            data = yaml.safe_load(f) or {}
        waypoints = data.get("waypoints") or []
        frame = data.get("frame_id", self.map_frame)
        if not waypoints:
            self.get_logger().error(f"No waypoints in {self.file}")
            return False
        self.publish_waypoints(waypoints, frame)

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
        goal.pose.pose = pose_from_wp(wp)
        bt = self.get_parameter("behavior_tree").value
        if bt:
            goal.behavior_tree = bt

        self.publish_active(wp, frame)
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
        if node.get_parameter("record_bag").value:
            node.start_bag()
        if node.mode == "record":
            rclpy.spin(node)
        else:
            node.replay()
            # Keep recording while the robot comes to rest after the last goal.
            if node.bag_proc is not None:
                node.spin_for(float(node.get_parameter("bag_tail_time").value))
    except KeyboardInterrupt:
        if node.mode == "record":
            node.get_logger().info(f"Saved {len(node.waypoints)} waypoints to {node.file}")
        else:
            node.cancel_active_goal()
            if node.bag_proc is not None:
                node.spin_for(2.0)  # capture the stop in the bag
    finally:
        node.stop_bag()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
