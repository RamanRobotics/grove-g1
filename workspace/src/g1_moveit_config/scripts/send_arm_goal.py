#!/usr/bin/env python3
"""Send one MoveIt goal to move_group (plan + execute) from the command line.

Goal kinds (pick one):
  --named NAME            an SRDF group_state: home, zero, tucked, ready, reach_front, carry
  --joints J=V [J=V ...]  joint targets in rad, e.g. left_elbow_joint=1.2
  --position X Y Z        a position for the group's hand tip (<side>_hand_tip), in --frame.
                          Orientation is free: the 23-DOF arms have 5 joints (position-only IK).

Examples:
  ros2 run g1_moveit_config send_arm_goal.py --group left_arm --named ready
  ros2 run g1_moveit_config send_arm_goal.py --group right_arm --joints right_elbow_joint=1.0
  ros2 run g1_moveit_config send_arm_goal.py --group left_arm --position 0.30 0.20 0.10
  ros2 run g1_moveit_config send_arm_goal.py --group both_arms --named home --plan-only
"""

import argparse
import sys
import xml.etree.ElementTree as ET

import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    BoundingVolume,
    Constraints,
    JointConstraint,
    MoveItErrorCodes,
    PositionConstraint,
)
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import String

ERROR_NAMES = {
    v: k for k, v in vars(MoveItErrorCodes).items() if k.isupper() and isinstance(v, int)
}


def named_state(srdf, group, name):
    """Joint values of <group_state name=... group=...> in the SRDF text (parsed as XML: xacro
    reorders attributes, so a text match is not reliable)."""
    for gs in ET.fromstring(srdf).iter("group_state"):
        if gs.get("name") == name and gs.get("group") == group:
            return {j.get("name"): float(j.get("value")) for j in gs.iter("joint")}
    return None


class GoalSender(Node):
    def __init__(self):
        super().__init__("send_arm_goal")
        self.client = ActionClient(self, MoveGroup, "/move_action")
        self.srdf = None

    def fetch_srdf(self, timeout=5.0):
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(
            String, "/robot_description_semantic", lambda m: setattr(self, "srdf", m.data), qos
        )
        end = self.get_clock().now().nanoseconds + int(timeout * 1e9)
        while self.srdf is None and self.get_clock().now().nanoseconds < end:
            rclpy.spin_once(self, timeout_sec=0.1)
        return self.srdf


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("--group", default="left_arm", help="left_arm, right_arm or both_arms")
    kind = ap.add_mutually_exclusive_group(required=True)
    kind.add_argument("--named")
    kind.add_argument("--joints", nargs="+", metavar="JOINT=RAD")
    kind.add_argument("--position", nargs=3, type=float, metavar=("X", "Y", "Z"))
    ap.add_argument("--frame", default="pelvis", help="frame of --position (default pelvis)")
    ap.add_argument("--link", default=None, help="link for --position (default <side>_hand_tip)")
    ap.add_argument("--tolerance", type=float, default=0.01, help="--position box half-size [m]")
    ap.add_argument("--velocity-scaling", type=float, default=0.2)
    ap.add_argument("--acceleration-scaling", type=float, default=0.2)
    ap.add_argument("--planning-time", type=float, default=5.0)
    ap.add_argument("--plan-only", action="store_true", help="plan, do not execute")
    args = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    rclpy.init()
    node = GoalSender()
    log = node.get_logger()

    goal_c = Constraints()
    if args.named or args.joints:
        if args.named:
            srdf = node.fetch_srdf()
            if srdf is None:
                log.error("No /robot_description_semantic: is move_group running?")
                return 1
            targets = named_state(srdf, args.group, args.named)
            if targets is None:
                log.error(f"No group_state '{args.named}' for group '{args.group}' in the SRDF")
                return 1
        else:
            targets = {}
            for item in args.joints:
                j, _, v = item.partition("=")
                targets[j] = float(v)
        for j, v in targets.items():
            goal_c.joint_constraints.append(
                JointConstraint(
                    joint_name=j,
                    position=v,
                    tolerance_above=0.01,
                    tolerance_below=0.01,
                    weight=1.0,
                )
            )
        log.info(f"Joint goal for {args.group}: {targets}")
    else:
        if args.group == "both_arms" and not args.link:
            log.error("--position needs --group left_arm or right_arm (or an explicit --link)")
            return 1
        link = args.link or f"{args.group.split('_')[0]}_hand_tip"
        pc = PositionConstraint()
        pc.header.frame_id = args.frame
        pc.link_name = link
        box = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[2 * args.tolerance] * 3)
        bv = BoundingVolume()
        bv.primitives.append(box)
        p = Pose()
        p.position.x, p.position.y, p.position.z = args.position
        p.orientation.w = 1.0
        bv.primitive_poses.append(p)
        pc.constraint_region = bv
        pc.weight = 1.0
        goal_c.position_constraints.append(pc)
        log.info(f"Position goal for {link} in {args.frame}: {args.position}")

    goal = MoveGroup.Goal()
    req = goal.request
    req.group_name = args.group
    req.num_planning_attempts = 5
    req.allowed_planning_time = args.planning_time
    req.max_velocity_scaling_factor = args.velocity_scaling
    req.max_acceleration_scaling_factor = args.acceleration_scaling
    req.start_state.is_diff = True  # start from the current measured state
    req.goal_constraints.append(goal_c)
    goal.planning_options.plan_only = args.plan_only
    goal.planning_options.replan = False

    if not node.client.wait_for_server(timeout_sec=10.0):
        log.error("/move_action not available: is move_group running?")
        return 1
    send = node.client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, send)
    handle = send.result()
    if not handle.accepted:
        log.error("Goal rejected")
        return 1
    res_f = handle.get_result_async()
    rclpy.spin_until_future_complete(node, res_f)
    code = res_f.result().result.error_code.val
    name = ERROR_NAMES.get(code, str(code))
    (log.info if code == MoveItErrorCodes.SUCCESS else log.error)(f"Result: {name}")
    node.destroy_node()
    rclpy.shutdown()
    return 0 if code == MoveItErrorCodes.SUCCESS else 2


if __name__ == "__main__":
    sys.exit(main())
