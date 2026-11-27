#!/usr/bin/env python3
"""
Cancel active Nav2 goals (ROS 2).

Works even if the goal was sent by another node (RViz "2D Goal Pose",
BasicNavigator, a mission script, etc.), because it calls the action
server's cancel service directly with an empty goal ID + zero timestamp,
which per the ROS 2 action spec means "cancel ALL goals".

Usage:
    python3 cancel_nav2_goal.py                     # cancel navigate_to_pose
    python3 cancel_nav2_goal.py --all               # cancel every Nav2 action
    python3 cancel_nav2_goal.py --ns /robot1        # namespaced robot
    python3 cancel_nav2_goal.py --action follow_waypoints
"""

import argparse
import sys

import rclpy
from rclpy.node import Node
from action_msgs.srv import CancelGoal

NAV2_ACTIONS = [
    "navigate_to_pose",
    "navigate_through_poses",
    "follow_waypoints",
    "follow_path",
    "compute_path_to_pose",
]

RETURN_CODES = {
    CancelGoal.Response.ERROR_NONE: "OK - cancel accepted",
    CancelGoal.Response.ERROR_REJECTED: "Rejected by server",
    CancelGoal.Response.ERROR_UNKNOWN_GOAL_ID: "No matching goal",
    CancelGoal.Response.ERROR_GOAL_TERMINATED: "Goal already finished",
}


class Nav2GoalCanceller(Node):
    def __init__(self):
        super().__init__("nav2_goal_canceller")

    def cancel_all(self, action_name: str, timeout: float = 3.0) -> bool:
        srv_name = f"{action_name}/_action/cancel_goal"
        client = self.create_client(CancelGoal, srv_name)

        if not client.wait_for_service(timeout_sec=timeout):
            self.get_logger().warn(f"[{action_name}] cancel service not available")
            return False

        # Empty request: goal_id all zeros + stamp zero => cancel ALL goals
        request = CancelGoal.Request()

        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)

        if not future.done() or future.result() is None:
            self.get_logger().error(f"[{action_name}] cancel call timed out")
            return False

        resp = future.result()
        msg = RETURN_CODES.get(resp.return_code, f"code {resp.return_code}")
        n = len(resp.goals_canceling)
        self.get_logger().info(f"[{action_name}] {msg}, goals canceling: {n}")
        return resp.return_code == CancelGoal.Response.ERROR_NONE and n > 0


def main():
    parser = argparse.ArgumentParser(description="Cancel Nav2 goals")
    parser.add_argument("--action", default="navigate_to_pose",
                        help="Action name (default: navigate_to_pose)")
    parser.add_argument("--all", action="store_true",
                        help="Cancel all common Nav2 actions")
    parser.add_argument("--ns", default="",
                        help="Robot namespace, e.g. /robot1")
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    node = Nav2GoalCanceller()

    ns = args.ns.rstrip("/")
    actions = NAV2_ACTIONS if args.all else [args.action]

    any_cancelled = False
    try:
        for name in actions:
            full_name = f"{ns}/{name.lstrip('/')}" if ns else f"/{name.lstrip('/')}"
            any_cancelled |= node.cancel_all(full_name)
    finally:
        node.destroy_node()
        rclpy.shutdown()

    sys.exit(0 if any_cancelled else 1)


if __name__ == "__main__":
    main()
