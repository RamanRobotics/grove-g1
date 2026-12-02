#!/usr/bin/env python3
"""Send one ApproachObject goal and wait for the result.

Examples:
  ros2 run <your_pkg> approach_object_client --ros-args -p object_id:=cup -p working_yaw:=1.57
  ros2 run <your_pkg> approach_object_client --ros-args -p object_id:=cup -p use_current_heading:=true

Ctrl-C cancels the goal on the server before exiting.
"""
import math
import sys

import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

from g1_msgs.action import ApproachObject  # TODO: your interface package


class ApproachObjectClient(Node):
    def __init__(self):
        super().__init__('approach_object_client')
        self.declare_parameter('action_name', '/g1_base_approach/approach_object')
        self.declare_parameter('object_id', '')
        self.declare_parameter('arm', ApproachObject.Goal.ARM_RIGHT)
        # NaN means "not set": same rule as the BT node, no silent "face +x".
        self.declare_parameter('working_yaw', math.nan)
        self.declare_parameter('use_current_heading', False)
        self.declare_parameter('timeout_s', 0.0)

        action_name = self.get_parameter('action_name').value
        self._client = ActionClient(self, ApproachObject, action_name)
        self._handle = None

    def _param(self, name):
        return self.get_parameter(name).value

    def build_goal(self):
        goal = ApproachObject.Goal()

        goal.object_id = self._param('object_id')
        if not goal.object_id:
            self.get_logger().error('needs object_id (-p object_id:=<class_id>)')
            return None

        goal.arm = self._param('arm')
        if goal.arm not in (ApproachObject.Goal.ARM_LEFT, ApproachObject.Goal.ARM_RIGHT):
            self.get_logger().error(f"arm must be 'lred_blockeft' or 'right', got '{goal.arm}'")
            return None

        goal.use_current_heading = self._param('use_current_heading')
        working_yaw = self._param('working_yaw')
        if not goal.use_current_heading and math.isnan(working_yaw):
            self.get_logger().error('needs working_yaw, or use_current_heading:=true')
            return None
        goal.working_yaw = 0.0 if math.isnan(working_yaw) else working_yaw

        goal.timeout_s = self._param('timeout_s')
        return goal

    def _on_feedback(self, msg):
        fb = msg.feedback
        self.get_logger().info(
            f'[{fb.phase}] forward {fb.forward_error_m:+.3f} m, '
            f'lateral {fb.lateral_error_m:+.3f} m',
            throttle_duration_sec=0.5)

    def run(self):
        goal = self.build_goal()
        if goal is None:
            return False

        if not self._client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error(f'action server {self._client._action_name} not available')
            return False

        heading = 'current heading' if goal.use_current_heading else f'yaw {goal.working_yaw:.3f} rad'
        self.get_logger().info(f"approaching '{goal.object_id}' with {goal.arm} arm, {heading}")

        send_future = self._client.send_goal_async(goal, feedback_callback=self._on_feedback)
        rclpy.spin_until_future_complete(self, send_future)
        self._handle = send_future.result()
        if not self._handle.accepted:
            self.get_logger().error('goal rejected')
            return False

        result_future = self._handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        wrapped = result_future.result()
        result = wrapped.result

        if wrapped.status == GoalStatus.STATUS_SUCCEEDED and result.success:
            self.get_logger().info(
                f'done: object at x={result.final_x_m:.3f} m, y={result.final_y_m:.3f} m (base frame)')
            return True

        self.get_logger().error(f'failed (status {wrapped.status}): {result.message}')
        return False

    def cancel(self):
        if self._handle is None:
            return
        self.get_logger().warn('cancelling goal')
        future = self._handle.cancel_goal_async()
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)


def main():
    # Keep the context alive on Ctrl-C so we can still send the cancel request.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = ApproachObjectClient()
    try:
        ok = node.run()
    except KeyboardInterrupt:
        node.cancel()
        ok = False
    node.destroy_node()
    rclpy.try_shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
