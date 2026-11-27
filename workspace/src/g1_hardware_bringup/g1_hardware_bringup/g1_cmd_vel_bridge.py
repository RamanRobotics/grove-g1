#!/usr/bin/env python3
"""
g1_cmd_vel_bridge.py
Subscribe to geometry_msgs/Twist on /cmd_vel and drive the Unitree G1 through the
built-in high-level locomotion service, using ONLY ROS 2 (unitree_ros2 messages).

Why pure ROS 2: running rclpy (rmw_cyclonedds) and unitree_sdk2py in the same
process makes two CycloneDDS stacks fight over domain 0 / the network interface.
Here we publish the same RPC request that LocoClient.SetVelocity() sends
(api_id 7105) straight onto /api/<service>/request, so there is only one DDS stack.

Usage (robot computer, with these sourced first):
  source /opt/ros/foxy/setup.bash
  source ~/unitree_ros2/setup.sh
  python3 g1_cmd_vel_bridge.py
Options:
  python3 g1_cmd_vel_bridge.py --ros-args -p service_name:=sport -p max_vx:=0.3

Requirements:
  - unitree_ros2 built and sourced (provides unitree_api messages)
  - Robot in Main Operation Control (R1+X on the remote), NOT debug mode
  - service_name: "sport" on newer firmware (ai_sport >= 8.2), "loco" on older.
    Check with:  ros2 topic list | grep api
"""

import json

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from unitree_api.msg import Request, Response

API_ID_SET_VELOCITY = 7105  # ROBOT_API_ID_LOCO_SET_VELOCITY


def clamp(value, limit):
    return max(-limit, min(limit, value))


class G1CmdVelBridge(Node):
    def __init__(self):
        super().__init__("g1_cmd_vel_bridge")

        # Parameters (start conservative; raise limits once you trust the setup)
        self.declare_parameter("service_name", "sport")  # "loco" on older firmware
        self.declare_parameter("max_vx", 0.5)       # m/s
        self.declare_parameter("max_vy", 0.3)       # m/s
        self.declare_parameter("max_vyaw", 0.8)     # rad/s
        self.declare_parameter("rate_hz", 20.0)     # how often the command is re-sent
        self.declare_parameter("cmd_timeout", 0.5)  # s without cmd_vel -> stop
        # Each command only stays valid on the robot for this long, so if this
        # node crashes or the network drops, the robot stops by itself.
        self.declare_parameter("velocity_duration", 0.5)  # s

        service = self.get_parameter("service_name").value
        self.max_vx = self.get_parameter("max_vx").value
        self.max_vy = self.get_parameter("max_vy").value
        self.max_vyaw = self.get_parameter("max_vyaw").value
        self.cmd_timeout = self.get_parameter("cmd_timeout").value
        self.velocity_duration = self.get_parameter("velocity_duration").value
        rate_hz = self.get_parameter("rate_hz").value

        req_topic = f"/api/{service}/request"
        resp_topic = f"/api/{service}/response"
        self.req_pub = self.create_publisher(Request, req_topic, 10)
        self.create_subscription(Response, resp_topic, self.on_response, 10)

        self.vx = self.vy = self.vyaw = 0.0
        self.last_cmd_time = None
        self.stopped = True
        self.req_id = 0
        self.last_error_code = 0

        self.create_subscription(Twist, "cmd_vel", self.on_cmd_vel, 10)
        self.create_timer(1.0 / rate_hz, self.on_timer)
        self.get_logger().info(
            f"Bridging /cmd_vel -> {req_topic} (api_id {API_ID_SET_VELOCITY}). "
            "Robot must be in Main Operation Control (R1+X)."
        )

    def on_cmd_vel(self, msg: Twist):
        self.vx = clamp(msg.linear.x, self.max_vx)
        self.vy = clamp(msg.linear.y, self.max_vy)
        self.vyaw = clamp(msg.angular.z, self.max_vyaw)
        self.last_cmd_time = self.get_clock().now()

    def on_timer(self):
        # Watchdog: if commands stop arriving, command zero velocity once
        if self.last_cmd_time is None:
            return
        age = (self.get_clock().now() - self.last_cmd_time).nanoseconds * 1e-9
        if age > self.cmd_timeout:
            if not self.stopped:
                self.send(0.0, 0.0, 0.0)
                self.stopped = True
                self.get_logger().warn("cmd_vel timeout -> zero velocity")
            return

        self.send(self.vx, self.vy, self.vyaw)
        self.stopped = False

    def send(self, vx, vy, vyaw):
        self.req_id += 1
        req = Request()
        req.header.identity.id = self.req_id
        req.header.identity.api_id = API_ID_SET_VELOCITY
        req.parameter = json.dumps(
            {"velocity": [float(vx), float(vy), float(vyaw)],
             "duration": float(self.velocity_duration)}
        )
        self.req_pub.publish(req)

    def on_response(self, msg: Response):
        # Report errors for our velocity requests (e.g. 7301 = locomotion state
        # not available -> robot is not in Main Operation Control).
        if msg.header.identity.api_id != API_ID_SET_VELOCITY:
            return
        code = msg.header.status.code
        if code != 0 and code != self.last_error_code:
            self.get_logger().error(
                f"SetVelocity rejected by robot, error code {code}. "
                "Is the robot standing in Main Operation Control (R1+X)?"
            )
        self.last_error_code = code

    def shutdown(self):
        # Publish a few zero commands so at least one gets through
        for _ in range(3):
            self.send(0.0, 0.0, 0.0)


def main():
    rclpy.init()
    node = G1CmdVelBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
