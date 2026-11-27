#!/usr/bin/env python3
"""
g1_joint_state_publisher.py
Converts the G1's /lowstate (unitree_hg/LowState) into:
  - a standard full-body /joint_states (sensor_msgs/JointState) using the joint
    names from Unitree's G1 URDF. robot_state_publisher then turns
    /joint_states + URDF into /tf.
  - a standard /imu/data (sensor_msgs/Imu) from the robot's IMU
    (orientation, angular velocity, linear acceleration).

Optionally publishes world -> pelvis rotation from the robot IMU, so the model
tilts in RViz the way the real robot does (orientation only, no position).

Usage (robot computer):
  source /opt/ros/foxy/setup.bash
  source ~/unitree_ros2/setup.sh
  python3 g1_joint_state_publisher.py --ros-args -p dof:=23
Parameters:
  dof              23 or 29                                   default 23
  rate_hz          /joint_states publish rate                 default 50.0
  publish_imu_tf   publish world -> pelvis rotation from IMU  default false
  world_frame      parent frame for the IMU transform         default world
  base_frame       URDF root link                             default pelvis
  publish_imu      publish sensor_msgs/Imu                    default true
  imu_topic        topic for the Imu message                  default /imu/data
  imu_frame        frame_id of the Imu message (URDF link)    default imu_in_pelvis
  imu_rate_hz      Imu publish rate                           default 200.0
  orientation_cov  diagonal variance of orientation (rad^2)   default 0.0 (unknown)
  gyro_cov         diagonal variance of angular vel ((rad/s)^2) default 0.0 (unknown)
  accel_cov        diagonal variance of linear acc ((m/s^2)^2)  default 0.0 (unknown)
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState, Imu
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
from unitree_hg.msg import LowState

# Motor index -> URDF joint name (G1, unitree_hg ordering)
JOINTS_29DOF = {
    0: "left_hip_pitch_joint", 1: "left_hip_roll_joint", 2: "left_hip_yaw_joint",
    3: "left_knee_joint", 4: "left_ankle_pitch_joint", 5: "left_ankle_roll_joint",
    6: "right_hip_pitch_joint", 7: "right_hip_roll_joint", 8: "right_hip_yaw_joint",
    9: "right_knee_joint", 10: "right_ankle_pitch_joint", 11: "right_ankle_roll_joint",
    12: "waist_yaw_joint", 13: "waist_roll_joint", 14: "waist_pitch_joint",
    15: "left_shoulder_pitch_joint", 16: "left_shoulder_roll_joint",
    17: "left_shoulder_yaw_joint", 18: "left_elbow_joint",
    19: "left_wrist_roll_joint", 20: "left_wrist_pitch_joint", 21: "left_wrist_yaw_joint",
    22: "right_shoulder_pitch_joint", 23: "right_shoulder_roll_joint",
    24: "right_shoulder_yaw_joint", 25: "right_elbow_joint",
    26: "right_wrist_roll_joint", 27: "right_wrist_pitch_joint", 28: "right_wrist_yaw_joint",
}
# 23-DoF: same motor numbering, minus waist roll/pitch and wrist pitch/yaw
JOINTS_23DOF = {i: n for i, n in JOINTS_29DOF.items() if i not in (13, 14, 20, 21, 27, 28)}


def normalized_quaternion(q):
    """Unitree order (w, x, y, z) -> normalized (w, x, y, z); identity if invalid."""
    w, x, y, z = (float(v) for v in q)
    n = math.sqrt(w * w + x * x + y * y + z * z)
    if n < 1e-6:
        return 1.0, 0.0, 0.0, 0.0
    return w / n, x / n, y / n, z / n


def diag_cov(variance):
    return [variance, 0.0, 0.0,
            0.0, variance, 0.0,
            0.0, 0.0, variance]


class G1JointStatePublisher(Node):
    def __init__(self):
        super().__init__("g1_joint_state_publisher")
        self.declare_parameter("dof", 23)
        self.declare_parameter("rate_hz", 50.0)
        self.declare_parameter("publish_imu_tf", False)
        self.declare_parameter("world_frame", "world")
        self.declare_parameter("base_frame", "pelvis")
        self.declare_parameter("publish_imu", True)
        self.declare_parameter("imu_topic", "/imu_sensor_broadcaster/imu")
        self.declare_parameter("imu_frame", "imu_in_pelvis")
        self.declare_parameter("imu_rate_hz", 200.0)
        self.declare_parameter("orientation_cov", 0.0)
        self.declare_parameter("gyro_cov", 0.0)
        self.declare_parameter("accel_cov", 0.0)

        dof = self.get_parameter("dof").value
        self.joints = JOINTS_29DOF if dof == 29 else JOINTS_23DOF
        self.names = list(self.joints.values())
        self.indices = list(self.joints.keys())
        self.publish_imu_tf = self.get_parameter("publish_imu_tf").value
        self.world_frame = self.get_parameter("world_frame").value
        self.base_frame = self.get_parameter("base_frame").value

        self.publish_imu = self.get_parameter("publish_imu").value
        self.imu_frame = self.get_parameter("imu_frame").value
        self.orientation_cov = diag_cov(float(self.get_parameter("orientation_cov").value))
        self.gyro_cov = diag_cov(float(self.get_parameter("gyro_cov").value))
        self.accel_cov = diag_cov(float(self.get_parameter("accel_cov").value))

        self.low_state = None
        self.create_subscription(LowState, "/lowstate", self.on_low_state, 10)
        self.pub = self.create_publisher(JointState, "/joint_states", 10)
        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_imu_tf else None
        # /lowstate arrives at ~500 Hz; publish at a lower, fixed rate
        self.create_timer(1.0 / self.get_parameter("rate_hz").value, self.on_timer)

        self.imu_pub = None
        if self.publish_imu:
            imu_topic = self.get_parameter("imu_topic").value
            self.imu_pub = self.create_publisher(Imu, imu_topic, qos_profile_sensor_data)
            self.create_timer(1.0 / self.get_parameter("imu_rate_hz").value, self.on_imu_timer)
            self.get_logger().info(f"Publishing {imu_topic} in frame '{self.imu_frame}'")

        self.get_logger().info(f"Publishing /joint_states for {dof}-DoF G1 ({len(self.names)} joints)")

    def on_low_state(self, msg: LowState):
        self.low_state = msg

    def on_timer(self):
        if self.low_state is None:
            self.get_logger().info("Waiting for /lowstate...", throttle_duration_sec=2.0)
            return
        stamp = self.get_clock().now().to_msg()
        ms = self.low_state.motor_state

        js = JointState()
        js.header.stamp = stamp
        js.name = self.names
        js.position = [float(ms[i].q) for i in self.indices]
        js.velocity = [float(ms[i].dq) for i in self.indices]
        js.effort = [float(ms[i].tau_est) for i in self.indices]
        self.pub.publish(js)

        if self.tf_broadcaster is not None:
            w, x, y, z = normalized_quaternion(self.low_state.imu_state.quaternion)
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = self.world_frame
            t.child_frame_id = self.base_frame
            t.transform.translation.z = 0.0
            t.transform.rotation.w = w
            t.transform.rotation.x = x
            t.transform.rotation.y = y
            t.transform.rotation.z = z
            self.tf_broadcaster.sendTransform(t)

    def on_imu_timer(self):
        if self.low_state is None:
            return
        imu_state = self.low_state.imu_state

        imu = Imu()
        imu.header.stamp = self.get_clock().now().to_msg()
        imu.header.frame_id = self.imu_frame

        # Orientation: Unitree order is w, x, y, z
        w, x, y, z = normalized_quaternion(imu_state.quaternion)
        imu.orientation.w = w
        imu.orientation.x = x
        imu.orientation.y = y
        imu.orientation.z = z

        # Angular velocity (rad/s) from the gyroscope
        g = imu_state.gyroscope
        imu.angular_velocity.x = float(g[0])
        imu.angular_velocity.y = float(g[1])
        imu.angular_velocity.z = float(g[2])

        # Linear acceleration (m/s^2), includes gravity
        a = imu_state.accelerometer
        imu.linear_acceleration.x = float(a[0])
        imu.linear_acceleration.y = float(a[1])
        imu.linear_acceleration.z = float(a[2])

        # All-zero covariance means "unknown" per sensor_msgs/Imu convention
        imu.orientation_covariance = self.orientation_cov
        imu.angular_velocity_covariance = self.gyro_cov
        imu.linear_acceleration_covariance = self.accel_cov

        self.imu_pub.publish(imu)


def main():
    rclpy.init()
    node = G1JointStatePublisher()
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
