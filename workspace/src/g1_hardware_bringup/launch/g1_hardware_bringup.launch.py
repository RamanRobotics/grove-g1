"""
Bringup for the Unitree G1 23-DoF.

  /cmd_vel (Twist)                  -> g1_cmd_vel_bridge        -> /api/<service>/request
  /upper_body/joint_command (JS)    -> g1_upper_body_bridge     -> /arm_sdk
  /lowstate                         -> g1_joint_state_publisher -> /joint_states
  /joint_states + URDF              -> robot_state_publisher    -> /tf, /tf_static, /robot_description

Usage:
  ros2 launch g1_hardware_bringup g1_hardware_bringup.launch.py
  ros2 launch g1_hardware_bringup g1_hardware_bringup.launch.py use_rviz:=true publish_imu_tf:=true
  ros2 launch g1_hardware_bringup g1_hardware_bringup.launch.py use_lidar:=true use_livox:=true
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('g1_hardware_bringup')

    params_file = LaunchConfiguration('params_file')
    urdf = LaunchConfiguration('urdf')
    use_cmd_vel = LaunchConfiguration('use_cmd_vel')
    use_upper_body = LaunchConfiguration('use_upper_body')
    use_rviz = LaunchConfiguration('use_rviz')
    use_livox = LaunchConfiguration('use_livox')

    args = [
        DeclareLaunchArgument('params_file',
                              default_value=os.path.join(share, 'config', 'g1_hardware_bringup.yaml'),
                              description='Node parameter file'),
        DeclareLaunchArgument('urdf',
                              default_value=os.path.join(share, 'urdf', 'g1_23dof.urdf'),
                              description='Robot URDF used by robot_state_publisher'),
        DeclareLaunchArgument('use_cmd_vel', default_value='true',
                              description='Start the /cmd_vel walking bridge'),
        DeclareLaunchArgument('use_upper_body', default_value='true',
                              description='Start the upper-body joint command bridge'),
        DeclareLaunchArgument('service_name', default_value='sport',
                              description='Locomotion API service: sport (ai_sport >= 8.2) or loco'),
        DeclareLaunchArgument('auto_engage', default_value='false',
                              description='Engage the upper-body bridge at startup'),
        DeclareLaunchArgument('publish_imu_tf', default_value='false',
                              description='Publish world -> pelvis rotation from the IMU'),
        DeclareLaunchArgument('use_rviz', default_value='false', description='Start RViz'),
        DeclareLaunchArgument('use_lidar', default_value='false',
                              description='Start the Livox MID-360 driver (run on the Jetson, 192.168.123.164)'),
        DeclareLaunchArgument('lidar_config',
                              default_value=os.path.join(share, 'config', 'MID360_config.json'),
                              description='Livox driver JSON config'),
        DeclareLaunchArgument('lidar_xfer_format', default_value='1',
                              description='0 = PointCloud2, 1 = Livox CustomMsg (FAST-LIO)'),
        DeclareLaunchArgument('lidar_frame', default_value='livox_frame',
                              description='frame_id of the lidar points, attached to mid360_link'),
        DeclareLaunchArgument('use_livox', default_value='false',
                              description='Republish Livox CustomMsg as PointCloud2 on /livox/points'),
    ]

    robot_description = ParameterValue(Command(['cat ', urdf]), value_type=str)

    def as_bool(name):
        return ParameterValue(LaunchConfiguration(name), value_type=bool)

    nodes = [
        Node(
            package='g1_hardware_bringup', executable='g1_joint_state_publisher',
            name='g1_joint_state_publisher', output='screen',
            parameters=[params_file, {'dof': 23, 'publish_imu_tf': as_bool('publish_imu_tf')}],
        ),
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            name='robot_state_publisher', output='screen',
            parameters=[{'robot_description': robot_description}],
        ),
        Node(
            package='g1_hardware_bringup', executable='g1_cmd_vel_bridge',
            name='g1_cmd_vel_bridge', output='screen',
            condition=IfCondition(use_cmd_vel),
            parameters=[params_file, {'service_name': LaunchConfiguration('service_name')}],
        ),
        Node(
            package='g1_hardware_bringup', executable='g1_upper_body_bridge',
            name='g1_upper_body_bridge', output='screen',
            condition=IfCondition(use_upper_body),
            parameters=[params_file, {'dof': 23, 'auto_engage': as_bool('auto_engage')}],
        ),
        Node(
            package='livox_ros_driver2', executable='livox_ros_driver2_node',
            name='livox_lidar_publisher', output='screen',
            condition=IfCondition(LaunchConfiguration('use_lidar')),
            parameters=[{
                'xfer_format': ParameterValue(LaunchConfiguration('lidar_xfer_format'),
                                              value_type=int),
                'multi_topic': 0,
                'data_src': 0,
                'publish_freq': 10.0,
                'output_data_type': 0,
                'frame_id': LaunchConfiguration('lidar_frame'),
                'user_config_path': LaunchConfiguration('lidar_config'),
                'cmdline_input_bd_code': 'livox0000000001',
            }],
        ),
        # The JSON extrinsics are all zero, so the points are in the sensor frame,
        # which is mid360_link in the URDF (torso_link -> mid360_link, mounted upside down).
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            name='mid360_to_livox_frame', output='screen',
            condition=IfCondition(LaunchConfiguration('use_lidar')),
            arguments=['0', '0', '0', '0', '0', '0', 'mid360_link',
                       LaunchConfiguration('lidar_frame')],
        ),
        Node(
            package='g1_hardware_bringup', executable='livox_to_pointcloud2',
            name='livox_to_pointcloud2', output='screen',
            condition=IfCondition(use_livox),
        ),
        Node(
            package='rviz2', executable='rviz2', name='rviz2', output='screen',
            arguments=['-d', os.path.join(share, 'rviz', 'g1.rviz')],
            condition=IfCondition(use_rviz),
        ),
      Node(
           package="g1_hardware_bringup",
           executable="g1_odom_publisher",
           name="g1_odom_publisher",
           output="screen"),
    ]

    return LaunchDescription(args + nodes)
