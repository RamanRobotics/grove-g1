"""MoveIt on the real 23-DOF G1, through ros2_control over g1_upper_body_bridge's topics.

Run on top of g1_navigation's g1_full_bringup.launch.py (or g1_hardware_bringup's launch), which
already provides /joint_states, /tf, /robot_description and the bridge:

    MoveIt (move_group) --FollowJointTrajectory--> arm_trajectory_controller
      -> G1UpperBodyTopicSystem (joint_state_topic_hardware_interface)
      -> /upper_body/joint_command -> g1_upper_body_bridge -> /arm_sdk -> robot
    /upper_body/joint_states (bridge) -> G1UpperBodyTopicSystem state interfaces

controller_manager reads the ros2_control block from /robot_description, which
robot_state_publisher serves from g1_hardware_bringup/urdf/g1_23dof.urdf, so there is one model.

The controller is loaded INACTIVE by default. Activating it makes it hold the arms where they are
measured at that moment, so do it after engaging the bridge:

    ros2 service call /g1_upper_body_bridge/engage std_srvs/srv/Trigger
    ros2 control switch_controllers --activate arm_trajectory_controller

Usage:
    ros2 launch g1_moveit_config g1_23dof_real.launch.py
    ros2 launch g1_moveit_config g1_23dof_real.launch.py use_rviz:=false
    ros2 launch g1_moveit_config g1_23dof_real.launch.py activate_controller:=true

    # dry run, no robot (isolated domain!)
    ROS_DOMAIN_ID=77 ros2 launch g1_moveit_config g1_23dof_real.launch.py fake_robot:=true
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

CONFIG_SHARE = get_package_share_directory("g1_moveit_config")
ROBOT, HAND = "g1_23dof", "dummy"
CONTROLLER = "arm_trajectory_controller"


def _launch(name):
    return os.path.join(CONFIG_SHARE, "launch", name)


def _spawner(context, *args, **kwargs):
    spawner_args = [
        CONTROLLER,
        "--controller-manager",
        "/controller_manager",
        "--param-file",
        LaunchConfiguration("controllers_file").perform(context),
    ]
    if LaunchConfiguration("activate_controller").perform(context).lower() != "true":
        spawner_args.append("--inactive")
    return [
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=spawner_args,
            output="screen",
        )
    ]


def generate_launch_description():
    controllers_file = LaunchConfiguration("controllers_file")

    args = [
        DeclareLaunchArgument(
            "controllers_file",
            default_value=os.path.join(CONFIG_SHARE, "config", "ros2_controllers_23dof_topic.yaml"),
            description="controller_manager and arm_trajectory_controller parameters.",
        ),
        DeclareLaunchArgument(
            "activate_controller",
            default_value="false",
            description="Spawn arm_trajectory_controller active. Leave false on the robot: "
            "engage the bridge first, then activate it with `ros2 control switch_controllers`.",
        ),
        DeclareLaunchArgument(
            "use_rviz",
            default_value="true",
            description="Start RViz with the MotionPlanning panel.",
        ),
        DeclareLaunchArgument(
            "fake_robot",
            default_value="false",
            description="Dry run with no robot: also start fake_g1_upper_body.py (stands in for "
            "the bridge and g1_joint_state_publisher) and robot_state_publisher with "
            "g1_hardware_bringup's URDF. NEVER with the real bringup running; use an isolated "
            "ROS_DOMAIN_ID.",
        ),
    ]

    fake = IfCondition(LaunchConfiguration("fake_robot"))
    fake_nodes = [
        Node(
            package="g1_moveit_config",
            executable="fake_g1_upper_body.py",
            output="screen",
            condition=fake,
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            output="screen",
            condition=fake,
            parameters=[
                {
                    "robot_description": ParameterValue(
                        Command(
                            [
                                "cat ",
                                os.path.join(
                                    get_package_share_directory("g1_hardware_bringup"),
                                    "urdf",
                                    "g1_23dof.urdf",
                                ),
                            ]
                        ),
                        value_type=str,
                    )
                }
            ],
        ),
    ]

    # The hardware component (joint_state_topic_hardware_interface) is loaded in this process.
    # robot_description comes from robot_state_publisher's topic, the one already running.
    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        output="screen",
        parameters=[controllers_file],
        remappings=[("~/robot_description", "/robot_description")],
    )

    move_group = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(_launch("move_group.launch.py")),
        launch_arguments={"robot": ROBOT, "hand": HAND}.items(),
    )

    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(_launch("moveit_rviz.launch.py")),
        launch_arguments={"robot": ROBOT, "hand": HAND}.items(),
        condition=IfCondition(LaunchConfiguration("use_rviz")),
    )

    return LaunchDescription(
        args + fake_nodes + [control_node, OpaqueFunction(function=_spawner), move_group, rviz]
    )
