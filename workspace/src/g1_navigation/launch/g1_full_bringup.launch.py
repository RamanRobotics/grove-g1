#!/usr/bin/env python3
"""
Combined G1 bringup:
  1. g1_hardware_bringup   (hardware drivers / sensors)
  2. g1_state_estimation   (FAST-LIO odometry)
  3. g1_navigation scan    (use_composition:=false)
  4. g1_navigation slam
  5. foxglove_bridge       (visualization)

Usage:
  ros2 launch g1_navigation g1_full_bringup.launch.py
  ros2 launch g1_navigation g1_full_bringup.launch.py startup_delay:=0.0 use_foxglove:=false
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import (
    AnyLaunchDescriptionSource,
    PythonLaunchDescriptionSource,
)
from launch.substitutions import LaunchConfiguration, PythonExpression


def launch_path(package: str, filename: str) -> str:
    return os.path.join(get_package_share_directory(package), "launch", filename)


def generate_launch_description():
    startup_delay = LaunchConfiguration("startup_delay")
    use_foxglove = LaunchConfiguration("use_foxglove")
    use_composition = LaunchConfiguration("use_composition")

    args = [
        DeclareLaunchArgument(
            "startup_delay", default_value="3.0",
            description="Seconds between stages (hardware -> odometry -> scan + SLAM).",
        ),
        DeclareLaunchArgument(
            "use_foxglove", default_value="true",
            description="Start foxglove_bridge.",
        ),
        DeclareLaunchArgument(
            "use_composition", default_value="false",
            description="Passed through to g1_navigation scan.launch.py.",
        ),
    ]

    hardware = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            launch_path("g1_hardware_bringup", "g1_hardware_bringup.launch.py")
        )
    )

    fastlio = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            launch_path("g1_state_estimation", "fastlio_odometry.launch.py")
        )
    )

    scan = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(launch_path("g1_navigation", "scan.launch.py")),
        launch_arguments={"use_composition": use_composition}.items(),
    )

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(launch_path("g1_navigation", "slam.launch.py"))
    )

    foxglove = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            launch_path("foxglove_bridge", "foxglove_bridge_launch.xml")
        ),
        condition=IfCondition(use_foxglove),
    )

    # Staged startup: sensors/TF first, then odometry, then scan + SLAM.
    return LaunchDescription(args + [
        hardware,
        foxglove,
        #TimerAction(period=startup_delay, actions=[fastlio]),
    ])
