"""Expose a restricted Foxglove connection through the host SSH tunnel."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    package_share = get_package_share_directory("ultraviolet_odin1_nav")
    default_config = os.path.join(package_share, "config", "foxglove_bridge.yaml")
    enabled = LaunchConfiguration("enabled")
    allow_goal = LaunchConfiguration("allow_goal")

    return LaunchDescription(
        [
            DeclareLaunchArgument("enabled", default_value="false"),
            DeclareLaunchArgument("allow_goal", default_value="false"),
            Node(
                package="foxglove_bridge",
                executable="foxglove_bridge",
                name="foxglove_bridge",
                output="screen",
                parameters=[default_config],
                condition=IfCondition(enabled),
            ),
            Node(
                package="ultraviolet_odin1_nav",
                executable="foxglove_nav_goal.py",
                name="foxglove_nav_goal",
                output="screen",
                condition=IfCondition(allow_goal),
            ),
        ]
    )
