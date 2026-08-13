"""Launch the disabled-by-default decision-only mission manager."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """Create the mission manager launch description."""
    config = (
        Path(get_package_share_directory("ultraviolet_mission_manager"))
        / "config"
        / "mission_manager.yaml"
    )
    enabled = LaunchConfiguration("enabled")
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "enabled",
                default_value="false",
                description="Enable decision evaluation, not robot motion",
            ),
            Node(
                package="ultraviolet_mission_manager",
                executable="mission_manager",
                name="mission_manager",
                output="screen",
                parameters=[
                    str(config),
                    {"enabled": ParameterValue(enabled, value_type=bool)},
                ],
            ),
        ]
    )
