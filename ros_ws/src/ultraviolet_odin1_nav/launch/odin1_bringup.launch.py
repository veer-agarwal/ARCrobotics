"""Start only the Odin1 hardware driver for headless bring-up."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import os


def generate_launch_description():
    package_share = get_package_share_directory("ultraviolet_odin1_nav")
    default_config = os.path.join(package_share, "config", "odin1_odometry.yaml")
    default_mount_config = os.path.join(
        package_share, "config", "odin1_test_mount.yaml"
    )

    config_file = LaunchConfiguration("config_file")
    mount_config = LaunchConfiguration("mount_config")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config_file",
                default_value=default_config,
                description="Absolute path to an Odin1 control configuration.",
            ),
            DeclareLaunchArgument(
                "mount_config",
                default_value=default_mount_config,
                description="Absolute path to the measured Odin1 mount configuration.",
            ),
            Node(
                package="odin_ros_driver",
                executable="host_sdk_sample",
                name="odin1_driver",
                output="screen",
                parameters=[{"config_file": config_file}],
            ),
            Node(
                package="ultraviolet_odin1_nav",
                executable="planar_robot_frame.py",
                name="planar_robot_frame",
                output="screen",
                parameters=[mount_config],
            ),
        ]
    )
