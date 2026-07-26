"""Start Odin1 mapping with an optional local RViz view."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import os


def generate_launch_description():
    package_share = get_package_share_directory("ultraviolet_odin1_nav")
    odin_launch = os.path.join(package_share, "launch", "odin1_bringup.launch.py")
    default_config = os.path.join(package_share, "config", "odin1_mapping.yaml")
    rviz_config = os.path.join(package_share, "config", "odin1_mapping.rviz")

    config_file = LaunchConfiguration("config_file")
    cloud_output = LaunchConfiguration("cloud_output")
    visualize = LaunchConfiguration("visualize")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config_file",
                default_value=default_config,
                description="Absolute path to an Odin1 mapping configuration.",
            ),
            DeclareLaunchArgument(
                "cloud_output",
                description="Absolute path for the voxel-filtered mapping PCD.",
            ),
            DeclareLaunchArgument(
                "visualize",
                default_value="false",
                description="Start the project RViz mapping view.",
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(odin_launch),
                launch_arguments={"config_file": config_file}.items(),
            ),
            Node(
                package="ultraviolet_odin1_nav",
                executable="map_cloud_recorder.py",
                name="map_cloud_recorder",
                output="screen",
                parameters=[{"output_path": cloud_output}],
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                name="odin1_mapping_rviz",
                output="screen",
                arguments=["-d", rviz_config],
                condition=IfCondition(visualize),
            ),
        ]
    )
