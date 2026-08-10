"""Publish a recorded map cloud and show it in the project RViz view."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import os


def generate_launch_description():
    package_share = get_package_share_directory("ultraviolet_odin1_nav")
    rviz_config = os.path.join(package_share, "config", "odin1_mapping.rviz")
    pcd_path = LaunchConfiguration("pcd_path")
    map_yaml = LaunchConfiguration("map_yaml")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "pcd_path",
                description="Absolute path to a project source_cloud.pcd file.",
            ),
            DeclareLaunchArgument(
                "map_yaml",
                description="Absolute path to the paired Nav2 map YAML file.",
            ),
            Node(
                package="ultraviolet_odin1_nav",
                executable="map_cloud_viewer.py",
                name="map_cloud_viewer",
                output="screen",
                parameters=[{"pcd_path": pcd_path, "frame_id": "map"}],
            ),
            Node(
                package="nav2_map_server",
                executable="map_server",
                name="map_server",
                output="screen",
                parameters=[{"yaml_filename": map_yaml}],
            ),
            Node(
                package="nav2_lifecycle_manager",
                executable="lifecycle_manager",
                name="saved_map_lifecycle_manager",
                output="screen",
                parameters=[
                    {
                        "autostart": True,
                        "node_names": ["map_server"],
                        "use_sim_time": False,
                    }
                ],
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                name="saved_map_rviz",
                output="screen",
                arguments=["-d", rviz_config, "-f", "map"],
            ),
        ]
    )
