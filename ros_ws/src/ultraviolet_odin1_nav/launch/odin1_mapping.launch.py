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
    foxglove_launch = os.path.join(
        package_share, "launch", "foxglove_bridge.launch.py"
    )
    default_config = os.path.join(package_share, "config", "odin1_mapping.yaml")
    base_occupancy_config = os.path.join(
        package_share, "config", "octomap_mapping.yaml"
    )
    default_mount_config = os.path.join(
        package_share, "config", "odin1_test_mount.yaml"
    )
    rviz_config = os.path.join(package_share, "config", "odin1_mapping.rviz")

    config_file = LaunchConfiguration("config_file")
    cloud_output = LaunchConfiguration("cloud_output")
    occupancy_config = LaunchConfiguration("occupancy_config")
    mount_config = LaunchConfiguration("mount_config")
    visualize = LaunchConfiguration("visualize")
    foxglove = LaunchConfiguration("foxglove")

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
                "occupancy_config",
                description=(
                    "Absolute path to generated deployment overrides. "
                    "The package OctoMap policy loads first."
                ),
            ),
            DeclareLaunchArgument(
                "mount_config",
                default_value=default_mount_config,
                description="Absolute path to the measured Odin1 mount configuration.",
            ),
            DeclareLaunchArgument(
                "visualize",
                default_value="false",
                description="Start the project RViz mapping view.",
            ),
            DeclareLaunchArgument(
                "foxglove",
                default_value="false",
                description="Start the restricted Foxglove bridge.",
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(foxglove_launch),
                launch_arguments={
                    "enabled": foxglove,
                    "allow_goal": "false",
                }.items(),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(odin_launch),
                launch_arguments={
                    "config_file": config_file,
                    "mount_config": mount_config,
                }.items(),
            ),
            Node(
                package="ultraviolet_odin1_nav",
                executable="map_cloud_recorder.py",
                name="map_cloud_recorder",
                output="screen",
                parameters=[
                    base_occupancy_config,
                    occupancy_config,
                    {"output_path": cloud_output},
                ],
            ),
            Node(
                package="ultraviolet_odin1_nav",
                executable="filter_mapping_cloud.py",
                name="mapping_cloud_filter",
                output="screen",
                parameters=[base_occupancy_config, occupancy_config, mount_config],
            ),
            Node(
                package="ultraviolet_odin1_nav",
                executable="calibrated_octomap_server",
                name="octomap_server",
                output="screen",
                parameters=[base_occupancy_config, occupancy_config],
                remappings=[
                    ("cloud_in", "/mapping/cloud_filtered"),
                    ("projected_map", "/mapping/occupancy_volatile"),
                ],
            ),
            Node(
                package="ultraviolet_odin1_nav",
                executable="relay_mapping_occupancy.py",
                name="mapping_occupancy_relay",
                output="screen",
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                name="odin1_mapping_rviz",
                output="screen",
                arguments=["-d", rviz_config],
                remappings=[("/map", "/mapping/occupancy")],
                condition=IfCondition(visualize),
            ),
        ]
    )
