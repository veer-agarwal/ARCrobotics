"""Load a saved Odin1 map and optionally inspect localization in RViz."""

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
    rviz_config = os.path.join(package_share, "config", "odin1_mapping.rviz")
    default_mount_config = os.path.join(
        package_share, "config", "odin1_test_mount.yaml"
    )

    config_file = LaunchConfiguration("config_file")
    map_yaml = LaunchConfiguration("map_yaml")
    mount_config = LaunchConfiguration("mount_config")
    visualize = LaunchConfiguration("visualize")
    foxglove = LaunchConfiguration("foxglove")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config_file",
                description="Absolute path to a generated Odin1 localization configuration.",
            ),
            DeclareLaunchArgument(
                "map_yaml",
                description="Absolute path to the paired Nav2 map YAML file.",
            ),
            DeclareLaunchArgument(
                "mount_config",
                default_value=default_mount_config,
                description="Absolute path to the measured Odin1 mount configuration.",
            ),
            DeclareLaunchArgument(
                "visualize",
                default_value="false",
                description="Start RViz with map as the fixed frame.",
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
                package="nav2_map_server",
                executable="map_server",
                name="localization_map_server",
                output="screen",
                parameters=[{"yaml_filename": map_yaml}],
            ),
            Node(
                package="nav2_lifecycle_manager",
                executable="lifecycle_manager",
                name="localization_map_lifecycle_manager",
                output="screen",
                parameters=[
                    {
                        "autostart": True,
                        "node_names": ["localization_map_server"],
                        "use_sim_time": False,
                    }
                ],
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                name="odin1_localization_rviz",
                output="screen",
                arguments=["-d", rviz_config, "-f", "map"],
                condition=IfCondition(visualize),
            ),
        ]
    )
