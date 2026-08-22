"""Localize with Odin1 and preview a persistent Nav2 Goal without motion."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    package_share = get_package_share_directory("ultraviolet_odin1_nav")
    localization_launch = os.path.join(
        package_share, "launch", "odin1_localization.launch.py"
    )
    foxglove_launch = os.path.join(
        package_share, "launch", "foxglove_bridge.launch.py"
    )
    default_params = os.path.join(package_share, "config", "planner_params.yaml")
    default_mount_config = os.path.join(
        package_share, "config", "odin1_test_mount.yaml"
    )
    preview_tree = os.path.join(
        package_share, "behavior_trees", "preview_path.xml"
    )
    reject_through_poses_tree = os.path.join(
        package_share,
        "behavior_trees",
        "reject_navigate_through_poses.xml",
    )

    config_file = LaunchConfiguration("config_file")
    map_yaml = LaunchConfiguration("map_yaml")
    mount_config = LaunchConfiguration("mount_config")
    params_file = LaunchConfiguration("params_file")
    profile_params = LaunchConfiguration("profile_params")
    visualize = LaunchConfiguration("visualize")
    foxglove = LaunchConfiguration("foxglove")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config_file",
                description="Absolute path to the generated Odin1 configuration.",
            ),
            DeclareLaunchArgument(
                "map_yaml",
                description="Absolute path to the paired Nav2 map YAML file.",
            ),
            DeclareLaunchArgument(
                "params_file",
                default_value=default_params,
                description="Absolute path to the planner parameters.",
            ),
            DeclareLaunchArgument(
                "mount_config",
                default_value=default_mount_config,
                description="Absolute path to the measured Odin1 mount configuration.",
            ),
            DeclareLaunchArgument(
                "profile_params",
                description="Absolute path to validated deployment parameter overrides.",
            ),
            DeclareLaunchArgument(
                "visualize",
                default_value="false",
                description="Start RViz with map as the fixed frame.",
            ),
            DeclareLaunchArgument(
                "foxglove",
                default_value="false",
                description="Start Foxglove with restricted Nav2 goal input.",
            ),
            GroupAction(
                scoped=True,
                actions=[
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(localization_launch),
                        launch_arguments={
                            "config_file": config_file,
                            "map_yaml": map_yaml,
                            "mount_config": mount_config,
                            "visualize": visualize,
                            "foxglove": "false",
                        }.items(),
                    )
                ],
            ),
            GroupAction(
                scoped=True,
                actions=[
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(foxglove_launch),
                        launch_arguments={
                            "enabled": foxglove,
                            "allow_goal": foxglove,
                        }.items(),
                    )
                ],
            ),
            Node(
                package="ultraviolet_odin1_nav",
                executable="filter_obstacle_cloud.py",
                name="obstacle_cloud_filter",
                output="screen",
                parameters=[mount_config, params_file, profile_params],
            ),
            Node(
                package="nav2_planner",
                executable="planner_server",
                name="planner_server",
                output="screen",
                parameters=[params_file, profile_params],
            ),
            Node(
                package="nav2_bt_navigator",
                executable="bt_navigator",
                name="bt_navigator",
                output="screen",
                parameters=[
                    params_file,
                    {
                        "default_nav_to_pose_bt_xml": preview_tree,
                        "default_nav_through_poses_bt_xml": reject_through_poses_tree,
                    },
                    profile_params,
                ],
            ),
            Node(
                package="nav2_lifecycle_manager",
                executable="lifecycle_manager",
                name="planner_lifecycle_manager",
                output="screen",
                parameters=[
                    {
                        "autostart": False,
                        "node_names": ["planner_server", "bt_navigator"],
                        "use_sim_time": False,
                    }
                ],
            ),
            Node(
                package="ultraviolet_odin1_nav",
                executable="activate_planner.py",
                name="planner_activation_gate",
                output="screen",
            ),
        ]
    )
