"""Start saved-map Odin1 localization and the standard Nav2 navigation loop."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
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
    default_params = os.path.join(package_share, "config", "nav2_params.yaml")
    default_mount_config = os.path.join(
        package_share, "config", "odin1_test_mount.yaml"
    )

    config_file = LaunchConfiguration("config_file")
    map_yaml = LaunchConfiguration("map_yaml")
    mount_config = LaunchConfiguration("mount_config")
    params_file = LaunchConfiguration("params_file")
    profile_params = LaunchConfiguration("profile_params")
    visualize = LaunchConfiguration("visualize")
    foxglove = LaunchConfiguration("foxglove")

    lifecycle_nodes = [
        "controller_server",
        "smoother_server",
        "planner_server",
        "behavior_server",
        "bt_navigator",
        "waypoint_follower",
        "velocity_smoother",
        "collision_monitor",
    ]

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
                description="Absolute path to the Nav2 parameters.",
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
                description="Start RViz with the Nav2 controls.",
            ),
            DeclareLaunchArgument(
                "foxglove",
                default_value="false",
                description="Start Foxglove with restricted Nav2 goal input.",
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(localization_launch),
                launch_arguments={
                    "config_file": config_file,
                    "map_yaml": map_yaml,
                    "mount_config": mount_config,
                    "visualize": visualize,
                }.items(),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(foxglove_launch),
                launch_arguments={
                    "enabled": foxglove,
                    "allow_goal": foxglove,
                }.items(),
            ),
            Node(
                package="ultraviolet_odin1_nav",
                executable="filter_obstacle_cloud.py",
                name="obstacle_cloud_filter",
                output="screen",
                parameters=[mount_config, params_file, profile_params],
            ),
            Node(
                package="nav2_controller",
                executable="controller_server",
                name="controller_server",
                output="screen",
                parameters=[params_file, profile_params],
                remappings=[("cmd_vel", "cmd_vel_nav")],
            ),
            Node(
                package="nav2_smoother",
                executable="smoother_server",
                name="smoother_server",
                output="screen",
                parameters=[params_file, profile_params],
            ),
            Node(
                package="nav2_planner",
                executable="planner_server",
                name="planner_server",
                output="screen",
                parameters=[params_file, profile_params],
            ),
            Node(
                package="nav2_behaviors",
                executable="behavior_server",
                name="behavior_server",
                output="screen",
                parameters=[params_file, profile_params],
            ),
            Node(
                package="nav2_bt_navigator",
                executable="bt_navigator",
                name="bt_navigator",
                output="screen",
                parameters=[params_file, profile_params],
            ),
            Node(
                package="nav2_waypoint_follower",
                executable="waypoint_follower",
                name="waypoint_follower",
                output="screen",
                parameters=[params_file, profile_params],
            ),
            Node(
                package="nav2_velocity_smoother",
                executable="velocity_smoother",
                name="velocity_smoother",
                output="screen",
                parameters=[params_file, profile_params],
                remappings=[
                    ("cmd_vel", "cmd_vel_nav"),
                    ("cmd_vel_smoothed", "cmd_vel_smoothed"),
                ],
            ),
            Node(
                package="nav2_collision_monitor",
                executable="collision_monitor",
                name="collision_monitor",
                output="screen",
                parameters=[params_file, profile_params],
            ),
            Node(
                package="ultraviolet_odin1_nav",
                executable="restamp_cloud.py",
                name="odin_cloud_restamper",
                output="screen",
            ),
            Node(
                package="nav2_lifecycle_manager",
                executable="lifecycle_manager",
                name="navigation_lifecycle_manager",
                output="screen",
                parameters=[
                    {
                        "autostart": False,
                        "node_names": lifecycle_nodes,
                        "use_sim_time": False,
                    }
                ],
            ),
            Node(
                package="ultraviolet_odin1_nav",
                executable="activate_navigation.py",
                name="navigation_activation_gate",
                output="screen",
            ),
        ]
    )
