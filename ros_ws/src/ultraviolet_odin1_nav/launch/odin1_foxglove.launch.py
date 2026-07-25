"""Start Odin1 mapping and a read-only Foxglove WebSocket bridge."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import os


def generate_launch_description():
    package_share = get_package_share_directory("ultraviolet_odin1_nav")
    odin_launch = os.path.join(package_share, "launch", "odin1_bringup.launch.py")
    default_config = os.path.join(package_share, "config", "odin1_mapping.yaml")

    config_file = LaunchConfiguration("config_file")
    foxglove_address = LaunchConfiguration("foxglove_address")
    foxglove_port = LaunchConfiguration("foxglove_port")

    no_match = ["(?!)"]

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config_file",
                default_value=default_config,
                description="Absolute path to an Odin1 control configuration.",
            ),
            DeclareLaunchArgument(
                "foxglove_address",
                default_value="0.0.0.0",
                description="Address on which the Foxglove bridge listens.",
            ),
            DeclareLaunchArgument(
                "foxglove_port",
                default_value="8765",
                description="TCP port for the Foxglove WebSocket bridge.",
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(odin_launch),
                launch_arguments={"config_file": config_file}.items(),
            ),
            Node(
                package="foxglove_bridge",
                executable="foxglove_bridge",
                name="foxglove_bridge",
                output="screen",
                parameters=[
                    {
                        "address": foxglove_address,
                        "port": ParameterValue(foxglove_port, value_type=int),
                        "topic_whitelist": [
                            "^/odin1/.*$",
                            "^/tf$",
                            "^/tf_static$",
                        ],
                        "service_whitelist": no_match,
                        "param_whitelist": no_match,
                        "client_topic_whitelist": no_match,
                        "asset_uri_allowlist": no_match,
                        "capabilities": ["connectionGraph"],
                        "include_hidden": False,
                        "num_threads": 2,
                    }
                ],
            ),
        ]
    )
