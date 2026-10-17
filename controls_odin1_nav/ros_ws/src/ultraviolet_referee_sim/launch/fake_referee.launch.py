from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import OpaqueFunction
from launch.actions import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


SCENARIOS = {"idle", "running", "low_hp"}


def launch_setup(context):
    scenario = LaunchConfiguration("scenario").perform(context)
    if scenario not in SCENARIOS:
        choices = ", ".join(sorted(SCENARIOS))
        raise RuntimeError(f"Unknown referee scenario '{scenario}'. Use: {choices}")

    config = (
        Path(get_package_share_directory("ultraviolet_referee_sim"))
        / "config"
        / f"{scenario}.yaml"
    )
    return [
        Node(
            package="ultraviolet_referee_sim",
            executable="fake_referee",
            name="fake_referee",
            output="screen",
            parameters=[str(config)],
            on_exit=Shutdown(reason="Fake referee process stopped"),
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "scenario",
                default_value="idle",
                description="Explicit fake referee scenario",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
