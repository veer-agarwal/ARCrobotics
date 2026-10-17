"""Launch fake referee state with the decision-only mission manager."""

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
    """Resolve the explicit simulator scenario and construct both nodes."""
    scenario = LaunchConfiguration("scenario").perform(context)
    if scenario not in SCENARIOS:
        choices = ", ".join(sorted(SCENARIOS))
        raise RuntimeError(f"Unknown referee scenario '{scenario}'. Use: {choices}")

    simulator_config = (
        Path(get_package_share_directory("ultraviolet_referee_sim"))
        / "config"
        / f"{scenario}.yaml"
    )
    manager_config = (
        Path(get_package_share_directory("ultraviolet_mission_manager"))
        / "config"
        / "mission_manager.yaml"
    )
    return [
        Node(
            package="ultraviolet_referee_sim",
            executable="fake_referee",
            name="fake_referee",
            output="screen",
            parameters=[str(simulator_config)],
            on_exit=Shutdown(reason="Fake referee process stopped"),
        ),
        Node(
            package="ultraviolet_mission_manager",
            executable="mission_manager",
            name="mission_manager",
            output="screen",
            parameters=[str(manager_config), {"enabled": True}],
            on_exit=Shutdown(reason="Mission manager process stopped"),
        ),
    ]


def generate_launch_description():
    """Create the explicit robotless integration launch description."""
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
