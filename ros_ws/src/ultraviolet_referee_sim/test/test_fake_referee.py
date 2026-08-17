from pathlib import Path

import yaml
from rclpy.qos import DurabilityPolicy
from rclpy.qos import ReliabilityPolicy

from ultraviolet_referee_sim.fake_referee import PUBLISHED_TOPICS
from ultraviolet_referee_sim.fake_referee import SUBSCRIBED_TOPICS
from ultraviolet_referee_sim.fake_referee import _require_uint
from ultraviolet_referee_sim.fake_referee import copy_game_status
from ultraviolet_referee_sim.fake_referee import copy_robot_status
from ultraviolet_referee_sim.fake_referee import state_qos
from rm_decision_interfaces.msg import GameStatus
from rm_decision_interfaces.msg import RobotStatus


CONFIG_DIR = Path(__file__).parents[1] / "config"


def scenario(name):
    with (CONFIG_DIR / f"{name}.yaml").open(encoding="utf-8") as stream:
        return yaml.safe_load(stream)["fake_referee"]["ros__parameters"]


def test_idle_is_the_safe_default():
    values = scenario("idle")
    assert values["game_progress"] == 0
    assert values["robot_id"] == 0
    assert values["current_hp"] == 0
    assert values["is_attacked"] is False


def test_running_requires_an_explicit_scenario():
    values = scenario("running")
    assert values["game_progress"] == 4
    assert values["stage_remain_time"] == 220
    assert values["current_hp"] == 600


def test_only_referee_state_topics_are_exposed():
    assert PUBLISHED_TOPICS == (
        "/game_status",
        "/robot_status",
        "/all_robot_hp",
    )
    assert not any("cmd_vel" in topic or "robot_control" in topic for topic in PUBLISHED_TOPICS)


def test_only_simulator_state_commands_are_accepted():
    assert SUBSCRIBED_TOPICS == (
        "/referee_sim/set_game_status",
        "/referee_sim/set_robot_status",
    )
    assert not any(
        "cmd_vel" in topic or "robot_control" in topic
        for topic in SUBSCRIBED_TOPICS
    )


def test_game_status_command_is_copied():
    command = GameStatus(game_progress=4, stage_remain_time=180)
    copied = copy_game_status(command)

    assert copied is not command
    assert copied.game_progress == 4
    assert copied.stage_remain_time == 180


def test_robot_status_command_is_copied_with_alliance():
    command = RobotStatus(
        robot_id=107,
        current_hp=249,
        shooter_heat=12,
        team_color=True,
        is_attacked=False,
    )
    copied = copy_robot_status(command)

    assert copied is not command
    assert copied.robot_id == 107
    assert copied.current_hp == 249
    assert copied.shooter_heat == 12
    assert copied.team_color is True
    assert copied.is_attacked is False


def test_qos_is_compatible_with_reference_hardware_publishers():
    qos = state_qos()
    assert qos.reliability == ReliabilityPolicy.RELIABLE
    assert qos.durability == DurabilityPolicy.VOLATILE
    assert qos.depth == 1


def test_unsigned_values_are_validated():
    assert _require_uint("value", 255, 8) == 255
    for value in (-1, 256):
        try:
            _require_uint("value", value, 8)
        except ValueError:
            pass
        else:
            raise AssertionError(f"invalid uint8 value accepted: {value}")
