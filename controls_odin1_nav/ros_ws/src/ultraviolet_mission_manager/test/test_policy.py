from dataclasses import replace

import pytest

from ultraviolet_mission_manager.policy import evaluate_mission
from ultraviolet_mission_manager.policy import GameSnapshot
from ultraviolet_mission_manager.policy import MissionConfig
from ultraviolet_mission_manager.policy import MissionState
from ultraviolet_mission_manager.policy import ReceivedState
from ultraviolet_mission_manager.policy import RobotSnapshot


NOW = 20.0


def received(value, age=0.0):
    return ReceivedState(value=value, received_at_sec=NOW - age)


def game(progress=4, remaining=120, age=0.0):
    return received(GameSnapshot(progress, remaining), age)


def robot(hp=600, heat=0, team_color=False, age=0.0):
    return received(RobotSnapshot(hp, heat, team_color), age)


def decide(config=None, **overrides):
    arguments = {
        "now_sec": NOW,
        "game": game(),
        "robot": robot(),
        "game_source_count": 1,
        "robot_source_count": 1,
    }
    arguments.update(overrides)
    return evaluate_mission(
        config or MissionConfig(enabled=True),
        **arguments,
    )


def test_defaults_preserve_reference_policy_values():
    config = MissionConfig()
    assert config.enabled is False
    assert config.game_progress_running == 4
    assert config.minimum_stage_remain_time == 0
    assert config.maximum_stage_remain_time == 300
    assert config.minimum_hp == 250
    assert config.maximum_shooter_heat == 350


def test_disabled_manager_stays_disabled_even_with_duplicate_sources():
    result = decide(
        MissionConfig(), game_source_count=2, robot_source_count=2
    )
    assert result.state is MissionState.DISABLED
    assert result.target_name is None


@pytest.mark.parametrize(
    "game_sources,robot_sources",
    [(2, 1), (1, 2), (3, 4)],
)
def test_duplicate_source_fails_closed(game_sources, robot_sources):
    result = decide(
        game_source_count=game_sources,
        robot_source_count=robot_sources,
    )
    assert result.state is MissionState.FAULT_DUPLICATE_SOURCE
    assert result.target_name is None


@pytest.mark.parametrize(
    "missing",
    [
        {"game": None},
        {"robot": None},
        {"game": None, "robot": None},
    ],
)
def test_missing_input_waits_without_target(missing):
    result = decide(**missing)
    assert result.state is MissionState.WAITING_FOR_STATE
    assert result.target_name is None


@pytest.mark.parametrize(
    "source_counts",
    [
        {"game_source_count": 0},
        {"robot_source_count": 0},
    ],
)
def test_disappeared_source_fails_closed(source_counts):
    result = decide(**source_counts)
    assert result.state is MissionState.FAULT_STALE_STATE
    assert result.target_name is None


def test_state_at_timeout_boundary_is_fresh():
    result = decide(game=game(age=1.5), robot=robot(age=1.5))
    assert result.state is MissionState.APPROACH_OBJECTIVE


@pytest.mark.parametrize(
    "stale",
    [{"game": game(age=1.501)}, {"robot": robot(age=1.501)}],
)
def test_stale_input_fails_closed(stale):
    result = decide(**stale)
    assert result.state is MissionState.FAULT_STALE_STATE
    assert result.target_name is None


@pytest.mark.parametrize(
    "snapshot",
    [game(progress=0), game(progress=4, remaining=301)],
)
def test_non_running_match_selects_standby(snapshot):
    result = decide(MissionConfig(enabled=True), game=snapshot)
    assert result.state is MissionState.STANDBY
    assert result.target_name is None


@pytest.mark.parametrize(
    "snapshot",
    [robot(hp=249, heat=0), robot(hp=600, heat=351)],
)
def test_unhealthy_red_robot_selects_red_home(snapshot):
    result = decide(MissionConfig(enabled=True), robot=snapshot)
    assert result.state is MissionState.RECOVER_HOME
    assert result.target_name == "red_home"


def test_unhealthy_blue_robot_selects_blue_home():
    result = decide(
        MissionConfig(enabled=True),
        robot=robot(hp=249, team_color=True),
    )
    assert result.state is MissionState.RECOVER_HOME
    assert result.target_name == "blue_home"


def test_reference_health_boundaries_select_objective():
    config = MissionConfig(enabled=True)
    result = decide(config, robot=robot(hp=250, heat=350))
    assert result.state is MissionState.APPROACH_OBJECTIVE
    assert result.target_name == "objective"


def test_invalid_configuration_is_rejected():
    with pytest.raises(ValueError, match="greater than zero"):
        MissionConfig(state_timeout_sec=0.0)
    with pytest.raises(ValueError, match="reversed"):
        MissionConfig(
            minimum_stage_remain_time=301,
            maximum_stage_remain_time=300,
        )
    with pytest.raises(ValueError, match="cannot be negative"):
        MissionConfig(minimum_hp=-1)


def test_configuration_can_be_replaced_for_tests():
    config = replace(MissionConfig(), enabled=True)
    assert decide(config).state is MissionState.APPROACH_OBJECTIVE
