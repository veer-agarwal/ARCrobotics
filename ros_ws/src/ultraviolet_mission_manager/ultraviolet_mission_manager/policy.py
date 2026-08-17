"""Pure sentry mission policy with no ROS or motion dependencies."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from typing import Optional


class MissionState(str, Enum):
    """Decision states published by the mission manager."""

    DISABLED = "DISABLED"
    FAULT_DUPLICATE_SOURCE = "FAULT_DUPLICATE_SOURCE"
    WAITING_FOR_STATE = "WAITING_FOR_STATE"
    FAULT_STALE_STATE = "FAULT_STALE_STATE"
    STANDBY = "STANDBY"
    RECOVER_HOME = "RECOVER_HOME"
    APPROACH_OBJECTIVE = "APPROACH_OBJECTIVE"


@dataclass(frozen=True)
class MissionConfig:
    """Configure match gates for the decision-only policy."""

    enabled: bool = False
    state_timeout_sec: float = 1.5
    game_progress_running: int = 4
    minimum_stage_remain_time: int = 0
    maximum_stage_remain_time: int = 300
    minimum_hp: int = 250
    maximum_shooter_heat: int = 350

    def __post_init__(self) -> None:
        if self.state_timeout_sec <= 0.0:
            raise ValueError("state_timeout_sec must be greater than zero")
        if self.minimum_stage_remain_time > self.maximum_stage_remain_time:
            raise ValueError("stage remaining-time limits are reversed")
        if self.minimum_hp < 0 or self.maximum_shooter_heat < 0:
            raise ValueError("health thresholds cannot be negative")


@dataclass(frozen=True)
class GameSnapshot:
    """Store the referee fields used by the policy."""

    game_progress: int
    stage_remain_time: int


@dataclass(frozen=True)
class RobotSnapshot:
    """Store the robot fields used by the policy."""

    current_hp: int
    shooter_heat: int
    team_color: bool


@dataclass(frozen=True)
class ReceivedState:
    """Pair one immutable state snapshot with local monotonic receipt time."""

    value: object
    received_at_sec: float


@dataclass(frozen=True)
class MissionDecision:
    """Store one decision and its symbolic map-goal role."""

    state: MissionState
    target_name: Optional[str] = None


def _is_stale(received: ReceivedState, now_sec: float, timeout_sec: float) -> bool:
    return now_sec - received.received_at_sec > timeout_sec


def evaluate_mission(
    config: MissionConfig,
    *,
    now_sec: float,
    game: Optional[ReceivedState],
    robot: Optional[ReceivedState],
    game_source_count: int,
    robot_source_count: int,
) -> MissionDecision:
    """Evaluate one fail-closed mission state."""
    if not config.enabled:
        return MissionDecision(MissionState.DISABLED)

    if game_source_count > 1 or robot_source_count > 1:
        return MissionDecision(MissionState.FAULT_DUPLICATE_SOURCE)

    if game is None or robot is None:
        return MissionDecision(MissionState.WAITING_FOR_STATE)

    if game_source_count == 0 or robot_source_count == 0:
        return MissionDecision(MissionState.FAULT_STALE_STATE)

    if _is_stale(game, now_sec, config.state_timeout_sec) or _is_stale(
        robot, now_sec, config.state_timeout_sec
    ):
        return MissionDecision(MissionState.FAULT_STALE_STATE)

    game_value = game.value
    robot_value = robot.value
    if not isinstance(game_value, GameSnapshot):
        raise TypeError("game state must contain GameSnapshot")
    if not isinstance(robot_value, RobotSnapshot):
        raise TypeError("robot state must contain RobotSnapshot")

    game_is_running = (
        game_value.game_progress == config.game_progress_running
        and game_value.stage_remain_time >= config.minimum_stage_remain_time
        and game_value.stage_remain_time <= config.maximum_stage_remain_time
    )
    if not game_is_running:
        return MissionDecision(MissionState.STANDBY)

    robot_is_healthy = (
        robot_value.current_hp >= config.minimum_hp
        and robot_value.shooter_heat <= config.maximum_shooter_heat
    )
    if not robot_is_healthy:
        return MissionDecision(
            MissionState.RECOVER_HOME,
            target_name=(
                "blue_home" if robot_value.team_color else "red_home"
            ),
        )

    return MissionDecision(
        MissionState.APPROACH_OBJECTIVE,
        target_name="objective",
    )
