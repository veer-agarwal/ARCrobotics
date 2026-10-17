#!/usr/bin/env python3
"""Publish fail-closed mission decisions from referee state."""

from __future__ import annotations

import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy
from rclpy.qos import HistoryPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from rm_decision_interfaces.msg import GameStatus
from rm_decision_interfaces.msg import RobotStatus
from std_msgs.msg import String

from ultraviolet_mission_manager.policy import evaluate_mission
from ultraviolet_mission_manager.policy import GameSnapshot
from ultraviolet_mission_manager.policy import MissionConfig
from ultraviolet_mission_manager.policy import MissionDecision
from ultraviolet_mission_manager.policy import MissionState
from ultraviolet_mission_manager.policy import ReceivedState
from ultraviolet_mission_manager.policy import RobotSnapshot


GAME_STATUS_TOPIC = "/game_status"
ROBOT_STATUS_TOPIC = "/robot_status"
MISSION_STATE_TOPIC = "/mission/state"


def input_qos() -> QoSProfile:
    """Match the reliable, volatile referee-source profile."""
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
    )


def output_qos() -> QoSProfile:
    """Retain the latest mission state for late subscribers."""
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )


class MissionManager(Node):
    """Evaluate referee state without exposing a motion interface."""

    def __init__(self) -> None:
        super().__init__("mission_manager")

        self.declare_parameter("enabled", False)
        self.declare_parameter("evaluation_rate_hz", 10.0)
        self.declare_parameter("state_timeout_sec", 1.5)
        self.declare_parameter("game_progress_running", 4)
        self.declare_parameter("minimum_stage_remain_time", 0)
        self.declare_parameter("maximum_stage_remain_time", 300)
        self.declare_parameter("minimum_hp", 250)
        self.declare_parameter("maximum_shooter_heat", 350)
        self._config = self._read_config()
        evaluation_rate_hz = float(
            self.get_parameter("evaluation_rate_hz").value
        )
        if evaluation_rate_hz <= 0.0:
            raise ValueError("evaluation_rate_hz must be greater than zero")

        self._game: ReceivedState | None = None
        self._robot: ReceivedState | None = None
        self._last_decision: MissionDecision | None = None

        self._state_pub = self.create_publisher(
            String, MISSION_STATE_TOPIC, output_qos()
        )
        qos = input_qos()
        self._game_sub = self.create_subscription(
            GameStatus, GAME_STATUS_TOPIC, self._receive_game, qos
        )
        self._robot_sub = self.create_subscription(
            RobotStatus, ROBOT_STATUS_TOPIC, self._receive_robot, qos
        )
        self._timer = self.create_timer(
            1.0 / evaluation_rate_hz, self._evaluate
        )

    def _read_config(self) -> MissionConfig:
        return MissionConfig(
            enabled=bool(self.get_parameter("enabled").value),
            state_timeout_sec=float(
                self.get_parameter("state_timeout_sec").value
            ),
            game_progress_running=int(
                self.get_parameter("game_progress_running").value
            ),
            minimum_stage_remain_time=int(
                self.get_parameter("minimum_stage_remain_time").value
            ),
            maximum_stage_remain_time=int(
                self.get_parameter("maximum_stage_remain_time").value
            ),
            minimum_hp=int(self.get_parameter("minimum_hp").value),
            maximum_shooter_heat=int(
                self.get_parameter("maximum_shooter_heat").value
            ),
        )

    def _receive_game(self, message: GameStatus) -> None:
        self._game = ReceivedState(
            GameSnapshot(
                game_progress=int(message.game_progress),
                stage_remain_time=int(message.stage_remain_time),
            ),
            time.monotonic(),
        )

    def _receive_robot(self, message: RobotStatus) -> None:
        self._robot = ReceivedState(
            RobotSnapshot(
                current_hp=int(message.current_hp),
                shooter_heat=int(message.shooter_heat),
                team_color=bool(message.team_color),
            ),
            time.monotonic(),
        )

    def _publisher_count(self, topic: str) -> int:
        return len(self.get_publishers_info_by_topic(topic))

    def _evaluate(self) -> None:
        decision = evaluate_mission(
            self._config,
            now_sec=time.monotonic(),
            game=self._game,
            robot=self._robot,
            game_source_count=self._publisher_count(GAME_STATUS_TOPIC),
            robot_source_count=self._publisher_count(ROBOT_STATUS_TOPIC),
        )

        if decision != self._last_decision:
            message = String()
            message.data = decision.state.value
            self._state_pub.publish(message)
            self._log_transition(decision)
            self._last_decision = decision

    def _log_transition(self, decision: MissionDecision) -> None:
        text = f"Mission state: {decision.state.value}"
        if decision.target_name is not None:
            text += f"; inactive map-goal role={decision.target_name}"

        if decision.state in {
            MissionState.FAULT_DUPLICATE_SOURCE,
            MissionState.FAULT_STALE_STATE,
        }:
            self.get_logger().error(text)
        elif decision.state is MissionState.WAITING_FOR_STATE:
            self.get_logger().warning(text)
        else:
            self.get_logger().info(text)


def main(args=None) -> None:
    """Run the decision-only mission manager."""
    rclpy.init(args=args)
    node = None
    try:
        node = MissionManager()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
