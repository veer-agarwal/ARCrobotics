#!/usr/bin/env python3
"""Publish explicit referee scenarios without serial or motion interfaces."""

from __future__ import annotations

from typing import Iterable

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from rm_decision_interfaces.msg import AllRobotHP
from rm_decision_interfaces.msg import GameStatus
from rm_decision_interfaces.msg import RobotStatus


GAME_STATUS_TOPIC = "/game_status"
ROBOT_STATUS_TOPIC = "/robot_status"
ALL_ROBOT_HP_TOPIC = "/all_robot_hp"
GAME_STATUS_COMMAND_TOPIC = "/referee_sim/set_game_status"
ROBOT_STATUS_COMMAND_TOPIC = "/referee_sim/set_robot_status"
PUBLISHED_TOPICS = (GAME_STATUS_TOPIC, ROBOT_STATUS_TOPIC, ALL_ROBOT_HP_TOPIC)
SUBSCRIBED_TOPICS = (GAME_STATUS_COMMAND_TOPIC, ROBOT_STATUS_COMMAND_TOPIC)

ALL_ROBOT_HP_FIELDS = tuple(AllRobotHP.get_fields_and_field_types())


def state_qos() -> QoSProfile:
    """Match the reliable, volatile profile of the reference hardware source."""
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
    )


def _require_uint(name: str, value: int, bits: int) -> int:
    maximum = (1 << bits) - 1
    if not 0 <= value <= maximum:
        raise ValueError(f"{name} must be between 0 and {maximum}")
    return value


def copy_game_status(message: GameStatus) -> GameStatus:
    """Copy and validate one simulator game-status command."""
    result = GameStatus()
    result.game_progress = _require_uint(
        "game_progress", int(message.game_progress), 8
    )
    result.stage_remain_time = _require_uint(
        "stage_remain_time", int(message.stage_remain_time), 16
    )
    return result


def copy_robot_status(message: RobotStatus) -> RobotStatus:
    """Copy and validate one simulator robot-status command."""
    result = RobotStatus()
    result.robot_id = _require_uint("robot_id", int(message.robot_id), 8)
    result.current_hp = _require_uint(
        "current_hp", int(message.current_hp), 16
    )
    result.shooter_heat = _require_uint(
        "shooter_heat", int(message.shooter_heat), 16
    )
    result.team_color = bool(message.team_color)
    result.is_attacked = bool(message.is_attacked)
    return result


class FakeReferee(Node):
    """Publish one deliberate, parameterized referee-state scenario."""

    def __init__(self) -> None:
        super().__init__("fake_referee")

        self.declare_parameter("publish_rate_hz", 2.0)
        self.declare_parameter("startup_delay_sec", 1.0)
        self.declare_parameter("game_progress", 0)
        self.declare_parameter("stage_remain_time", 0)
        self.declare_parameter("robot_id", 0)
        self.declare_parameter("current_hp", 0)
        self.declare_parameter("shooter_heat", 0)
        self.declare_parameter("team_color", False)
        self.declare_parameter("is_attacked", False)
        for name in ALL_ROBOT_HP_FIELDS:
            self.declare_parameter(name, 0)

        self._game_status = self._make_game_status()
        self._robot_status = self._make_robot_status()
        self._all_robot_hp = self._make_all_robot_hp()

        qos = state_qos()
        self._game_status_pub = self.create_publisher(
            GameStatus, GAME_STATUS_TOPIC, qos
        )
        self._robot_status_pub = self.create_publisher(
            RobotStatus, ROBOT_STATUS_TOPIC, qos
        )
        self._all_robot_hp_pub = self.create_publisher(
            AllRobotHP, ALL_ROBOT_HP_TOPIC, qos
        )
        self._game_status_command_sub = self.create_subscription(
            GameStatus,
            GAME_STATUS_COMMAND_TOPIC,
            self._set_game_status,
            qos,
        )
        self._robot_status_command_sub = self.create_subscription(
            RobotStatus,
            ROBOT_STATUS_COMMAND_TOPIC,
            self._set_robot_status,
            qos,
        )

        self._conflict = False
        self._started_at_ns = self.get_clock().now().nanoseconds
        rate_hz = float(self.get_parameter("publish_rate_hz").value)
        if rate_hz <= 0.0:
            raise ValueError("publish_rate_hz must be greater than zero")
        self._timer = self.create_timer(1.0 / rate_hz, self._publish_state)
        self.get_logger().warning(
            "Fake referee is active. These messages are test data, not field data."
        )

    def _make_game_status(self) -> GameStatus:
        msg = GameStatus()
        msg.game_progress = _require_uint(
            "game_progress", int(self.get_parameter("game_progress").value), 8
        )
        msg.stage_remain_time = _require_uint(
            "stage_remain_time",
            int(self.get_parameter("stage_remain_time").value),
            16,
        )
        return msg

    def _make_robot_status(self) -> RobotStatus:
        msg = RobotStatus()
        msg.robot_id = _require_uint(
            "robot_id", int(self.get_parameter("robot_id").value), 8
        )
        msg.current_hp = _require_uint(
            "current_hp", int(self.get_parameter("current_hp").value), 16
        )
        msg.shooter_heat = _require_uint(
            "shooter_heat", int(self.get_parameter("shooter_heat").value), 16
        )
        msg.team_color = bool(self.get_parameter("team_color").value)
        msg.is_attacked = bool(self.get_parameter("is_attacked").value)
        return msg

    def _make_all_robot_hp(self) -> AllRobotHP:
        msg = AllRobotHP()
        for name in ALL_ROBOT_HP_FIELDS:
            value = _require_uint(name, int(self.get_parameter(name).value), 16)
            setattr(msg, name, value)
        return msg

    def _startup_delay_has_elapsed(self) -> bool:
        delay_sec = float(self.get_parameter("startup_delay_sec").value)
        elapsed_ns = self.get_clock().now().nanoseconds - self._started_at_ns
        return elapsed_ns >= max(0.0, delay_sec) * 1_000_000_000

    def _set_game_status(self, message: GameStatus) -> None:
        """Replace the simulated game state from an explicit test command."""
        self._game_status = copy_game_status(message)
        self.get_logger().info(
            "Fake game status changed: "
            f"progress={self._game_status.game_progress}, "
            f"remaining={self._game_status.stage_remain_time} s"
        )

    def _set_robot_status(self, message: RobotStatus) -> None:
        """Replace the simulated robot state from an explicit test command."""
        self._robot_status = copy_robot_status(message)
        alliance = "blue" if self._robot_status.team_color else "red"
        self.get_logger().info(
            "Fake robot status changed: "
            f"id={self._robot_status.robot_id}, "
            f"hp={self._robot_status.current_hp}, "
            f"heat={self._robot_status.shooter_heat}, "
            f"alliance={alliance}"
        )

    def _has_another_publisher(self, topics: Iterable[str]) -> bool:
        # Each topic has exactly one publisher owned by this node. A count above
        # one means that fake and real referee data would be ambiguous.
        return any(len(self.get_publishers_info_by_topic(topic)) > 1 for topic in topics)

    def _publish_state(self) -> None:
        if self._conflict or not self._startup_delay_has_elapsed():
            return
        if self._has_another_publisher(PUBLISHED_TOPICS):
            self._conflict = True
            self._timer.cancel()
            self.get_logger().fatal(
                "Another referee publisher is active. Fake referee stopped. "
                "A brief overlap is possible because ROS graph discovery is asynchronous."
            )
            self.create_timer(0.01, self._shutdown_after_conflict)
            return

        self._game_status_pub.publish(self._game_status)
        self._robot_status_pub.publish(self._robot_status)
        self._all_robot_hp_pub.publish(self._all_robot_hp)

    def _shutdown_after_conflict(self) -> None:
        """Exit nonzero after logging the unsafe duplicate-source condition."""
        raise RuntimeError("duplicate referee publisher")


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = FakeReferee()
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
