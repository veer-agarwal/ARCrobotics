#!/usr/bin/env python3
"""Save one RViz pose as a checked goal in a sealed deployment profile."""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import math
import sys
from typing import Any, Sequence

from deployment_profile import DeploymentProfileError
from deployment_profile import load_deployment_profile
from deployment_profile import set_goal


DEFAULT_TOPIC = "/goal_pose"


@dataclass(frozen=True)
class PlanarGoal:
    """Store one finite map-frame goal in human-facing units."""

    x_m: float
    y_m: float
    yaw_deg: float


class OneShotCapture:
    """Keep only the first pose received by the subscription."""

    def __init__(self) -> None:
        self.message: Any | None = None

    def __call__(self, message: Any) -> None:
        """Store the first message and ignore all later messages."""
        if self.message is None:
            self.message = message


def yaw_degrees_from_quaternion(
    x: float, y: float, z: float, w: float
) -> float:
    """Return normalized quaternion yaw in the range [-180, 180]."""
    try:
        quaternion = tuple(float(value) for value in (x, y, z, w))
    except (TypeError, ValueError) as error:
        raise DeploymentProfileError(
            "goal pose quaternion must contain numbers"
        ) from error
    if not all(math.isfinite(value) for value in quaternion):
        raise DeploymentProfileError("goal pose quaternion must be finite")
    norm = math.sqrt(sum(value * value for value in quaternion))
    if norm <= 1.0e-12:
        raise DeploymentProfileError("goal pose quaternion cannot be zero")
    qx, qy, qz, qw = (value / norm for value in quaternion)
    yaw_radians = math.atan2(
        2.0 * (qw * qz + qx * qy),
        1.0 - 2.0 * (qy * qy + qz * qz),
    )
    return math.degrees(yaw_radians)


def planar_goal_from_pose(message: Any, expected_frame: str = "map") -> PlanarGoal:
    """Convert one PoseStamped-like message into a finite planar goal."""
    try:
        frame_id = message.header.frame_id
        position = message.pose.position
        orientation = message.pose.orientation
        x_m = float(position.x)
        y_m = float(position.y)
    except (AttributeError, TypeError, ValueError) as error:
        raise DeploymentProfileError(
            "goal pose is not a valid PoseStamped"
        ) from error
    if frame_id != expected_frame:
        raise DeploymentProfileError(
            f"goal pose frame must be '{expected_frame}', not '{frame_id}'"
        )
    if not math.isfinite(x_m) or not math.isfinite(y_m):
        raise DeploymentProfileError("goal pose position must be finite")
    yaw_deg = yaw_degrees_from_quaternion(
        orientation.x,
        orientation.y,
        orientation.z,
        orientation.w,
    )
    return PlanarGoal(x_m=x_m, y_m=y_m, yaw_deg=yaw_deg)


def goal_pose_qos():
    """Use reliable, volatile delivery compatible with the RViz tool."""
    from rclpy.qos import DurabilityPolicy
    from rclpy.qos import HistoryPolicy
    from rclpy.qos import QoSProfile
    from rclpy.qos import ReliabilityPolicy

    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
    )


def wait_for_goal_pose(topic: str, expected_frame: str) -> PlanarGoal:
    """Wait for one pose without publishing any robot command."""
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from rclpy.node import Node

    rclpy.init(args=[])
    node = Node("capture_deployment_goal")
    capture = OneShotCapture()
    subscription = node.create_subscription(
        PoseStamped,
        topic,
        capture,
        goal_pose_qos(),
    )
    try:
        node.get_logger().info(
            f"Waiting for one {expected_frame}-frame pose on {topic}"
        )
        while rclpy.ok() and capture.message is None:
            rclpy.spin_once(node, timeout_sec=0.1)
        if capture.message is None:
            raise DeploymentProfileError("ROS stopped before a goal pose arrived")
        return planar_goal_from_pose(capture.message, expected_frame)
    finally:
        node.destroy_subscription(subscription)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def make_parser() -> argparse.ArgumentParser:
    """Create the one-shot goal-capture command parser."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("profile", help="Path to a sealed deployment profile")
    parser.add_argument("name", help="Declared mission goal name")
    parser.add_argument("--topic", default=DEFAULT_TOPIC)
    return parser


def main(args: Sequence[str] | None = None) -> int:
    """Validate the target, capture one pose, and update the same profile."""
    options = make_parser().parse_args(args)
    try:
        profile = load_deployment_profile(options.profile)
        if not profile.bound:
            raise DeploymentProfileError(
                "mission goals can be added only to a sealed profile"
            )
        if options.name not in profile.data["mission"]["required_goal_names"]:
            raise DeploymentProfileError(
                f"mission goal '{options.name}' is not declared in "
                "required_goal_names"
            )
        goal = wait_for_goal_pose(options.topic, profile.data["frames"]["map"])
        path = set_goal(
            options.profile,
            options.name,
            goal.x_m,
            goal.y_m,
            goal.yaw_deg,
        )
    except DeploymentProfileError as error:
        print(f"deployment profile error: {error}", file=sys.stderr)
        return 2
    except KeyboardInterrupt:
        print("Goal capture cancelled.", file=sys.stderr)
        return 130
    print(
        f"Saved mission goal '{options.name}' in {path}: "
        f"x={goal.x_m:.3f} m, y={goal.y_m:.3f} m, "
        f"yaw={goal.yaw_deg:.3f} deg"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
