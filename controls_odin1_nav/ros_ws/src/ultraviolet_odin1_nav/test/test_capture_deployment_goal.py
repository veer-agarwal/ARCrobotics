"""Tests for pure RViz goal conversion."""

from math import cos, radians, sin
from types import SimpleNamespace

import pytest

from capture_deployment_goal import planar_goal_from_pose
from capture_deployment_goal import yaw_degrees_from_quaternion
from deployment_profile import DeploymentProfileError


def pose_message(
    *,
    frame="map",
    x=1.25,
    y=-0.50,
    quaternion=(0.0, 0.0, 0.0, 1.0),
):
    """Make the minimum PoseStamped-like object needed by the converter."""
    qx, qy, qz, qw = quaternion
    return SimpleNamespace(
        header=SimpleNamespace(frame_id=frame),
        pose=SimpleNamespace(
            position=SimpleNamespace(x=x, y=y),
            orientation=SimpleNamespace(x=qx, y=qy, z=qz, w=qw),
        ),
    )


@pytest.mark.parametrize("yaw_deg", [-180.0, -90.0, 0.0, 45.0, 90.0, 180.0])
def test_yaw_conversion(yaw_deg):
    """Convert normalized planar quaternions to degrees."""
    half_angle = radians(yaw_deg) / 2.0
    result = yaw_degrees_from_quaternion(
        0.0,
        0.0,
        sin(half_angle),
        cos(half_angle),
    )
    assert result == pytest.approx(yaw_deg)


def test_yaw_conversion_normalizes_quaternion():
    """Treat equivalent non-unit quaternions as the same orientation."""
    assert yaw_degrees_from_quaternion(0.0, 0.0, 2.0, 2.0) == pytest.approx(90.0)


@pytest.mark.parametrize(
    "quaternion, message",
    [
        ((0.0, 0.0, 0.0, 0.0), "cannot be zero"),
        ((0.0, 0.0, float("nan"), 1.0), "must be finite"),
        ((0.0, 0.0, "invalid", 1.0), "must contain numbers"),
    ],
)
def test_rejects_invalid_quaternion(quaternion, message):
    """Reject quaternions that cannot identify a finite orientation."""
    with pytest.raises(DeploymentProfileError, match=message):
        yaw_degrees_from_quaternion(*quaternion)


def test_pose_conversion_returns_map_goal():
    """Keep position and convert orientation for a map-frame pose."""
    half_angle = radians(-30.0) / 2.0
    goal = planar_goal_from_pose(
        pose_message(quaternion=(0.0, 0.0, sin(half_angle), cos(half_angle)))
    )
    assert goal.x_m == pytest.approx(1.25)
    assert goal.y_m == pytest.approx(-0.50)
    assert goal.yaw_deg == pytest.approx(-30.0)


def test_pose_conversion_rejects_wrong_frame():
    """Do not silently store coordinates from another TF frame."""
    with pytest.raises(DeploymentProfileError, match="frame must be 'map'"):
        planar_goal_from_pose(pose_message(frame="odom"))


def test_pose_conversion_rejects_nonfinite_position():
    """Do not store invalid map coordinates."""
    with pytest.raises(DeploymentProfileError, match="position must be finite"):
        planar_goal_from_pose(pose_message(x=float("inf")))
