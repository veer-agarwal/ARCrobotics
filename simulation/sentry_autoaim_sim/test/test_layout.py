"""Where the Sentry, its camera and the target are in an auto-aim run (sentry_autoaim_sim/layout.py).

    python3 -m pytest test/test_layout.py
"""
import math
import os
import sys

import pytest

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, PKG)
from sentry_autoaim_sim.layout import bearing_deg, camera_xy, sentry_pose, start_poses  # noqa: E402

SIM_LAUNCH = os.path.join(os.path.dirname(PKG), 'sentry_sim', 'launch', 'sim.launch.py')
MOUNT_X = 0.05          # autoaim_sim.launch.py CAMERA_MOUNT[0]
CAPTURE_POINT = (0.0, 0.0)


@pytest.fixture(scope='module')
def poses():
    return start_poses(SIM_LAUNCH)


def test_start_poses_come_from_sim_launch(poses):
    assert poses['red'] == (-5.25, 0.0, 0.0)
    assert poses['blue'] == (5.25, 0.0, math.pi)


def test_a_world_with_its_own_starting_zones_uses_them():
    poses = start_poses(SIM_LAUNCH, 'arc_sentry_tournament')
    assert poses['red'] == pytest.approx((-2.0, 2.0, -math.pi / 4))
    assert poses['blue'] == pytest.approx((2.0, -2.0, 3 * math.pi / 4))
    assert start_poses(SIM_LAUNCH, 'test_arena')['red'] == (-5.25, 0.0, 0.0)


@pytest.mark.parametrize('team', ['red', 'blue'])
def test_auto_is_the_auto_aim_layout_of_before(team, poses):
    """start:=auto must reproduce the old launch arithmetic exactly, so run-autoaim.sh is unchanged."""
    standoff = -2.0
    old_yaw = 0.0 if team == 'red' else math.pi
    old_camera_x = standoff * (1.0 if team == 'red' else -1.0)
    old_x = old_camera_x - MOUNT_X * math.cos(old_yaw)
    x, y, yaw = sentry_pose('auto', '', '', '', team, standoff, MOUNT_X, poses)
    assert (x, y, yaw) == (old_x, 0.0, old_yaw)
    cam_x, cam_y = camera_xy(x, y, yaw, MOUNT_X)
    assert cam_x == pytest.approx(old_camera_x)
    assert f'{cam_y:.4f}' == f'{0.0:.4f}'      # the camera_pose string is unchanged
    assert bearing_deg(x, y, yaw, CAPTURE_POINT) == 0.0


def test_red_and_blue_starts_are_the_nav_spawns(poses):
    assert sentry_pose('red', '', '', '', 'red', -2.0, MOUNT_X, poses) == poses['red']
    assert sentry_pose('BLUE', '', '', '', 'red', -2.0, MOUNT_X, poses) == poses['blue']


def test_custom_start_and_its_errors(poses):
    assert sentry_pose('custom', '1', '-2.5', '0.3', 'red', -2.0, MOUNT_X, poses) == (1.0, -2.5, 0.3)
    with pytest.raises(ValueError):
        sentry_pose('custom', '', '', '', 'red', -2.0, MOUNT_X, poses)
    with pytest.raises(ValueError):
        sentry_pose('middle', '', '', '', 'red', -2.0, MOUNT_X, poses)


def test_bearing_points_the_trajectory_at_the_capture_point():
    """The trajectory heading is sentry_yaw - bearing (params.py); it must point at the capture point."""
    for x, y, yaw in [(-5.25, 0.0, 0.0), (5.25, 0.0, math.pi), (-3.0, 2.0, 0.0), (1.0, -2.0, 1.2)]:
        heading = yaw - math.radians(bearing_deg(x, y, yaw, CAPTURE_POINT))
        expected = math.atan2(-y, -x)
        assert math.cos(heading - expected) == pytest.approx(1.0)
    # The capture point to the Sentry's left gives a negative (leftward) bearing.
    assert bearing_deg(-3.0, -2.0, 0.0, CAPTURE_POINT) < 0.0
