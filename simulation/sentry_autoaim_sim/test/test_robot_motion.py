"""Robot 2's motion logic: world-frame keyboard driving, the anti-windup lead limit, take-over, and the
velocity tracker that follows a commanded pose with blockable joints. No ROS, no Gazebo.

    python3 -m pytest test/test_robot_motion.py
"""
import math
import os
import sys

import pytest

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, PKG)
from sentry_autoaim_sim.geometry import KeyboardTarget, Trajectory          # noqa: E402
from sentry_autoaim_sim.params import scaled_params_for                     # noqa: E402
from sentry_autoaim_sim.target_motion import (MANUAL_KIND, TargetMotion,    # noqa: E402
                                              VelocityTracker)

DT = 0.01
SENTRY = (-2.05, 0.0)


def make(kind='strafe', now=0.0, speed_limits=None):
    state = dict(distance=2.05, z=0.192, speed=1.0, amplitude=1.3, frequency=0.5, spin_rate=6.0)

    def rebuild(new_kind):
        state.update(scaled_params_for(new_kind, state))
        return Trajectory(new_kind, SENTRY[0], SENTRY[1], 0.0, **state)

    trajectory = rebuild(kind)
    x, y, _, yaw = trajectory.state(0.0)
    motion = TargetMotion(trajectory, KeyboardTarget(x, y, yaw, None, 0.5), rebuild=rebuild,
                          speed_limits=speed_limits)
    motion.start(now)
    motion.step(now)
    return motion


# ---- KeyboardTarget ---------------------------------------------------------------------------------
def test_world_frame_drives_straight_while_spinning():
    """I + Left: +X in the world while the body spins; the body frame would draw a circle instead."""
    keyboard = KeyboardTarget(0.0, 0.0, 0.0)
    t = 0.0
    keyboard.step(t)
    for _ in range(100):                 # 1 s at 1 m/s, spinning at 6 rad/s
        t += DT
        keyboard.command(t, 1.0, 0.0, 6.0, frame='world')
        x, y, yaw = keyboard.step(t)
    assert x == pytest.approx(1.0, abs=0.02)
    assert y == pytest.approx(0.0, abs=1e-9)
    assert yaw == pytest.approx(6.0, abs=0.07)


def test_body_frame_is_still_the_default():
    keyboard = KeyboardTarget(0.0, 0.0, math.pi / 2)    # facing +Y
    keyboard.step(0.0)
    keyboard.command(0.0, 1.0, 0.0, 0.0)
    x, y, _ = keyboard.step(0.5)
    assert (x, y) == pytest.approx((0.0, 0.5), abs=1e-9)


def test_unknown_frame_is_refused():
    with pytest.raises(ValueError):
        KeyboardTarget(0.0, 0.0, 0.0).command(0.0, 1.0, 0.0, 0.0, frame='turret')


def test_lead_limit_keeps_the_reference_near_a_blocked_robot():
    keyboard = KeyboardTarget(0.0, 0.0, 0.0)
    keyboard.step(0.0)
    for i in range(300):                 # drive into a wall at x = 0.2 for 3 s
        t = (i + 1) * DT
        keyboard.command(t, 1.0, 0.0, 0.0, frame='world')
        keyboard.step(t)
        keyboard.limit_to(min(keyboard.x, 0.2), 0.0, keyboard.yaw, 0.15, 0.5)
    assert keyboard.x == pytest.approx(0.35, abs=0.011)  # 0.15 m ahead of the robot, not 3 m
    keyboard.yaw = 5.0
    keyboard.limit_to(0.2, 0.0, 1.0, 0.15, 0.5)
    assert keyboard.yaw == pytest.approx(1.5)


# ---- TargetMotion -----------------------------------------------------------------------------------
def test_take_over_starts_manual_from_where_the_robot_is():
    motion = make('strafe')
    for i in range(50):
        motion.step((i + 1) * DT)
    where = (0.4, -0.9, 2.0)             # the measured pose, wherever the strafe got to
    assert motion.take_over(where, 0.5) is True
    assert motion.manual and motion.kind == MANUAL_KIND
    assert motion.step(0.51) == pytest.approx(where)      # no trip home
    motion.command(0.51, 0.0, 1.0, 0.0, 'world')
    x, y, yaw = motion.step(0.61)
    assert (x, y, yaw) == pytest.approx((0.4, -0.8, 2.0), abs=1e-6)


def test_take_over_while_manual_changes_nothing_but_the_pose():
    motion = make('keyboard')
    assert motion.take_over((1.0, 1.0, 0.0), 0.0) is False
    assert motion.step(0.01) == pytest.approx((1.0, 1.0, 0.0))


def test_take_over_clears_a_pause():
    motion = make('spin')
    motion.set_paused(True, 0.1)
    motion.take_over((0.0, 0.0, 0.0), 0.2)
    assert motion.paused is False


def test_settle_time_uses_the_given_speed_limits():
    slow = make('keyboard', speed_limits={'x': 1.0, 'y': 1.0, 'yaw': 1.0})
    fast = make('keyboard')              # the joint position controllers' caps (target_model.CMD_MAX)
    away = (slow.base_pose[0] + 2.0, slow.base_pose[1], slow.base_pose[2])
    assert slow.settle_time(away) > fast.settle_time(away) + 1.0


# ---- VelocityTracker --------------------------------------------------------------------------------
def test_tracker_follows_a_moving_reference_with_feedforward():
    tracker = VelocityTracker()
    assert tracker.command(0.0, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)) == (0.0, 0.0, 0.0)
    vx, vy, wz = tracker.command(0.01, (0.01, 0.0, 0.06), (0.0, 0.0, 0.0))
    # 1 m/s and 6 rad/s of feedforward, plus kp times the 0.01 m / 0.06 rad error.
    assert vx == pytest.approx(1.0 + 5.0 * 0.01)
    assert wz == pytest.approx(6.0 + 6.0 * 0.06)
    assert vy == 0.0


def test_tracker_clamps_speed_and_yaw_rate():
    tracker = VelocityTracker(max_speed=3.0, max_yaw_rate=12.0)
    vx, vy, wz = tracker.command(0.0, (10.0, 10.0, 100.0), (0.0, 0.0, 0.0))
    assert math.hypot(vx, vy) == pytest.approx(3.0)
    assert vx == pytest.approx(vy)                         # the direction is kept
    assert wz == pytest.approx(12.0)


def test_tracker_drops_feedforward_after_a_gap_and_after_reset():
    tracker = VelocityTracker()
    tracker.command(0.0, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
    vx, _, _ = tracker.command(1.0, (1.0, 0.0, 0.0), (1.0, 0.0, 0.0))   # 1 s gap: no 1 m/s feedforward
    assert vx == pytest.approx(0.0)
    tracker.reset()
    assert tracker.command(1.01, (2.0, 0.0, 0.0), (2.0, 0.0, 0.0)) == (0.0, 0.0, 0.0)


def test_tracker_closes_the_loop_on_a_simulated_joint():
    """A joint that does what it is told converges on a static reference and follows a ramp."""
    tracker = VelocityTracker()
    pose = [1.0, -0.5, 0.3]
    t = 0.0
    for _ in range(200):
        t += DT
        vx, vy, wz = tracker.command(t, (0.0, 0.0, 0.0), tuple(pose))
        pose = [pose[0] + vx * DT, pose[1] + vy * DT, pose[2] + wz * DT]
    assert pose == pytest.approx([0.0, 0.0, 0.0], abs=1e-3)
    for i in range(200):
        t += DT
        reference = (0.5 * (i + 1) * DT, 0.0, 4.0 * (i + 1) * DT)        # 0.5 m/s, spinning 4 rad/s
        vx, vy, wz = tracker.command(t, reference, tuple(pose))
        pose = [pose[0] + vx * DT, pose[1] + vy * DT, pose[2] + wz * DT]
    assert pose[0] == pytest.approx(reference[0], abs=0.01)
    assert pose[2] == pytest.approx(reference[2], abs=0.05)


def test_tracker_limits_are_its_speeds():
    assert VelocityTracker(max_speed=2.0, max_yaw_rate=9.0).limits() == {'x': 2.0, 'y': 2.0, 'yaw': 9.0}
