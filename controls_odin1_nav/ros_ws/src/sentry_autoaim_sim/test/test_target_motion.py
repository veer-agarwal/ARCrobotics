"""Target mode transitions (sentry_autoaim_sim/target_motion.py): the live bugs, as tests.

Choosing a mode (M or 1-5) puts the target back at its canonical base pose and heading, drops every
trace of the mode before it, and starts the new one at phase 0. Pause resets nothing: it freezes the
target where it is and resumes the same sweep. No ROS, no Gazebo.

    python3 -m pytest test/test_target_motion.py
"""
import math
import os
import sys

import pytest

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, PKG)
from sentry_autoaim_sim.geometry import KeyboardTarget, Trajectory   # noqa: E402
from sentry_autoaim_sim.params import scaled_params_for   # noqa: E402
from sentry_autoaim_sim.target_motion import MANUAL_KIND, TargetMotion   # noqa: E402

DT = 0.01                      # the driver ticks at 100 Hz
SPIN_RATE = 6.0
SENTRY = (-2.05, 0.0)          # where the Sentry stands in these tests; the target faces it
# A command that moves the target faster than any trajectory would, to make a discontinuity obvious.
STEP_LIMIT_M = 0.05            # 5 m/s for one 100 Hz tick: above this a command is a jump
STEP_LIMIT_RAD = 0.3           # 30 rad/s for one tick


def make(kind='keyboard', now=0.0, **kwargs):
    """A TargetMotion whose run has already started, like a live simulation."""
    defaults = dict(distance=3.0, z=0.192, speed=1.0, amplitude=1.3, frequency=0.5,
                    spin_rate=SPIN_RATE)
    defaults.update(kwargs)
    # aim_target_driver.py keeps the motion parameters of the kind it is entering and zeroes the rest
    # (params.scaled_params_for); the same rule applies here, so these tests see what a run sees.
    state = dict(defaults)

    def rebuild(new_kind):
        state.update(scaled_params_for(new_kind, state))
        return Trajectory(new_kind, SENTRY[0], SENTRY[1], 0.0, **state)

    trajectory = rebuild(kind)
    x, y, _, yaw = trajectory.state(0.0)
    motion = TargetMotion(trajectory, KeyboardTarget(x, y, yaw, None, 0.5), rebuild=rebuild,
                          sentry_position=SENTRY)
    motion.start(now)
    motion.step(now)
    return motion


def run(motion, until, start, command=None):
    """Tick to `until`, optionally commanding a manual twist each tick; returns the poses."""
    poses, t = [], start
    while t < until - 1e-9:
        t += DT
        if command is not None:
            motion.command(t, *command)
        poses.append(motion.step(t))
    return poses


def drive_away(motion, start=0.0, seconds=2.0, command=(0.5, 0.3, 0.0)):
    """Drive the target somewhere else by hand; returns (end time, pose)."""
    assert motion.manual
    poses = run(motion, start + seconds, start, command=command)
    moved = math.dist(poses[-1][:2], motion.spawn_pose[:2])
    assert moved > 0.5, f'the target should have moved away from its spawn pose, moved {moved:.2f} m'
    return start + seconds, poses[-1]


def at_base(motion, pose, tolerance=1e-9):
    """True when `pose` is the base pose, allowing for the yaw being an equivalent angle."""
    from sentry_autoaim_sim.geometry import wrap_angle
    return (math.dist(pose[:2], motion.base_pose[:2]) < tolerance
            and abs(wrap_angle(pose[2] - motion.base_pose[2])) < tolerance)


def settle(motion, now):
    """Tick past the time the target needs to travel home, and return the time reached."""
    reached = motion.start_time + DT
    run(motion, reached, now)
    return reached


def biggest_step(poses):
    """(largest position step, largest yaw step) between consecutive commands."""
    position = max((math.dist(a[:2], b[:2]) for a, b in zip(poses, poses[1:])), default=0.0)
    yaw = max((abs(b[2] - a[2]) for a, b in zip(poses, poses[1:])), default=0.0)
    return position, yaw


# ---- 1-6: every mode key starts from the canonical base pose ----------------------------------------
def drive_and_rotate(motion, start=0.0, seconds=2.0):
    """Drive the target away from base AND rotate it, which is what the live session did."""
    assert motion.manual
    poses = run(motion, start + seconds, start, command=(0.6, 0.4, 0.8))
    assert math.dist(poses[-1][:2], motion.base_pose[:2]) > 0.5
    assert abs(poses[-1][2] - motion.base_pose[2]) > 0.5
    return start + seconds, poses[-1]


@pytest.mark.parametrize('kind', [MANUAL_KIND, 'static', 'constant', 'strafe', 'circle', 'spin'])
def test_a_mode_key_returns_the_target_to_base_before_the_mode_begins(kind):
    motion = make()
    now, moved = drive_and_rotate(motion)
    assert not at_base(motion, moved)
    motion.set_mode(kind, now)
    # Position and heading are the canonical base ones, immediately.
    assert at_base(motion, motion.pose)
    assert motion.origin_position == pytest.approx(motion.base_pose[:2])
    # No velocity of any kind survives.
    assert motion.keyboard.velocity == (0.0, 0.0, 0.0)
    # The phase starts at zero, and only once the target has had time to travel home.
    assert motion.phase(now) == pytest.approx(0.0)
    assert motion.start_time > now
    # Every tick strictly before the phase starts (run() overshoots its end by one tick).
    held = run(motion, motion.start_time - DT, now)
    assert all(at_base(motion, pose) for pose in held), f'{kind} moved before the target got home'
    # Then the mode runs from base, continuously.
    following = [held[-1]] + run(motion, motion.start_time + 2.0, motion.start_time)
    position_step, yaw_step = biggest_step(following)
    assert position_step < STEP_LIMIT_M, f'{kind}: {position_step:.3f} m in one tick'
    assert yaw_step < STEP_LIMIT_RAD, f'{kind}: {yaw_step:.3f} rad in one tick'


def test_manual_to_manual_also_resets_to_base():
    """A mode key means "start this from the beginning", including the mode already running."""
    motion = make()
    now, moved = drive_and_rotate(motion)
    assert motion.set_mode(MANUAL_KIND, now) is False      # the kind did not change
    assert at_base(motion, motion.pose)                    # but the target did go home
    assert motion.keyboard.velocity == (0.0, 0.0, 0.0)
    reached = settle(motion, now)
    assert at_base(motion, motion.pose)
    driven = run(motion, reached + 1.0, reached, command=(0.5, 0.0, 0.0))
    assert math.dist(driven[-1][:2], motion.base_pose[:2]) > 0.3   # and manual works from there


def test_static_holds_the_base_pose():
    motion = make()
    now, _ = drive_and_rotate(motion)
    motion.set_mode('static', now)
    for pose in run(motion, now + 3.0, now):
        assert at_base(motion, pose)


def test_spin_starts_from_the_base_yaw_not_from_a_manual_rotation():
    motion = make()
    now, moved = drive_and_rotate(motion)
    motion.set_mode('spin', now)
    assert at_base(motion, motion.pose)
    reached = settle(motion, now)
    turning = run(motion, reached + 1.0, reached)
    for pose in turning:
        assert math.dist(pose[:2], motion.base_pose[:2]) < 1e-9        # in place, at base
    from sentry_autoaim_sim.geometry import wrap_angle
    start_yaw = motion.base_pose[2]
    assert abs(wrap_angle(turning[0][2] - start_yaw)) < SPIN_RATE * DT * 3   # began at the base yaw
    assert turning[-1][2] - turning[0][2] == pytest.approx(SPIN_RATE * 1.0, rel=0.03)


def test_the_phase_is_zero_whichever_mode_is_entered():
    motion = make()
    now = 0.0
    for kind in ('strafe', 'circle', 'constant', 'spin', 'static', MANUAL_KIND):
        now += 1.0
        run(motion, now, now - 1.0)
        motion.set_mode(kind, now)
        assert motion.phase(now) == pytest.approx(0.0), kind
        assert at_base(motion, motion.pose), kind


# ---- 7-10: spin releases cleanly, and pause is the exception ----------------------------------------
def yaw_rate(poses):
    """Largest commanded yaw change per tick, as a rate."""
    return max((abs(b[2] - a[2]) / DT for a, b in zip(poses, poses[1:])), default=0.0)


def test_spin_then_pause_freezes_it_in_place_and_resumes_there():
    """P resets nothing: the target stays where it is and the same spin continues."""
    motion = make('spin')
    spinning = run(motion, 2.0, 0.0)
    assert yaw_rate(spinning) > 1.0
    motion.set_paused(True, 2.0)
    held = run(motion, 4.0, 2.0)
    assert yaw_rate([spinning[-1]] + held) == pytest.approx(0.0, abs=1e-9)   # stops at once
    assert held[-1][2] == pytest.approx(spinning[-1][2])                     # exactly where it was
    assert not at_base(motion, held[-1], tolerance=0.5)                      # NOT sent home
    motion.set_paused(False, 4.0)
    resumed = run(motion, 4.5, 4.0)
    assert resumed[0][2] == pytest.approx(held[-1][2], abs=SPIN_RATE * DT * 2)   # continues there
    assert yaw_rate(resumed) == pytest.approx(SPIN_RATE, rel=0.02)
    assert motion.phase(4.5) == pytest.approx(2.5, abs=0.05)                 # the paused time is gone


def test_spin_then_static_sends_it_home_and_stops():
    motion = make('spin')
    spinning = run(motion, 2.0, 0.0)
    assert abs(spinning[-1][2] - motion.base_pose[2]) > 1.0
    motion.set_mode('static', 2.0)
    assert at_base(motion, motion.pose)
    held = run(motion, 4.0, 2.0)
    assert all(at_base(motion, pose) for pose in held)
    assert yaw_rate(held) == pytest.approx(0.0, abs=1e-9)        # no stale angular velocity


def test_spin_then_manual_sends_it_home_and_hands_over():
    motion = make('spin')
    run(motion, 2.0, 0.0)
    motion.set_mode(MANUAL_KIND, 2.0)
    assert motion.manual
    assert at_base(motion, motion.pose)
    assert motion.keyboard.velocity == (0.0, 0.0, 0.0)
    reached = settle(motion, 2.0)
    idle = run(motion, reached + 1.0, reached)
    assert yaw_rate(idle) == pytest.approx(0.0, abs=1e-9)        # nothing is still turning
    assert all(at_base(motion, pose) for pose in idle)
    driven = run(motion, reached + 2.0, reached + 1.0, command=(0.0, 0.0, 1.0))
    assert driven[-1][2] - idle[-1][2] == pytest.approx(1.0, rel=0.05)   # and it drives


def test_a_paused_spin_is_taken_by_hand_from_base():
    """paused auto -> M: the pause is cleared, the target goes home, manual works at once."""
    motion = make('spin')
    run(motion, 1.0, 0.0)
    motion.set_paused(True, 1.0)
    motion.set_mode(MANUAL_KIND, 1.0)
    assert motion.paused is False                                # the mode key cleared it
    assert at_base(motion, motion.pose)
    reached = settle(motion, 1.0)
    driven = run(motion, reached + 1.0, reached, command=(0.4, 0.0, 0.0))
    assert math.dist(driven[-1][:2], motion.base_pose[:2]) > 0.2


@pytest.mark.parametrize('kind', ['strafe', 'circle', 'constant'])
def test_spin_to_another_trajectory_starts_it_from_base(kind):
    motion = make('spin')
    run(motion, 2.0, 0.0)
    motion.set_mode(kind, 2.0)
    assert at_base(motion, motion.pose)
    assert motion.origin_position == pytest.approx(motion.base_pose[:2])
    reached = settle(motion, 2.0)
    following = run(motion, reached + 2.0, reached)
    assert biggest_step(following)[0] < STEP_LIMIT_M
    assert yaw_rate(following) == pytest.approx(0.0, abs=1e-9)   # the spin is gone for good


def test_circle_to_strafe_to_manual_each_start_from_base():
    motion = make('circle')
    run(motion, 3.0, 0.0)
    motion.set_mode('strafe', 3.0)
    assert at_base(motion, motion.pose)
    reached = settle(motion, 3.0)
    strafing = run(motion, reached + 3.0, reached)
    assert biggest_step(strafing)[0] < STEP_LIMIT_M
    motion.set_mode(MANUAL_KIND, reached + 3.0)
    assert at_base(motion, motion.pose)
    idle = run(motion, reached + 4.0, reached + 3.0)
    assert all(at_base(motion, pose) for pose in idle)           # manual with no command holds base


# ---- pause and manual semantics ----------------------------------------------------------------------
def test_pause_freezes_the_phase_and_resume_continues_the_same_sweep():
    motion = make('strafe')
    before = run(motion, 2.0, 0.0)
    motion.set_paused(True, 2.0)
    held = run(motion, 5.0, 2.0)
    assert all(math.dist(pose[:2], before[-1][:2]) < 1e-9 for pose in held)
    motion.set_paused(False, 5.0)
    after = run(motion, 5.5, 5.0)
    assert math.dist(after[0][:2], before[-1][:2]) < STEP_LIMIT_M
    assert motion.phase(5.5) == pytest.approx(2.5, abs=0.05)


def test_a_manual_command_is_ignored_unless_manual_and_running():
    motion = make('strafe')
    assert motion.command(1.0, 1.0, 0.0, 0.0) is False       # an automatic mode owns the target
    motion.set_mode(MANUAL_KIND, 1.0)
    assert motion.command(1.0, 1.0, 0.0, 0.0) is True
    motion.set_paused(True, 1.0)
    assert motion.command(1.2, 1.0, 0.0, 0.0) is False       # paused: no manual motion either
    frozen = motion.pose
    run(motion, 2.0, 1.2, command=(1.0, 0.0, 0.0))
    assert motion.pose == pytest.approx(frozen)


# ---- R, the explicit reset ----------------------------------------------------------------------------
def test_reset_returns_the_target_to_base_and_keeps_the_mode():
    motion = make()
    now, _ = drive_and_rotate(motion)
    motion.set_mode('strafe', now)
    reached = settle(motion, now)
    run(motion, reached + 1.0, reached)
    motion.reset(reached + 1.0)
    assert at_base(motion, motion.pose)
    assert motion.kind == 'strafe'                       # the mode is kept
    assert motion.phase(reached + 1.0) == pytest.approx(0.0)


def test_reset_after_a_long_spin_turns_back_the_short_way():
    motion = make('spin')
    poses = run(motion, 8.0, 0.0)                  # 8 s at 6 rad/s: about 48 rad of accumulated yaw
    assert abs(poses[-1][2]) > 10.0
    motion.reset(8.0)
    assert abs(motion.pose[2] - poses[-1][2]) <= math.pi + 1e-6    # not 48 rad of unwinding
    assert at_base(motion, motion.pose)


def test_reset_in_manual_mode_puts_the_integrator_back_too():
    motion = make()
    now, _ = drive_and_rotate(motion)
    motion.reset(now)
    assert (motion.keyboard.x, motion.keyboard.y) == pytest.approx(motion.base_pose[:2])
    assert motion.keyboard.velocity == (0.0, 0.0, 0.0)
    assert at_base(motion, run(motion, now + 1.0, now)[-1])


# ---- 13: the rapid sequence from the live session -----------------------------------------------------
def test_rapid_mode_changes_leave_no_stale_motion():
    """M -> 5 -> P -> P -> M -> 3 -> 1, a quarter of a second apart.

    A mode key is a deliberate jump home, so the only large step allowed is at a mode key; between them
    the motion must be continuous, and at the end nothing may still be moving.
    """
    motion = make()
    now, _ = drive_and_rotate(motion)
    for step in ('manual', 'spin', 'pause', 'resume', 'manual', 'strafe', 'static'):
        if step == 'pause':
            motion.set_paused(True, now)
        elif step == 'resume':
            motion.set_paused(False, now)
        else:
            kind = MANUAL_KIND if step == 'manual' else step
            motion.set_mode(kind, now)
            assert at_base(motion, motion.pose), f'{step} did not start from base'
            assert motion.paused is False
        between = run(motion, now + 0.25, now, command=(0.3, 0.0, 0.2) if motion.manual else None)
        assert biggest_step(between)[0] < STEP_LIMIT_M, f'{step}: a jump between mode keys'
        now += 0.25
    assert motion.kind == 'static'
    held = run(motion, now + 1.0, now)
    assert all(at_base(motion, pose) for pose in held)
    assert yaw_rate(held) == pytest.approx(0.0, abs=1e-9)


def test_only_one_authority_moves_the_target():
    """In an automatic mode the manual integrator is not consulted at all, whatever it holds."""
    motion = make()
    now, _ = drive_and_rotate(motion)
    motion.keyboard.velocity = (5.0, 5.0, 5.0)        # a stale manual command, as bad as it gets
    motion.keyboard.command_time = now
    motion.set_mode('static', now)
    assert all(at_base(motion, pose) for pose in run(motion, now + 1.0, now))
