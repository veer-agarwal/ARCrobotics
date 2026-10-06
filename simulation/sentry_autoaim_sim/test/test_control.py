"""The interactive controller's state machine (sentry_autoaim_sim/control.py) and the clock that gives
the target a predictable pause and resume (params.TrajectoryClock).

No ROS, no Gazebo and no terminal. The ramping class the controller drives both actors with is the real
one from sentry_sim's drive_teleop.py, loaded from its file the way the controller loads it, so these
checks exercise the same code a run does.

    python3 -m pytest test/test_control.py
"""
import importlib.util
import os
import subprocess
import sys

import pytest

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, PKG)
from sentry_autoaim_sim import control                      # noqa: E402
from sentry_autoaim_sim.params import TRAJECTORY_DEFAULTS, TrajectoryClock   # noqa: E402

_TELEOP = os.path.join(PKG, '..', 'sentry_sim', 'scripts', 'drive_teleop.py')
_spec = importlib.util.spec_from_file_location('drive_teleop', _TELEOP)
drive_teleop = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(drive_teleop)

DT = 1.0 / 30.0


def fresh(**kwargs):
    return control.ControlState(lambda: drive_teleop.DriveLogic(), **kwargs)


def drive(state, char, now=0.0, ticks=30):
    """Press a key and step for `ticks` frames, as the controller's loop does."""
    state.press(char, now)
    out = None
    for i in range(ticks):
        now += DT
        out = state.step(now, DT)
    return out


def test_default_active_actor_is_the_sentry():
    """Deterministic on purpose: a demo starts by driving the robot."""
    assert fresh().active == control.ACTOR_SENTRY
    assert fresh().target_mode == control.MANUAL
    assert fresh().paused is False


def test_tab_switches_the_actor_and_stops_the_one_left_behind():
    state = fresh()
    drive(state, 'w')
    assert state.logic[control.ACTOR_SENTRY].velocity[0] > 0.0
    state.press('\t', 1.0)
    assert state.active == control.ACTOR_TARGET
    assert state.logic[control.ACTOR_SENTRY].velocity == [0.0, 0.0, 0.0]   # no coasting robot
    state.press('\t', 2.0)
    assert state.active == control.ACTOR_SENTRY


def test_sentry_keys_only_move_the_sentry():
    state = fresh()
    velocities = drive(state, 'w')
    assert velocities[control.ACTOR_SENTRY][0] > 0.0
    assert velocities[control.ACTOR_TARGET] == (0.0, 0.0, 0.0)


def test_target_keys_only_move_the_target():
    state = fresh()
    state.press('\t', 0.0)
    velocities = drive(state, 'w', now=0.0)
    assert velocities[control.ACTOR_TARGET][0] > 0.0
    assert velocities[control.ACTOR_SENTRY] == (0.0, 0.0, 0.0)


def test_an_automatic_mode_stops_the_controller_driving_the_target():
    """In an automatic mode the controller publishes no target command at all, so the trajectory owns
    the target (aim_target_driver.py ignores manual commands then as well)."""
    state = fresh()
    state.press('\t', 0.0)
    drive(state, 'w', now=0.0)
    state.press('3', 1.0)                      # strafe
    assert state.target_mode == 'strafe'
    assert (control.PARAM, 'trajectory', 'strafe') in state.requests
    # The zeros that stop the driver's integrator, then silence.
    flushed = [state.step(1.0 + i * DT, DT)[control.ACTOR_TARGET] for i in range(control.FLUSH_TICKS)]
    assert flushed == [(0.0, 0.0, 0.0)] * control.FLUSH_TICKS
    assert state.step(2.0, DT)[control.ACTOR_TARGET] is None
    # A mode key never moves the keyboard to another actor: TAB owns that, and only that.
    assert state.active == control.ACTOR_TARGET
    assert 'strafe drives it' in '\n'.join(state.status())


def test_manual_mode_takes_the_target_back_from_the_trajectory():
    state = fresh(target_mode='strafe')
    assert state.step(0.0, DT)[control.ACTOR_TARGET] is None
    state.press('m', 1.0)
    assert state.target_mode == control.MANUAL
    assert (control.PARAM, 'trajectory', 'keyboard') in state.requests   # the driver's name
    state.press('\t', 1.0)
    assert drive(state, 'w', now=1.0)[control.ACTOR_TARGET][0] > 0.0


def test_pause_holds_the_target_still_and_resume_gives_it_back():
    state = fresh()
    state.press('\t', 0.0)
    drive(state, 'w', now=0.0)
    state.press('p', 1.0)
    assert state.paused is True
    assert (control.PARAM, 'paused', True) in state.requests
    assert state.step(1.0, DT)[control.ACTOR_TARGET] == (0.0, 0.0, 0.0)   # zero, immediately
    state.take_requests()
    state.press('p', 2.0)
    assert state.paused is False
    assert (control.PARAM, 'paused', False) in state.requests
    assert drive(state, 'w', now=2.0)[control.ACTOR_TARGET][0] > 0.0


def test_a_paused_automatic_target_is_still_not_driven_manually():
    state = fresh(target_mode='strafe', paused=True)
    assert state.step(0.0, DT)[control.ACTOR_TARGET] is None


def test_no_mode_change_can_leave_two_nonzero_target_commands():
    """Whatever order the keys come in, a nonzero manual command exists only in manual mode."""
    state = fresh()
    state.press('\t', 0.0)
    now = 0.0
    for char in ('w', '2', 'w', 'm', 'w', 'p', 'w', 'p', '4', 'w', 'm'):
        now += 0.5
        state.press(char, now)
        for _ in range(5):
            now += DT
            velocity = state.step(now, DT)[control.ACTOR_TARGET]
            if velocity is None:
                continue
            if state.target_mode != control.MANUAL or state.paused:
                assert velocity == (0.0, 0.0, 0.0), f'{char}: {state.target_mode} moved manually'


def test_stopping_everything_zeroes_both_actors():
    state = fresh()
    drive(state, 'w')
    state.press('\t', 1.0)
    drive(state, 'w', now=1.0)
    state.stop_all()
    velocities = state.step(2.0, DT)
    assert velocities[control.ACTOR_SENTRY] == (0.0, 0.0, 0.0)
    assert velocities[control.ACTOR_TARGET] == (0.0, 0.0, 0.0)


def test_space_stops_the_active_actor_at_once():
    state = fresh()
    drive(state, 'w')
    state.press(' ', 1.0)
    assert state.step(1.0, DT)[control.ACTOR_SENTRY] == (0.0, 0.0, 0.0)


def test_help_and_quit_are_reported_to_the_caller():
    state = fresh()
    assert state.press('h', 0.0) == 'help'
    assert state.press('?', 0.0) == 'help'
    assert state.press('\x1b', 0.0) == 'quit'
    assert state.press('\x03', 0.0) == 'quit'
    assert state.press('c', 0.0) == 'camera'


def test_every_mode_key_maps_to_a_trajectory_the_driver_knows():
    for key, mode in control.MODE_KEYS.items():
        assert mode in control.TARGET_MODES
        assert control.driver_kind(mode) in TRAJECTORY_DEFAULTS, f'{key} -> unknown trajectory'
    assert control.mode_of_kind('keyboard') == control.MANUAL
    assert control.mode_of_kind('strafe') == 'strafe'
    assert control.mode_of_kind('nonsense') == control.MANUAL


def test_status_block_shows_the_state():
    state = fresh(target_mode='strafe', paused=True)
    text = '\n'.join(state.status(gimbal_mode='tracking'))
    assert 'SENTRY' in text and 'STRAFE' in text and 'Target paused: YES' in text
    assert 'TRACKING' in text
    assert max(len(line) for line in state.status()) <= 100   # the block is redrawn in place


# ---- the wrappers ------------------------------------------------------------------------------------
REPO = os.path.abspath(os.path.join(PKG, '..', '..', '..'))


def script(name):
    with open(os.path.join(REPO, 'scripts', name), encoding='utf-8') as f:
        return f.read()


def test_the_native_wrapper_keeps_drive_and_drive_target_and_adds_control():
    """The older per-actor commands are not replaced; the controller is a third one."""
    text = script('run-autoaim.sh')
    for command in ('control)', 'drive)', 'drive-target)'):
        assert f'    {command}' in text, f'{command} missing from the run-autoaim.sh commands'
    assert 'autoaim_control.py' in text
    assert 'drive_teleop.py' in text            # drive still runs the old teleop


def test_the_docker_wrapper_runs_the_controller_in_the_running_container():
    """control must attach to the container the simulation is in (docker exec), not start a new one."""
    text = script('run-autoaim-docker.sh')
    assert 'exec_in_container control' in text
    assert 'exec_in_container drive ' in text and 'exec_in_container drive-target ' in text
    # exec_in_container runs the native script by name, so the container's ROS and workspace are the
    # ones the simulation uses, and it checks that a container is actually running first.
    assert 'docker_command[@]}" exec -it "${container_name}" ./scripts/run-autoaim.sh' in text
    assert 'require_running' in text


def test_tab_gives_the_sentry_the_keys_from_every_target_state():
    """The live bug: after a mode key the keyboard stayed where it was put, but an earlier version
    moved it, so the next TAB landed on the automatic target and WASD appeared dead."""
    for mode_key in ('m', '1', '2', '3', '4', '5'):
        state = fresh()
        state.press('\t', 0.0)                 # drive the target
        drive(state, 'w', now=0.0)
        state.press(mode_key, 1.0)             # change the target's mode
        assert state.active == control.ACTOR_TARGET, f'{mode_key} moved the keyboard'
        state.press('\t', 1.0)                 # TAB: now the sentry
        assert state.active == control.ACTOR_SENTRY
        velocities = drive(state, 'w', now=1.0)
        assert velocities[control.ACTOR_SENTRY][0] > 0.0, f'{mode_key}: the sentry did not move'


def test_tab_works_while_the_target_is_paused_and_changes_nothing_about_it():
    state = fresh(target_mode='spin', paused=True)
    state.press('\t', 0.0)
    state.take_requests()
    assert state.active == control.ACTOR_TARGET
    assert drive(state, 'w', now=0.0)[control.ACTOR_TARGET] is None   # the trajectory still owns it
    state.press('\t', 1.0)
    assert drive(state, 'w', now=1.0)[control.ACTOR_SENTRY][0] > 0.0
    assert state.target_mode == 'spin' and state.paused is True       # TAB changed neither
    assert state.take_requests() == []                               # and asked the driver for nothing


def test_manual_to_spin_then_tab_to_the_sentry_and_drive():
    state = fresh()
    state.press('\t', 0.0)
    drive(state, 'w', now=0.0)                 # drive the target by hand
    state.press('5', 1.0)                      # spin
    state.press('\t', 1.0)
    assert state.active == control.ACTOR_SENTRY
    velocities = drive(state, 'd', now=1.0)
    assert velocities[control.ACTOR_SENTRY][1] < 0.0        # strafing right
    assert velocities[control.ACTOR_TARGET] is None         # the spin keeps the target


def test_manual_to_circle_then_tab_twice_and_back_to_manual():
    state = fresh()
    state.press('\t', 0.0)
    drive(state, 'w', now=0.0)
    state.press('4', 1.0)                      # circle
    state.press('\t', 1.0)                     # to the sentry
    state.press('\t', 1.5)                     # back to the target
    assert state.active == control.ACTOR_TARGET
    # The zeros that stopped the driver's integrator come first, then the circle has the target alone.
    for tick in range(control.FLUSH_TICKS):
        assert state.step(1.5 + tick * DT, DT)[control.ACTOR_TARGET] == (0.0, 0.0, 0.0)
    assert state.step(1.6, DT)[control.ACTOR_TARGET] is None
    state.press('m', 2.0)                      # manual again
    assert state.target_mode == control.MANUAL
    assert drive(state, 'w', now=2.0)[control.ACTOR_TARGET][0] > 0.0


def test_manual_clears_a_pause_so_the_target_is_drivable_at_once():
    state = fresh(target_mode='spin', paused=True)
    state.press('m', 0.0)
    assert state.target_mode == control.MANUAL
    assert state.paused is False
    assert (control.PARAM, 'paused', False) in state.requests
    state.press('\t', 0.0)
    assert drive(state, 'w', now=0.0)[control.ACTOR_TARGET][0] > 0.0


def test_manual_while_already_manual_only_clears_a_pause():
    state = fresh(target_mode=control.MANUAL, paused=True)
    state.press('m', 0.0)
    assert state.paused is False
    assert state.target_mode == control.MANUAL
    assert [r for r in state.requests if r[0] == control.RESET_TARGET] == []   # nothing destructive


def test_the_reset_key_asks_only_for_a_target_reset():
    state = fresh()
    state.press('\t', 0.0)
    drive(state, 'w', now=0.0)
    state.press('r', 1.0)
    assert (control.RESET_TARGET,) in state.requests
    assert [r for r in state.requests if r[0] == control.PARAM] == []   # no mode or pause change
    assert state.target_mode == control.MANUAL
    # The target's manual velocity is dropped, and the sentry is not touched at all.
    assert state.step(1.0, DT)[control.ACTOR_TARGET] == (0.0, 0.0, 0.0)
    assert state.logic[control.ACTOR_SENTRY].velocity == [0.0, 0.0, 0.0]


def test_the_rapid_sequence_from_the_live_session():
    """M -> 5 -> P -> M -> TAB -> TAB -> 3 -> 1, then the sentry and the target must both behave."""
    state = fresh()
    now = 0.0
    for char in ('m', '5', 'p', 'm', '\t', '\t', '3', '1'):
        now += 0.25
        state.press(char, now)
        for _ in range(3):
            now += DT
            velocities = state.step(now, DT)
            target = velocities[control.ACTOR_TARGET]
            if target is not None and (state.target_mode != control.MANUAL or state.paused):
                assert target == (0.0, 0.0, 0.0)
    assert state.target_mode == 'static'
    assert state.paused is False
    assert state.active == control.ACTOR_SENTRY
    assert drive(state, 'w', now=now)[control.ACTOR_SENTRY][0] > 0.0
    assert state.step(now + 1.0, DT)[control.ACTOR_TARGET] is None


def bash_control_mode(interactive, *arguments):
    """control_mode_reason from scripts/lib/control_mode.sh, as the wrapper calls it."""
    library = os.path.join(REPO, 'scripts', 'lib', 'control_mode.sh')
    command = f'source {library}; control_mode_reason ' + ' '.join(
        [str(interactive)] + [f"'{a}'" for a in arguments])
    return subprocess.run(['bash', '-c', command], capture_output=True, text=True,
                          check=True).stdout.strip()


def test_run_control_takes_the_terminal_only_for_a_run_a_person_is_watching():
    """The guard that decides whether --control may own stdin (scripts/lib/control_mode.sh)."""
    assert bash_control_mode(1) == ''                                   # a plain interactive run
    assert bash_control_mode(1, 'gimbal_mode:=tracking', 'trajectory:=strafe') == ''
    assert bash_control_mode(1, 'duration_s:=0') == ''                  # 0 means "until Ctrl+C"
    assert bash_control_mode(1, 'duration_s:=0.0') == ''
    assert bash_control_mode(1, 'headless:=false') == ''
    assert 'not a terminal' in bash_control_mode(0)                     # a pipe: CI, a sweep
    assert 'headless' in bash_control_mode(1, 'headless:=true')
    assert 'timed run' in bash_control_mode(1, 'duration_s:=20')


def test_run_control_keeps_the_launch_alive_separately_and_stops_it_on_exit():
    """The pieces run --control depends on, in scripts/run-autoaim.sh."""
    text = script('run-autoaim.sh')
    # Job control, or bash gives the background launch SIGINT=ignore and nothing can interrupt it.
    assert 'set -m' in text
    assert '>"${control_log}" 2>&1 </dev/null &' in text                # logs to a file, no stdin
    assert "trap 'stop_launch; log_tail \"${control_log}\"' EXIT" in text
    assert "trap 'exit 130' INT" in text                                # the EXIT trap gets to finish
    assert 'kill -INT -- "-${pid}"' in text                             # the launch's whole group
    assert 'ros2 param get /aim_target_driver trajectory' in text       # wait until the sim answers
    assert 'tail -n 8' in text                                          # the last lines on exit
    # Plain run must still hand the terminal to the launch.
    assert 'launch "${arguments[@]}"' in text


def test_no_cv_detection_file_is_touched_by_the_controller():
    """The controller talks to CV_Detection's nodes only through published topics and parameters."""
    for name in ('sentry_autoaim_sim/control.py',):
        with open(os.path.join(PKG, name), encoding='utf-8') as f:
            source = f.read()
        assert 'yolo_cpp' not in source
        assert 'cv_auto_aim_interfaces' not in source


# ---- the target's trajectory clock ------------------------------------------------------------------
def test_phase_is_the_run_time_when_nothing_is_paused():
    clock = TrajectoryClock()
    clock.start(100.0)
    assert clock.advance(100.0, False) == pytest.approx(0.0)
    assert clock.advance(105.0, False) == pytest.approx(5.0)


def test_pause_freezes_the_phase_and_resume_continues_it():
    """A strafe picks up mid sweep instead of restarting: the time spent paused is subtracted."""
    clock = TrajectoryClock()
    clock.start(0.0)
    clock.advance(2.0, False)
    frozen = clock.advance(2.0, True)
    assert frozen == pytest.approx(2.0)
    for t in (2.5, 3.0, 5.0):
        assert clock.advance(t, True) == pytest.approx(2.0)   # the phase does not move while paused
    assert clock.advance(5.5, False) == pytest.approx(2.0)    # the interval that ended paused counts
    assert clock.advance(6.5, False) == pytest.approx(3.0)    # then it continues from where it stopped


def test_phase_is_none_before_the_run_starts():
    clock = TrajectoryClock()
    assert clock.advance(1.0, False) is None
    clock.start(1.0)
    assert clock.advance(1.0, False) == pytest.approx(0.0)
