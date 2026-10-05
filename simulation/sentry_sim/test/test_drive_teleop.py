"""Key handling and ramping of scripts/drive_teleop.py (no terminal, no ROS)."""
import importlib.util
from pathlib import Path

import pytest

_spec = importlib.util.spec_from_file_location(
    'drive_teleop', Path(__file__).resolve().parents[1] / 'scripts' / 'drive_teleop.py')
drive_teleop = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(drive_teleop)


def run(logic, presses, until, dt=1.0 / 30.0, start=0.0):
    """Feed (time, char) presses and step at 30 Hz up to `until`; returns the last velocity."""
    presses = sorted(presses)
    t, v = start, (0.0, 0.0, 0.0)
    while t < until - 1e-9:
        t += dt
        while presses and presses[0][0] <= t:
            logic.press(presses.pop(0)[1], t)
        v = logic.step(t, dt)
    return v


def held(char, start, end, rate=30.0):
    """Autorepeat: one press at start, repeats from start + 0.5 s at `rate`."""
    times = [start] + [start + 0.5 + i / rate for i in range(int((end - start - 0.5) * rate))]
    return [(t, char) for t in times]


@pytest.mark.parametrize('char,axis,sign', [('w', 0, 1), ('s', 0, -1), ('a', 1, 1), ('d', 1, -1),
                                            ('q', 2, 1), ('e', 2, -1)])
def test_each_key_drives_its_axis(char, axis, sign):
    logic = drive_teleop.DriveLogic()
    v = run(logic, held(char, 0.0, 2.0), 2.0)
    expected = [0.0, 0.0, 0.0]
    expected[axis] = sign * logic.base[axis]
    assert v == pytest.approx(expected)


def test_velocity_ramps_instead_of_jumping():
    logic = drive_teleop.DriveLogic(linear_speed=1.0, linear_accel=2.0)
    v = run(logic, held('w', 0.0, 2.0), 0.2)
    assert v[0] == pytest.approx(0.4, abs=0.05)     # 2 m/s^2 for 0.2 s


def test_release_stops_after_the_repeat_hold():
    logic = drive_teleop.DriveLogic()
    run(logic, held('w', 0.0, 2.0), 2.0)
    v = run(logic, [], 3.0, start=2.0)                # released at 2.0: ramps back down
    assert v == pytest.approx((0.0, 0.0, 0.0))


def test_shift_boosts_and_space_stops_at_once():
    logic = drive_teleop.DriveLogic(boost=2.0)
    assert run(logic, held('W', 0.0, 2.0), 2.0)[0] == pytest.approx(2.0)
    logic.press(' ', 2.0)
    assert logic.step(2.0 + 1 / 30, 1 / 30) == (0.0, 0.0, 0.0)


def test_speed_scale_and_opposite_keys():
    logic = drive_teleop.DriveLogic()
    for char in '++':
        logic.press(char, 0.0)
    assert logic.scale == 1.5
    assert run(logic, held('w', 0.0, 2.0), 2.0)[0] == pytest.approx(1.5)
    logic = drive_teleop.DriveLogic()
    assert run(logic, held('w', 0.0, 2.0) + held('s', 0.0, 2.0), 2.0)[0] == pytest.approx(0.0)
    for _ in range(10):
        logic.press('-', 0.0)
    assert logic.scale == 0.25


def test_quit_and_camera_keys():
    logic = drive_teleop.DriveLogic()
    assert logic.press('\x1b', 0.0) == 'quit'
    assert logic.press('\x03', 0.0) == 'quit'
    assert logic.press('c', 0.0) == 'camera'
