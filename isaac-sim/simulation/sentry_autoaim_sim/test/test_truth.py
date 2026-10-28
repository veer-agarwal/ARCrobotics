"""Armor-panel ground truth and the aim error measured against it (sentry_autoaim_sim/truth.py).

No ROS, no Gazebo: every number here is computed from the armor_plate model file and hand-checkable
geometry.

    python3 -m pytest test/test_truth.py
"""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from sentry_autoaim_sim import truth as t              # noqa: E402
from sentry_autoaim_sim.target_model import plate_body_size   # noqa: E402

PLATE_MODEL = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                           '..', 'sentry_sim', 'models', 'armor_plate', 'model.sdf')
RANGE_M = 3.0
PLATE_Z = 0.192


def facing_minus_x():
    """Rotation of a plate whose front face looks along world -X (CV plate frame: x right, y down,
    +z into the robot, so +z is +X)."""
    z_axis = np.array([1.0, 0.0, 0.0])
    y_axis = np.array([0.0, 0.0, -1.0])
    return np.column_stack([np.cross(y_axis, z_axis), y_axis, z_axis])


@pytest.fixture
def panel():
    size = t.plate_panel_size(PLATE_MODEL)
    return t.panel_record((RANGE_M, 0.0, PLATE_Z), facing_minus_x(), size, 1.25,
                          robot='aim_target', index=0, team='blue', armor_number=3)


def test_panel_size_matches_the_model(panel):
    """The panel size is the plate body box from the model, not a number repeated in Python."""
    width, height, thickness = t.plate_panel_size(PLATE_MODEL)
    assert (width, height) == plate_body_size(PLATE_MODEL)   # same source as the scorer uses
    assert (width, height, thickness) == pytest.approx((0.140, 0.125, 0.010))
    assert panel['size'] == pytest.approx((0.140, 0.125, 0.010))


def test_panel_record_identifies_the_panel(panel):
    """Ids and the class string scale to more robots and panels without new fields."""
    assert panel['key'] == 'aim_target/armor_0'
    assert panel['class_id'] == 'blue:3'
    assert panel['robot'] == 'aim_target'
    assert panel['index'] == 0
    assert t.panel_record((0, 0, 0), np.eye(3), (1, 1, 1), 0.0, robot='enemy_2',
                          index=3)['key'] == 'enemy_2/armor_3'


def test_panel_pose_matches_the_given_gazebo_pose(panel):
    """Ground truth is passed through, not recomputed: position, rotation and stamp are the inputs."""
    assert panel['position'] == pytest.approx([RANGE_M, 0.0, PLATE_Z])
    assert panel['rotation'] == pytest.approx(facing_minus_x())
    assert panel['stamp'] == 1.25            # simulation seconds from the pose message
    # The front face looks back at a camera on the -X side.
    assert t.panel_normal(panel['rotation']) == pytest.approx([-1.0, 0.0, 0.0])


def test_exact_aim_has_no_error(panel):
    """A ray straight at the panel centre: no angular error, no miss, a hit, the true range."""
    error = t.aim_truth_error((0.0, 0.0, PLATE_Z), np.array([1.0, 0.0, 0.0]), panel)
    assert error['angle_deg'] == pytest.approx(0.0)
    assert error['miss_m'] == pytest.approx(0.0)
    assert error['range_m'] == pytest.approx(RANGE_M)
    assert error['hit'] is True


@pytest.mark.parametrize('degrees', [0.25, 1.0, 2.0])
def test_angular_error_becomes_a_miss_in_metres(panel, degrees):
    """The miss distance is the geometric one: range * tan(angle) at the plate plane."""
    angle = math.radians(degrees)
    direction = np.array([math.cos(angle), math.sin(angle), 0.0])
    error = t.aim_truth_error((0.0, 0.0, PLATE_Z), direction, panel)
    assert error['angle_deg'] == pytest.approx(degrees)
    assert error['miss_m'] == pytest.approx(RANGE_M * math.tan(angle), rel=1e-9)
    # 140 mm wide plate: a 1 degree error at 3 m (52 mm) still hits, 2 degrees (105 mm) does not.
    assert error['hit'] is (RANGE_M * math.tan(angle) <= 0.070)


def test_metrics_are_finite_or_explicitly_not_a_number(panel):
    """Every metric is finite for a ray that reaches the plane, and nan (never a wrong number) for one
    that does not."""
    good = t.aim_truth_error((0.0, 0.0, PLATE_Z), np.array([1.0, 0.0, 0.0]), panel)
    assert all(math.isfinite(good[k]) for k in ('angle_deg', 'miss_m', 'range_m', 'local_x', 'local_y'))
    away = t.aim_truth_error((0.0, 0.0, PLATE_Z), np.array([-1.0, 0.0, 0.0]), panel)
    assert away['angle_deg'] == pytest.approx(180.0)
    assert math.isnan(away['miss_m'])
    assert away['hit'] is False
    parallel = t.aim_truth_error((0.0, 0.0, PLATE_Z), np.array([0.0, 1.0, 0.0]), panel)
    assert math.isnan(parallel['miss_m'])


def test_gravity_compensation_is_removed_before_comparing():
    """A solver that raised its aim by 0.5 g t^2 is compared on the line of sight it meant.

    The correction walks `range_m` along the raised ray and lowers that point by the drop, which is how
    aim_metrics.py scores every run. Because the raised ray is slightly longer than the horizontal
    range, undoing it leaves a residue of a few thousandths of a degree. Both tools share that residue
    on purpose, so their numbers compare; this test pins it instead of hiding it.
    """
    flight = 0.17
    drop = 0.5 * 9.80665 * flight * flight
    pitch = math.atan2(drop, RANGE_M)                      # the lift it added at this range
    direction = t.line_of_sight((0.0, 0.0, PLATE_Z), 0.0, pitch, flight_time=flight,
                                gravity_comp=True, range_m=RANGE_M)
    residue_deg = abs(math.degrees(math.asin(direction[2] / np.linalg.norm(direction))))
    assert residue_deg < 0.01                              # back to a flat line of sight
    kept = t.line_of_sight((0.0, 0.0, PLATE_Z), 0.0, pitch, flight_time=flight, gravity_comp=False)
    assert kept[2] > 0.0
    assert math.degrees(math.asin(kept[2])) > 0.5          # the lift is real when it is kept


def test_panel_selection_prefers_the_panel_aimed_at_and_the_one_facing_the_camera():
    """With several panels, "which one" is answered by geometry, so a solver's choice can be checked."""
    size = t.plate_panel_size(PLATE_MODEL)
    front = t.panel_record((RANGE_M, 0.0, PLATE_Z), facing_minus_x(), size, 0.0, index=0)
    # A second panel 1 m to the left, facing the same way.
    left = t.panel_record((RANGE_M, 1.0, PLATE_Z), facing_minus_x(), size, 0.0, index=1)
    origin = (0.0, 0.0, PLATE_Z)
    assert t.nearest_panel(origin, np.array([1.0, 0.0, 0.0]), [front, left]) == 0
    assert t.nearest_panel(origin, np.array([3.0, 1.0, 0.0]) / np.linalg.norm([3.0, 1.0, 0.0]),
                           [front, left]) == 1
    assert t.most_face_on_panel(origin, [front, left]) == 0
    assert t.nearest_panel(origin, np.array([1.0, 0.0, 0.0]), []) is None


def test_interpolation_uses_simulation_time_and_refuses_to_extrapolate():
    rotation = facing_minus_x()
    samples = [(1.0, rotation, np.array([3.0, 0.0, PLATE_Z])),
               (1.1, rotation, np.array([3.0, 1.0, PLATE_Z]))]
    _, position = t.interpolate(samples, 1.05)
    assert position == pytest.approx([3.0, 0.5, PLATE_Z])
    assert t.interpolate(samples, 2.0) is None      # waits for truth instead of guessing
    assert t.interpolate([], 1.0) is None
