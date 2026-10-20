"""Frame conventions, plate geometry, trajectories and ballistics of sentry_autoaim_sim.geometry."""
import math
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sentry_autoaim_sim import geometry as g  # noqa: E402


@pytest.mark.parametrize('yaw,pitch,roll', [(0, 0, 0), (0.7, 0.2, 0.05), (-2.5, -0.4, -0.1), (3.0, 0.3, 0)])
def test_attitude_round_trip(yaw, pitch, roll):
    r = g.camera_to_inertial_rotation(yaw, pitch, roll)
    assert np.allclose(g.attitude_from_rotation(r), (yaw, pitch, roll), atol=1e-9)


def test_attitude_signs_match_the_controller_convention():
    # Link yawed left (counter-clockwise from above) is a NEGATIVE yaw: +yaw is right.
    yaw, pitch, _ = g.attitude_of_link(g.rot_z(0.3))
    assert yaw == pytest.approx(-0.3) and pitch == pytest.approx(0.0, abs=1e-12)
    # Link pitched nose up (negative rotation about +y in ROS) is a POSITIVE pitch.
    yaw, pitch, _ = g.attitude_of_link(g.rot_y(-0.2))
    assert pitch == pytest.approx(0.2) and yaw == pytest.approx(0.0, abs=1e-12)


def test_barrel_direction_matches_the_attitude():
    for yaw, pitch in [(0, 0), (0.5, 0.1), (-1.0, -0.3)]:
        r_link = g.rot_z(-yaw) @ g.rot_y(-pitch)
        assert np.allclose(g.direction_from_attitude(yaw, pitch), r_link[:, 0], atol=1e-9)


def test_plate_faces_outward_and_object_axes_follow_pnp():
    plates = g.TargetGeometry(count=4, radius_a=0.25, tilt=0.0).plates(3.0, 0.0, 0.3, math.pi)
    front = plates[0]  # body yaw pi: plate 0 faces -x, toward a camera at the origin
    assert np.allclose(front.center, [2.75, 0, 0.3])
    assert np.allclose(front.normal, [-1, 0, 0])
    # Seen from the camera (optical: x right = world -y, y down = world -z): object x right, y down, z in.
    r_cam = g.camera_rotation_in_world(np.eye(3))
    r_obj_in_cam = r_cam.T @ front.rotation
    assert np.allclose(r_obj_in_cam, np.eye(3), atol=1e-9)
    corners = front.corners()
    assert corners[0][1] > corners[3][1]  # first corner is on the camera's left (world +y)
    assert corners[0][2] < corners[1][2]  # and the bottom one (y down)


def test_visibility_follows_the_plate_normal():
    plates = g.TargetGeometry().plates(3.0, 0.0, 0.3, math.pi)
    camera = np.array([0.0, 0.0, 0.48])
    assert [g.visible(p, camera) for p in plates] == [True, False, False, False]


@pytest.mark.parametrize('kind', g.Trajectory.KINDS)
def test_trajectories_start_in_front_and_stay_continuous(kind):
    traj = g.Trajectory(kind, 1.0, 2.0, math.pi / 2, distance=3.0, speed=1.0, amplitude=0.8,
                        frequency=0.5, spin_rate=4.0 if kind == 'spin' else 0.0)
    x, y, _, _ = traj.state(0.0)
    assert (x, y) == pytest.approx((1.0, 5.0))
    previous = traj.state(0.0)
    for i in range(1, 2000):
        state = traj.state(i * 0.005)
        assert math.hypot(state[0] - previous[0], state[1] - previous[1]) < 0.05
        previous = state


def test_ideal_aim_hits_a_static_and_a_moving_plate():
    geometry = g.TargetGeometry(tilt=0.0)
    pivot = np.array([0.0, 0.0, 0.48])
    for velocity in (np.zeros(3), np.array([0.0, 1.5, 0.0])):
        def plates_at(dt, v=velocity):
            return geometry.plates(*(np.array([4.0, 0.0, 0.3]) + v * dt), math.pi)

        yaw, pitch, flight = g.ideal_aim(pivot, lambda dt: plates_at(dt)[0].center, 18.0)
        assert 0.2 < flight < 0.25
        hit = g.projectile_hits(pivot, g.direction_from_attitude(yaw, pitch), 18.0, plates_at)
        assert hit == 0
        # 2 degrees off at 3.75 m is 13 cm sideways: past the edge of a 13.5 cm plate.
        miss = g.direction_from_attitude(yaw + math.radians(2.0), pitch)
        assert g.projectile_hits(pivot, miss, 18.0, plates_at) is None


# ---- fixed-camera detection gate -------------------------------------------------------------------
ARENA = Path(__file__).resolve().parents[2] / 'sentry_sim' / 'worlds' / 'arc_arena.sdf'
PLATE_KEYPOINTS = np.array([[-0.0675, 0.0275, 0.0], [-0.0675, -0.0275, 0.0],
                            [0.0675, -0.0275, 0.0], [0.0675, 0.0275, 0.0]])
INTRINSICS = g.Intrinsics(640, 480, 386.8, 386.8, 320, 240)


def plate_facing(center, yaw_normal):
    """Keypoints and normal of a vertical plate whose face points along yaw_normal (world)."""
    normal = np.array([math.cos(yaw_normal), math.sin(yaw_normal), 0.0])
    z_axis = -normal
    y_axis = np.array([0.0, 0.0, -1.0])
    r = np.column_stack([np.cross(y_axis, z_axis), y_axis, z_axis])
    return (r @ PLATE_KEYPOINTS.T).T + center, normal


def test_intrinsics_match_the_solver_hfov():
    assert math.degrees(INTRINSICS.hfov()) == pytest.approx(79.2, abs=0.01)


@pytest.mark.skipif(not ARENA.is_file(), reason='sentry_sim arena not found')
def test_arena_walls_hide_the_capture_point_from_the_red_zone():
    boxes = g.world_collision_boxes(str(ARENA))
    plate = np.array([-0.212, 0.0, 0.192])
    assert g.segment_blocker(boxes, np.array([-5.2, 0.0, 0.554]), plate) is not None
    assert g.segment_blocker(boxes, np.array([-2.0, 0.0, 0.554]), plate) is None


def test_detection_gate_reasons():
    camera, r_cam = np.array([-2.0, 0.0, 0.554]), g.camera_rotation_in_world(np.eye(3))
    gate = lambda kp, n: g.detection_gate(kp, n, camera, r_cam, INTRINSICS, 8.0, math.radians(75))  # noqa: E731
    assert gate(*plate_facing(np.array([-0.212, 0.0, 0.192]), math.pi)) is None
    assert gate(*plate_facing(np.array([-0.212, 0.0, 0.192]), 0.0)) == 'facing away'
    assert gate(*plate_facing(np.array([-0.212, 2.5, 0.192]), math.pi)) == 'outside the field of view'
    assert gate(*plate_facing(np.array([7.0, 0.0, 0.192]), math.pi)).startswith('range')


@pytest.mark.parametrize('kind', g.Trajectory.KINDS)
def test_speed_scale_keeps_the_shape(kind):
    """Scaling speed, frequency and spin rate by k visits the same states at time t / k."""
    def make(k):
        return g.Trajectory(kind, -2.05, 0.0, 0.0, distance=2.05, speed=1.0 * k, amplitude=0.8,
                            frequency=0.25 * k, spin_rate=6.0 * k)
    full, half = make(1.0), make(0.5)
    for t in np.linspace(0.0, 12.0, 61):
        assert np.allclose(full.state(t), half.state(2.0 * t), atol=1e-9)


def test_keyboard_target_moves_in_its_own_frame_and_stops():
    # Facing -x (towards a red Sentry): "forward" is world -x, "left" is world -y.
    target = g.KeyboardTarget(0.0, 0.0, math.pi)
    target.step(0.0)
    target.command(0.0, 0.5, 0.0, 0.0)
    for k in range(1, 41):
        x, y, yaw = target.step(0.01 * k)
    assert (x, y) == pytest.approx((-0.2, 0.0), abs=1e-9)
    target.command(0.4, 0.0, 0.5, 1.0)
    for k in range(41, 81):
        x, y, yaw = target.step(0.01 * k)
    assert yaw == pytest.approx(math.pi + 0.4)
    assert y < -0.18 and x == pytest.approx(-0.2, abs=0.05)
    # No command for longer than the timeout: the target holds still.
    before = target.step(1.4)
    assert target.step(3.0) == pytest.approx(before)


def test_keyboard_target_stays_inside_the_bounds():
    target = g.KeyboardTarget(0.0, 0.0, 0.0, bounds=(-1.0, 1.0, -0.5, 0.5))
    target.step(0.0)
    for t in np.arange(0.1, 10.0, 0.1):
        target.command(t, 2.0, 2.0, 0.0)
        x, y, _ = target.step(t)
    assert (x, y) == pytest.approx((1.0, 0.5))


def test_field_bounds_are_inside_the_arena_walls():
    root = Path(__file__).resolve().parents[2] / 'sentry_sim' / 'worlds'
    x_min, x_max, y_min, y_max = g.field_bounds(g.world_collision_boxes(str(root / 'arc_arena.sdf')), 0.6)
    # The ARC 2026 field's perimeter walls are 0.169 m thick with inner faces at x = +-6.0, y = +-4.0.
    assert (x_min, x_max, y_min, y_max) == pytest.approx((-5.569, 5.569, -3.569, 3.569))
    assert x_max + math.hypot(0.2, 0.2) < 6.0 and y_max + math.hypot(0.2, 0.2) < 4.0
