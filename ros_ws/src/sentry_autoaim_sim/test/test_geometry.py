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
