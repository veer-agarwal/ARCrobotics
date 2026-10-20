"""Check the simulated Odin1 against shanghai_sentry.yaml and the Manifold datasheet.

The Sentry model copies the Odin1 mount into urdf/sentry_dims.xacro. The
deployment profile stays the calibration source, so this test fails if the two
drift apart. No ROS or Gazebo needed:

    python3 -m pytest test/test_odin1_mount.py
"""
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import yaml

TEST_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(TEST_DIR))
from check_model import render_urdf  # noqa: E402

REPO_ROOT = TEST_DIR.parents[3]
PROFILE = REPO_ROOT / 'config' / 'deployments' / 'shanghai_sentry.yaml'

# Manifold Odin1 technical specifications:
# https://manifoldtechltd.github.io/wiki/odin_series/odin1/14.%20Technical%20Specifications_.html
HFOV_DEG = 120.0
VFOV_DEG = 90.0
HORIZONTAL_SAMPLES = 240
VERTICAL_SAMPLES = 180
MAX_RANGE_M = 30.0
MAX_RATE_HZ = 15.0
DEFAULT_RATE_HZ = 10.0

MOUNT_TOLERANCE_M = 1.0e-3
MOUNT_TOLERANCE_RAD = 1.0e-3


def quaternion_to_rpy(quaternion_xyzw):
    """Convert an XYZW quaternion to URDF fixed-axis roll, pitch, and yaw."""
    x, y, z, w = (float(value) for value in quaternion_xyzw)
    length = math.sqrt(x * x + y * y + z * z + w * w)
    if length < 1.0e-12:
        raise ValueError('a quaternion must have nonzero length')
    x, y, z, w = x / length, y / length, z / length, w / length
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return roll, pitch, yaw


def _rpy_matrix(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def _quaternion_matrix(x, y, z, w):
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


@pytest.fixture(scope='module')
def profile():
    with PROFILE.open(encoding='utf-8') as stream:
        return yaml.safe_load(stream)


@pytest.fixture(scope='module')
def urdf():
    pytest.importorskip('xacro')
    xml, _ = render_urdf()
    return ET.fromstring(xml)


def _joint_to(urdf, child):
    joints = [j for j in urdf.findall('joint') if j.find('child').get('link') == child]
    assert len(joints) == 1, f'expected one joint to {child}, found {len(joints)}'
    return joints[0]


def _origin(joint):
    origin = joint.find('origin')
    xyz = [float(v) for v in (origin.get('xyz') or '0 0 0').split()]
    rpy = [float(v) for v in (origin.get('rpy') or '0 0 0').split()]
    return xyz, rpy


def _ancestors(urdf, link):
    parents = {j.find('child').get('link'): j.find('parent').get('link')
               for j in urdf.findall('joint')}
    chain = []
    while link in parents:
        link = parents[link]
        chain.append(link)
    return chain


@pytest.mark.parametrize(
    'quaternion',
    [
        (0.0, 0.0, 0.0, 1.0),
        (0.0, 0.0, math.sin(math.pi / 4), math.cos(math.pi / 4)),
        (-0.01617427, -0.00475377, 0.01109207, 0.99979636),
        (0.730084, 0.031323, -0.033541, 0.681814),
    ],
)
def test_rpy_reproduces_the_quaternion_rotation(quaternion):
    length = math.sqrt(sum(value * value for value in quaternion))
    expected = _quaternion_matrix(*(value / length for value in quaternion))
    actual = _rpy_matrix(*quaternion_to_rpy(quaternion))
    np.testing.assert_allclose(actual, expected, atol=1e-9)


def test_odin1_mount_matches_the_deployment_profile(urdf, profile):
    frames = profile['frames']
    body_to_imu = profile['odin1']['body_to_imu']
    joint = _joint_to(urdf, 'odin1_link')
    assert joint.find('parent').get('link') == frames['rigid_body']
    assert joint.get('type') == 'fixed'
    xyz, rpy = _origin(joint)
    assert xyz == pytest.approx(body_to_imu['translation_m'], abs=MOUNT_TOLERANCE_M)
    expected_rpy = quaternion_to_rpy(body_to_imu['quaternion_xyzw'])
    assert rpy == pytest.approx(expected_rpy, abs=MOUNT_TOLERANCE_RAD)


def test_imu_and_lidar_frames_match_the_profile(urdf, profile):
    frames = profile['frames']
    for frame in (frames['imu'], frames['lidar']):
        joint = _joint_to(urdf, frame)
        assert joint.find('parent').get('link') == 'odin1_link'
        assert joint.get('type') == 'fixed'
        xyz, rpy = _origin(joint)
        # body_to_imu is the IMU pose, so odin1_link must be the IMU origin.
        if frame == frames['imu']:
            assert xyz == pytest.approx([0.0, 0.0, 0.0])
            assert rpy == pytest.approx([0.0, 0.0, 0.0])


def test_odin1_rides_the_yaw_turret_not_the_pitch_stage(urdf, profile):
    chain = _ancestors(urdf, profile['frames']['lidar'])
    assert profile['frames']['rigid_body'] in chain
    assert 'pitch_link' not in chain


def test_lidar_matches_the_odin1_datasheet(urdf, profile):
    lidar_frame = profile['frames']['lidar']
    sensors = [
        s for g in urdf.findall('gazebo') for s in g.findall('sensor')
        if s.get('type') == 'gpu_lidar'
    ]
    assert len(sensors) == 1
    sensor = sensors[0]
    reference = [g.get('reference') for g in urdf.findall('gazebo') if sensor in list(g)]
    assert reference == [lidar_frame]
    assert sensor.findtext('gz_frame_id').strip() == lidar_frame

    rate = float(sensor.findtext('update_rate'))
    assert DEFAULT_RATE_HZ <= rate <= MAX_RATE_HZ

    horizontal = sensor.find('lidar/scan/horizontal')
    vertical = sensor.find('lidar/scan/vertical')
    assert int(float(horizontal.findtext('samples'))) == HORIZONTAL_SAMPLES
    assert int(float(vertical.findtext('samples'))) == VERTICAL_SAMPLES
    half_h = math.radians(HFOV_DEG / 2.0)
    half_v = math.radians(VFOV_DEG / 2.0)
    assert float(horizontal.findtext('min_angle')) == pytest.approx(-half_h)
    assert float(horizontal.findtext('max_angle')) == pytest.approx(half_h)
    assert float(vertical.findtext('min_angle')) == pytest.approx(-half_v)
    assert float(vertical.findtext('max_angle')) == pytest.approx(half_v)

    minimum_range = profile['odin1']['minimum_range_m']
    assert float(sensor.findtext('lidar/range/min')) == pytest.approx(minimum_range)
    assert float(sensor.findtext('lidar/range/max')) == pytest.approx(MAX_RANGE_M)
