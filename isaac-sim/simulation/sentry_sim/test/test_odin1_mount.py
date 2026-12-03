"""Check the simulated Odin1 against shanghai_sentry.yaml and the Manifold datasheet.

The Sentry model copies the Odin1 mount into urdf/sentry_dims.xacro. The
deployment profile stays the calibration source, so this test fails if the two
drift apart. No ROS or Gazebo needed:

    python3 -m pytest test/test_odin1_mount.py
"""
import math
import os
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import yaml

TEST_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(TEST_DIR))
from check_model import render_urdf  # noqa: E402

REPO_ROOT = TEST_DIR.parents[2]
# The deployment profile is production configuration, so it stays in controls_odin1_nav: ArcSim
# fetches it to deps/, and ./arc test points SENTRY_DEPLOYMENT_PROFILE at it in the container.
PROFILE = Path(os.environ.get(
    'SENTRY_DEPLOYMENT_PROFILE',
    REPO_ROOT / 'deps' / 'controls_odin1_nav' / 'config' / 'deployments' / 'shanghai_sentry.yaml'))

# Manifold Odin1 technical specifications:
# https://manifoldtechltd.github.io/wiki/odin_series/odin1/14.%20Technical%20Specifications_.html
HFOV_DEG = 120.0
VFOV_DEG = 90.0
HORIZONTAL_SAMPLES = 240
VERTICAL_SAMPLES = 180
MAX_RANGE_M = 30.0
MAX_RATE_HZ = 15.0
DEFAULT_RATE_HZ = 10.0

# Odin1 firmware 0.13.1 nominal imu -> lidar extrinsic (vendor default, not per-unit calibration).
VENDOR_IMU_TO_LIDAR_XYZ = (-0.02810, 0.02410, 0.03456)
VENDOR_IMU_TO_LIDAR_RPY = (0.01653, 0.00414, 0.00951)
ODIN1_IMU_RATE_HZ = 400.0     # firmware and robot (controls_odin1_nav docs/bringup/ODIN1.md)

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


def test_imu_to_lidar_is_the_vendor_default_extrinsic(urdf, profile):
    # imu is the odin1_link origin, so odin1_link -> lidar is the imu -> lidar extrinsic.
    frames = profile['frames']
    assert _origin(_joint_to(urdf, frames['imu'])) == ([0.0, 0.0, 0.0], [0.0, 0.0, 0.0])
    xyz, rpy = _origin(_joint_to(urdf, frames['lidar']))
    assert xyz == pytest.approx(VENDOR_IMU_TO_LIDAR_XYZ, abs=1e-9)
    assert rpy == pytest.approx(VENDOR_IMU_TO_LIDAR_RPY, abs=1e-9)


def test_rates_are_the_odin1_defaults(urdf):
    sensors = {s.get('type'): s for g in urdf.findall('gazebo') for s in g.findall('sensor')}
    assert float(sensors['gpu_lidar'].findtext('update_rate')) == DEFAULT_RATE_HZ
    assert float(sensors['imu'].findtext('update_rate')) == ODIN1_IMU_RATE_HZ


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


def test_ideal_range_baseline_changes_only_added_noise():
    default, _ = render_urdf()
    ideal, _ = render_urdf({'odin_range_noise_stddev': '0.0'})
    default_tree, ideal_tree = ET.fromstring(default), ET.fromstring(ideal)
    path = ".//sensor[@type='gpu_lidar']/lidar/noise/stddev"
    assert float(default_tree.find(path).text) == .03
    assert float(ideal_tree.find(path).text) == 0.
    default_tree.find(path).text = ideal_tree.find(path).text
    assert ET.tostring(default_tree) == ET.tostring(ideal_tree)


def test_odin_output_callback_handles_tuple_quaternions():
    """Exercise the actual callback with Humble's tuple return type, without ROS.

    The live emulator previously died on its second moving pose. Include a
    quaternion-sign reversal too: q and -q must describe the same attitude.
    """
    import ast
    import copy
    from types import SimpleNamespace as NS

    def vector():
        return NS(x=0., y=0., z=0.)

    def quaternion():
        return NS(x=0., y=0., z=0., w=1.)

    def odometry():
        return NS(header=NS(stamp=NS(sec=0, nanosec=0), frame_id='odom'),
                  child_frame_id='base_footprint',
                  pose=NS(pose=NS(position=vector(), orientation=quaternion())),
                  twist=NS(twist=NS(linear=vector(), angular=vector())))

    def transform():
        # Like the real TransformStamped, it comes with a header: _transform_from_matrix()
        # stamps and names a fresh one for each TF edge it publishes.
        return NS(header=NS(stamp=None, frame_id=''), child_frame_id='',
                  transform=NS(translation=vector(), rotation=quaternion()))

    def multiply(a, b):
        av, bv = np.asarray(a[:3]), np.asarray(b[:3])
        xyz = a[3]*bv + b[3]*av + np.cross(av, bv)
        return tuple(xyz) + (a[3]*b[3] - np.dot(av, bv),)

    def matrix(q):
        # This regression uses yaw-only poses and an identity mount.
        yaw = 2 * math.atan2(q[2], q[3])
        c, s = math.cos(yaw), math.sin(yaw)
        return np.array([[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]])

    def from_matrix(value):
        yaw = math.atan2(value[1, 0], value[0, 0])
        return np.array([0., 0., math.sin(yaw / 2), math.cos(yaw / 2)])

    source = TEST_DIR.parent / 'scripts' / 'odin_output_emulator.py'
    tree = ast.parse(source.read_text())
    helpers = [n for n in tree.body if isinstance(n, ast.FunctionDef)
               and n.name in ('_pose_matrix', '_transform_from_matrix')]
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'OdinOutput')
    namespace = dict(Node=object, np=np, copy=copy, Time=lambda: None,
                     Odometry=odometry, TransformStamped=transform,
                     quaternion_matrix=matrix, quaternion_from_matrix=from_matrix,
                     quaternion_multiply=multiply)
    exec(compile(ast.Module(body=helpers + [cls], type_ignores=[]), str(source), 'exec'), namespace)
    node = namespace['OdinOutput'].__new__(namespace['OdinOutput'])
    node.model = NS(lookup_transform=lambda *args: transform())
    emitted = []
    node.tf = NS(sendTransform=lambda msg: None)
    node.pubs = [NS(publish=lambda msg: emitted.append(msg))]
    node.previous = None
    node.saved_map = ''
    node.odom_anchor = None
    node.first_stamp = None
    node.localized = True
    node.localization_error = ''
    node.map_from_world = np.eye(4)
    for stamp, x, yaw, sign in ((0, 0., 0., 1), (100000000, .1, .1, 1),
                                (200000000, .1, .1, -1)):
        msg = odometry()
        msg.header.stamp.nanosec = stamp
        msg.pose.pose.position.x = x
        msg.pose.pose.orientation.z = sign * math.sin(yaw/2)
        msg.pose.pose.orientation.w = sign * math.cos(yaw/2)
        node.pose(msg)
    assert len(emitted) == 3
    assert emitted[1].twist.twist.angular.z == pytest.approx(1.)
    assert emitted[1].twist.twist.linear.x == pytest.approx(math.cos(.1))
    assert emitted[2].twist.twist.angular.z == pytest.approx(0., abs=1e-9)
    assert emitted[2].child_frame_id == 'imu'


def test_odin_static_snapshot_survives_late_subscribers():
    """Humble retains just the last static TF message from each publisher."""
    import ast
    from types import SimpleNamespace as NS

    source = TEST_DIR.parent / 'scripts' / 'odin_output_emulator.py'
    cls = next(n for n in ast.parse(source.read_text()).body
               if isinstance(n, ast.ClassDef) and n.name == 'OdinOutput')
    namespace = dict(Node=object)
    exec(compile(ast.Module(body=[cls], type_ignores=[]), str(source), 'exec'), namespace)
    node = namespace['OdinOutput'].__new__(namespace['OdinOutput'])
    identity = NS(child_frame_id='odom', header=NS(frame_id='map'))
    node.static_transforms = {'odom': identity}
    node.model = NS(set_transform_static=lambda *args: None)
    retained = []
    node.static_tf = NS(sendTransform=lambda transforms: retained.__setitem__(slice(None), transforms))
    lidar = NS(child_frame_id='lidar')
    node.static_model(NS(transforms=[lidar, NS(child_frame_id='imu'), NS(child_frame_id='turret_link')]))
    assert {t.child_frame_id for t in retained} == {'odom', 'lidar'}
    updated_lidar = NS(child_frame_id='lidar')
    node.static_model(NS(transforms=[NS(child_frame_id='camera_link'), updated_lidar]))
    assert {t.child_frame_id for t in retained} == {'odom', 'lidar', 'camera_link'}
    assert identity in retained and updated_lidar in retained
    assert next(t for t in retained if t.child_frame_id == 'lidar') is updated_lidar


def test_simulation_costmaps_use_the_simulated_footprint():
    import copy
    import importlib.util
    import json
    from sentry_sim import autonomy

    source = PROFILE.parents[2] / 'ros_ws/src/ultraviolet_odin1_nav/scripts/deployment_profile.py'
    spec = importlib.util.spec_from_file_location('arc_test_deployment', source)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    profile = module.load_deployment_profile(PROFILE)
    before = copy.deepcopy(dict(robot=profile.data['robot'], nav2=profile.data['nav2']))
    original = profile.nav2_overlay()
    overlay = autonomy.simulation_nav_overlay(profile)
    # The profile object itself is left as loaded.
    assert dict(robot=profile.data['robot'], nav2=profile.data['nav2']) == before
    assert profile.nav2_overlay() == original

    # The simulated body is the armor square of sentry_dims.xacro; its corners stay inside.
    xacro = ET.parse(TEST_DIR.parent / 'urdf' / 'sentry_dims.xacro').getroot()
    dims = {p.get('name'): p.get('value') for p in xacro.iter()
            if p.tag.endswith('property')}
    assert float(dims['armor_len']) / 2 == float(dims['armor_wid']) / 2 == autonomy.SIM_FOOTPRINT_HALF_M
    corner = math.hypot(float(dims['armor_len']) / 2, float(dims['armor_wid']) / 2)
    assert autonomy.SIM_FOOTPRINT_RADIUS_M == pytest.approx(corner, abs=0.005)

    profile_radius = max(math.hypot(x, y) for x, y in profile.data['robot']['footprint_m'])
    oversized = profile_radius > autonomy.SIM_FOOTPRINT_RADIUS_M
    for name in ('local_costmap', 'global_costmap'):
        params = overlay[name][name]['ros__parameters']
        radius = max(math.hypot(x, y) for x, y in json.loads(params['footprint']))
        layer = params['inflation_layer']
        assert params['footprint_padding'] == (min(profile.data['robot']['footprint_padding_m'],
                                                   autonomy.SIM_FOOTPRINT_PADDING_M)
                                               if oversized else profile.data['robot']['footprint_padding_m'])
        assert layer['cost_scaling_factor'] == profile.data['nav2']['cost_scaling_factor']
        if oversized:
            assert json.loads(params['footprint']) == autonomy.simulation_footprint()
            assert radius == pytest.approx(autonomy.SIM_FOOTPRINT_RADIUS_M, abs=5e-3)
            assert layer['inflation_radius'] == min(
                profile.data['nav2']['inflation_radius_m'], autonomy.SIM_INFLATION_RADIUS_M)
            # Inflation still reaches past the padded half width, or it would do nothing.
            assert layer['inflation_radius'] > autonomy.SIM_FOOTPRINT_HALF_M + params['footprint_padding']
        else:
            assert overlay == original
    if oversized:
        # Nothing but the footprint, inflation radius and collision zones differs.
        for name in ('local_costmap', 'global_costmap'):
            mine, theirs = (o[name][name]['ros__parameters'] for o in (overlay, original))
            for key in ('footprint', 'footprint_padding'):
                mine[key] = theirs[key]
            mine['inflation_layer']['inflation_radius'] = (
                theirs['inflation_layer']['inflation_radius'])
        for zone in autonomy.COLLISION_ZONES:
            monitor = overlay['collision_monitor']['ros__parameters']
            if zone in monitor:
                points = monitor[zone]['points']
                reference = original['collision_monitor']['ros__parameters'][zone]['points']
                assert max(map(abs, points)) < max(map(abs, reference))
                monitor[zone]['points'] = reference
        assert overlay == original

    # Controls tuning still flows through: scaling as is, inflation up to the sim cap.
    profile.data['nav2']['inflation_radius_m'] = .31
    profile.data['nav2']['cost_scaling_factor'] = 5.0
    changed = autonomy.simulation_nav_overlay(profile)
    for name in ('local_costmap', 'global_costmap'):
        layer = changed[name][name]['ros__parameters']['inflation_layer']
        assert layer == {'inflation_radius': .31, 'cost_scaling_factor': 5.0}
