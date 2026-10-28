"""Robot 2, the four-plate opponent (sentry_autoaim_sim/robot_model.py), and the per-plate model copies
(target_model.prepare_plate_model with an index). No ROS, no Gazebo.

    python3 -m pytest test/test_robot_model.py
"""
import math
import os
import sys
import xml.etree.ElementTree as ET

import numpy as np
import pytest

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, PKG)
from sentry_autoaim_sim import robot_model as rm                        # noqa: E402
from sentry_autoaim_sim import target_model as tm                       # noqa: E402
from sentry_autoaim_sim.geometry import TargetGeometry, rot_x, rot_y, rot_z   # noqa: E402

PLATE_SOURCE = os.path.join(os.path.dirname(PKG), 'sentry_sim', 'models', 'armor_plate')


def _rpy_matrix(roll, pitch, yaw):
    return rot_z(yaw) @ rot_y(pitch) @ rot_x(roll)          # SDF pose convention


def test_single_plate_mount_is_the_target_mount():
    """With one plate and no tilt the robot's layout gives the single-plate target's mount angles."""
    (x, y, z, roll, pitch, yaw), = rm.plate_mounts(count=1, radius=tm.PLATE_FACE_X, tilt=0.0)
    assert (x, y, z) == pytest.approx((tm.PLATE_FACE_X, 0.0, 0.0))
    assert (roll, pitch, yaw) == pytest.approx(tm.MOUNT_RPY)


def test_four_plates_sit_where_cv_expects_them():
    mounts = rm.plate_mounts()
    assert len(mounts) == 4
    for i, (x, y, z, *_rest) in enumerate(mounts):
        assert math.hypot(x, y) == pytest.approx(rm.ARMOR_RADIUS_M)
        assert math.atan2(y, x) == pytest.approx(math.atan2(math.sin(i * math.pi / 2), math.cos(i * math.pi / 2)))
        assert z == pytest.approx(0.0)                      # all four at the plate height
    # Adjacent plates far enough apart for the tracker's 0.35 m association gate.
    a, b = np.array(mounts[0][:3]), np.array(mounts[1][:3])
    assert np.linalg.norm(a - b) > 0.35


def test_mount_frames_reproduce_target_geometry_in_the_world():
    """Forward kinematics of the SDF (body at x0, y0, z with yaw0) give TargetGeometry's plates."""
    x0, y0, z0, yaw0 = 1.5, -0.7, 0.192, 0.4
    expected = TargetGeometry(count=4, radius_a=rm.ARMOR_RADIUS_M, radius_b=rm.ARMOR_RADIUS_M,
                              tilt=rm.PLATE_TILT_RAD).plates(x0, y0, z0, yaw0)
    body = rot_z(yaw0)
    for mount, plate in zip(rm.plate_mounts(), expected):
        x, y, z, roll, pitch, yaw = mount
        center = np.array([x0, y0, z0]) + body @ np.array([x, y, z])
        rotation = body @ _rpy_matrix(roll, pitch, yaw)
        assert center == pytest.approx(plate.center)
        assert rotation == pytest.approx(plate.rotation, abs=1e-9)
        assert -rotation[:, 2] == pytest.approx(plate.normal)     # +z of the plate frame points inward
        assert plate.normal[2] > 0.0                              # leaning back, facing slightly up


def test_robot_sdf_structure():
    root = ET.fromstring(rm.robot_sdf(0.192, 1.0, 2.0, 0.5, color='blue'))
    model = root.find('model')
    assert model.get('name') == rm.ROBOT_NAME
    assert model.findtext('pose').split()[:3] == ['1.0000', '2.0000', '0.1920']
    includes = model.findall('include')
    assert [i.findtext('uri') for i in includes] == [f'model://armor_plate_blue_{i}' for i in range(4)]
    assert len({i.findtext('name') for i in includes}) == 4
    fixed = [j for j in model.findall('joint') if j.get('type') == 'fixed']
    assert [j.findtext('child') for j in fixed] == [f'armor_plate_{i}::plate_link' for i in range(4)]
    # Solid body, gravity off everywhere the model defines links.
    body = [link for link in model.findall('link') if link.get('name') == 'body'][0]
    assert body.find('collision') is not None
    assert body.findtext('pose').split()[-1] == '0.500000'
    assert all(link.findtext('gravity') == 'false' for link in model.findall('link'))
    # Velocity-mode joint controllers with finite effort limits.
    controllers = [p for p in model.findall('plugin') if p.get('name') == 'gz::sim::systems::JointController']
    assert sorted(p.findtext('topic') for p in controllers) == sorted(rm.VEL_TOPICS.values())
    efforts = {j.get('name'): float(j.find('axis/limit/effort').text)
               for j in model.findall('joint') if j.get('type') != 'fixed'}
    assert efforts == {tm.JOINT_NAMES['x']: rm.EFFORT_N, tm.JOINT_NAMES['y']: rm.EFFORT_N,
                       tm.JOINT_NAMES['yaw']: rm.EFFORT_NM}
    publisher = [p for p in model.findall('plugin') if 'JointStatePublisher' in p.get('name')][0]
    assert publisher.findtext('topic') == tm.JOINT_STATE_TOPIC


def test_collision_box_clears_floor_and_leaves_armor_exposed():
    root = ET.fromstring(rm.robot_sdf(0.192))
    collision = root.find('model/link[@name="body"]/collision')
    z = float(collision.findtext('pose').split()[2])
    sx, sy, sz = (float(v) for v in collision.findtext('geometry/box/size').split())
    bottom = 0.192 + z - sz / 2.0
    assert bottom == pytest.approx(rm.COLLISION_BOTTOM_Z)
    assert bottom > 0.012 + 0.007 + 0.01                   # floor top + 7 mm tiles + margin
    assert sx / 2.0 < rm.ARMOR_RADIUS_M - 0.03 and sy / 2.0 < rm.ARMOR_RADIUS_M - 0.03
    assert 0.192 + z + sz / 2.0 > 0.192 + 0.0625           # above the top edge of the plates


def test_default_plate_copy_is_unchanged(tmp_path):
    """The single-plate target keeps its model name, pose topic and tf topic."""
    tm.prepare_plate_model(PLATE_SOURCE, str(tmp_path), 'blue')
    text = (tmp_path / 'armor_plate_blue' / 'model.sdf').read_text()
    assert '<model name="armor_plate_blue">' in text
    assert f'<odom_topic>{tm.PLATE_POSE_TOPIC}</odom_topic>' in text
    assert '<tf_topic>/aim_target/plate_tf</tf_topic>' in text
    assert '<collision' not in text


def test_robot_plate_copies_each_have_their_own_topic(tmp_path):
    rm.prepare_robot_plates(PLATE_SOURCE, str(tmp_path), 'red')
    topics = []
    for index in range(4):
        text = (tmp_path / f'armor_plate_red_{index}' / 'model.sdf').read_text()
        assert f'<model name="armor_plate_red_{index}">' in text
        assert ET.fromstring(text).find('model/link/collision').get('name') == 'target_collision'
        topics.append(ET.fromstring(text).find('model/plugin/odom_topic').text)
        assert f'<tf_topic>/aim_target/plate_{index}/tf</tf_topic>' in text
        config = (tmp_path / f'armor_plate_red_{index}' / 'model.config').read_text()
        assert f'<name>armor_plate_red_{index}</name>' in config
    assert topics == rm.plate_topics()
