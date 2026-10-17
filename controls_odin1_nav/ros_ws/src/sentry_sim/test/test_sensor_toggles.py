"""Disabling a sensor removes it from the robot description, so Gazebo never creates the sensor.

Muting a ROS publisher would still cost the render pass and the physics callback; these checks are on
the rendered URDF, which is what Gazebo is given. They also pin the camera calibration: the intrinsics
in the description are derived from the FOV and the image size, so the K matrix in /camera/camera_info
cannot drift from the rendered image.

Needs the xacro package (no ROS graph, no Gazebo):

    python3 -m pytest test/test_sensor_toggles.py
"""
import math
import os
import sys
import xml.etree.ElementTree as ET

import pytest

TEST_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, TEST_DIR)
from check_model import render_urdf   # noqa: E402


def sensors(mappings):
    """(sensors by type, link names, topic texts) of the rendered URDF.

    Everything is read from the parsed XML: the xacro's comments mention the optional links by name, so
    a substring search over the text would find them even when they are not built.
    """
    xml, _ = render_urdf(mappings)
    root = ET.fromstring(xml)
    found = {}
    for sensor in root.iter('sensor'):
        found.setdefault(sensor.get('type'), []).append(sensor)
    links = {link.get('name') for link in root.iter('link')}
    topics = {element.text.strip() for element in root.iter('topic') if element.text}
    return found, links, topics


def test_default_build_has_the_odin1_sensors_and_no_camera():
    found, links, _ = sensors({})
    assert len(found.get('gpu_lidar', [])) == 1
    assert len(found.get('imu', [])) == 1
    assert found.get('camera', []) == []
    assert 'camera_link' not in links


def test_disabling_the_lidar_removes_the_sensor_not_just_the_topic():
    found, links, topics = sensors({'with_odin1': 'false'})
    assert found.get('gpu_lidar', []) == []
    assert found.get('imu', []) == []
    # No Odin1 links either, so nothing publishes TF for a sensor that is not there.
    assert not {name for name in links if 'odin1' in name or name in ('lidar', 'imu')}
    assert not {topic for topic in topics if topic.startswith('odin1/') or topic.startswith('/odin1')}


def test_enabling_the_camera_adds_one_camera_sensor_and_its_frames():
    found, links, topics = sensors({'with_camera': 'true'})
    assert len(found.get('camera', [])) == 1
    assert {'camera_link', 'camera_optical'} <= links
    assert found['camera'][0].findtext('gz_frame_id').strip() == 'camera_optical'
    assert 'camera/image' in topics


def test_both_sensors_can_be_off_at_once():
    found, links, _ = sensors({'with_odin1': 'false', 'with_camera': 'false'})
    assert all(found.get(kind, []) == [] for kind in ('gpu_lidar', 'imu', 'camera'))
    assert 'camera_link' not in links


@pytest.mark.parametrize('hfov,width,height', [(1.2, 640, 480), (1.3824, 640, 480), (1.0, 1280, 720)])
def test_camera_intrinsics_are_derived_from_the_fov_and_the_image_size(hfov, width, height):
    """fx = width / (2 tan(hfov/2)), fy = fx, principal point at the centre: whatever the arguments are,
    the lens block and the image block describe the same camera."""
    found, _, _ = sensors({'with_camera': 'true', 'camera_hfov': str(hfov),
                           'camera_width': str(width), 'camera_height': str(height)})
    camera = found['camera'][0].find('camera')
    assert float(camera.findtext('horizontal_fov')) == pytest.approx(hfov)
    assert int(camera.findtext('image/width')) == width
    assert int(camera.findtext('image/height')) == height
    expected_fx = width / 2.0 / math.tan(hfov / 2.0)
    lens = camera.find('lens/intrinsics')
    assert float(lens.findtext('fx')) == pytest.approx(expected_fx)
    assert float(lens.findtext('fy')) == pytest.approx(expected_fx)
    assert float(lens.findtext('cx')) == pytest.approx(width / 2.0)
    assert float(lens.findtext('cy')) == pytest.approx(height / 2.0)
    assert float(lens.findtext('s')) == 0.0


def test_camera_defaults_are_unchanged():
    """The operator view keeps the calibration it has always had: 1.2 rad at 640 x 480."""
    found, _, _ = sensors({'with_camera': 'true'})
    camera = found['camera'][0].find('camera')
    assert float(camera.findtext('horizontal_fov')) == pytest.approx(1.2)
    assert (int(camera.findtext('image/width')), int(camera.findtext('image/height'))) == (640, 480)
