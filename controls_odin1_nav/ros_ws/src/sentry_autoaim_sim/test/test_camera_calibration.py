"""The rendered camera's calibration cannot drift from its image size.

config/camera.yaml is the one calibration for the auto-aim simulation: the ground-truth detector, the
metrics and the Gazebo camera all read it. These checks are on the generated SDF and the config, so no
Gazebo and no ROS graph are needed; scripts/check_camera_info.py checks the same contract on live
topics.

    python3 -m pytest test/test_camera_calibration.py
"""
import math
import os
import sys
import xml.etree.ElementTree as ET

import pytest

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, PKG)
from sentry_autoaim_sim.camera import load_camera_config          # noqa: E402
from sentry_autoaim_sim.target_model import (CAMERA_OPTICAL_FRAME, camera_sdf)   # noqa: E402

CONFIG = os.path.join(PKG, 'config', 'camera.yaml')
BRIDGE = os.path.join(PKG, 'config', 'camera_bridge.yaml')


@pytest.fixture
def intrinsics():
    values, _, _ = load_camera_config(CONFIG)
    return values


@pytest.fixture
def camera(intrinsics):
    sdf = camera_sdf((-2.0, 0.0, 0.554), 0.0, intrinsics)
    return ET.fromstring(sdf).find('.//sensor')


def text(element, path):
    found = element.find(path)
    assert found is not None, f'{path} missing from the camera SDF'
    return found.text.strip()


def test_image_size_comes_from_the_config(camera, intrinsics):
    assert int(text(camera, 'camera/image/width')) == intrinsics.width
    assert int(text(camera, 'camera/image/height')) == intrinsics.height


def test_lens_intrinsics_come_from_the_config(camera, intrinsics):
    """The K matrix Gazebo publishes is taken from the config, not recomputed from the FOV."""
    lens = 'camera/lens/intrinsics/'
    assert float(text(camera, lens + 'fx')) == pytest.approx(intrinsics.fx)
    assert float(text(camera, lens + 'fy')) == pytest.approx(intrinsics.fy)
    assert float(text(camera, lens + 'cx')) == pytest.approx(intrinsics.cx)
    assert float(text(camera, lens + 'cy')) == pytest.approx(intrinsics.cy)
    assert float(text(camera, lens + 's')) == 0.0


def test_field_of_view_agrees_with_the_intrinsics(camera, intrinsics):
    """horizontal_fov and fx describe the same pinhole camera: 2 atan(width / 2 fx)."""
    hfov = float(text(camera, 'camera/horizontal_fov'))
    assert hfov == pytest.approx(2.0 * math.atan(intrinsics.width / (2.0 * intrinsics.fx)))
    assert hfov == pytest.approx(intrinsics.hfov())
    # Sanity: the configured camera is the solver's 79.2 degree lens.
    assert math.degrees(hfov) == pytest.approx(79.2, abs=0.05)


def test_changing_the_config_changes_the_sdf(intrinsics):
    """A different calibration must move both the image size and the lens, or they could diverge."""
    from sentry_autoaim_sim.geometry import Intrinsics
    other = Intrinsics(1280, 720, 900.0, 900.0, 640.0, 360.0)
    sensor = ET.fromstring(camera_sdf((0, 0, 1), 0.0, other)).find('.//sensor')
    assert int(text(sensor, 'camera/image/width')) == 1280
    assert int(text(sensor, 'camera/image/height')) == 720
    assert float(text(sensor, 'camera/lens/intrinsics/fx')) == pytest.approx(900.0)
    assert float(text(sensor, 'camera/horizontal_fov')) == pytest.approx(2.0 * math.atan(1280 / 1800.0))


def test_messages_carry_the_optical_frame(camera):
    """Image and CameraInfo must be stamped with the frame the detector and TF use."""
    assert text(camera, 'gz_frame_id') == CAMERA_OPTICAL_FRAME


def test_camera_info_is_bridged_next_to_the_image():
    """A rendered image without CameraInfo cannot be calibrated by a consumer; both are bridged."""
    with open(BRIDGE, encoding='utf-8') as f:
        bridge = f.read()
    assert 'sensor_msgs/msg/CameraInfo' in bridge
    assert 'sensor_msgs/msg/Image' in bridge
    gz_image = ET.fromstring(camera_sdf((0, 0, 1), 0.0,
                                        load_camera_config(CONFIG)[0])).find('.//sensor/topic').text
    # gz publishes CameraInfo on <topic with the trailing /image stripped>/camera_info.
    assert gz_image.rsplit('/', 1)[0] + '/camera_info' in bridge


def test_detection_gate_is_configured_next_to_the_lens():
    """The gate the ground-truth detector applies lives in the same file as the lens."""
    _, max_range, max_angle = load_camera_config(CONFIG)
    assert max_range > 0
    assert 0 < max_angle < math.pi / 2
