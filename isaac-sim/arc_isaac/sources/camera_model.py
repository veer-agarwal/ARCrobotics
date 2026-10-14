"""Read the Sentry's RGB camera out of the Gazebo robot description.

Pure standard library. No xacro, no ROS, no Isaac Sim.

Source of truth, in controls_odin1_nav (see arc_isaac/paths.py):
    ros_ws/src/sentry_sim/urdf/sentry.urdf.xacro

That file defines the camera Gazebo publishes on /camera/image: three xacro
arguments (camera_hfov, camera_width, camera_height), a 30 Hz update rate, and
the `pitch_to_camera` mount. Its pinhole model is fx = fy = width / (2 tan(
hfov / 2)) with the principal point at the image centre.

This is NOT sentry_autoaim_sim/config/camera.yaml. That file describes the
auto-aim solver's 79.2 degree camera. The robot description says so itself:
its 1.2 rad (68.8 degree) operator camera is separate on purpose and the two
must not be unified until the real Basler calibration is measured. Parity with
the Gazebo /camera/image therefore means this file.
"""
import math
import re

from .. import paths

_ARG = r'<xacro:arg\s+name="{name}"\s+default="([^"]+)"\s*/>'
_MOUNT = re.compile(
    r'<joint\s+name="pitch_to_camera"[^>]*>.*?<origin\s+xyz="([^"]+)"', re.S)
_RATE = re.compile(
    r'<sensor\s+type="camera"[^>]*>.*?<update_rate>([^<]+)</update_rate>', re.S)


def _one(pattern, text, what):
    match = re.search(pattern, text) if isinstance(pattern, str) \
        else pattern.search(text)
    if not match:
        raise ValueError(f'{what} not found in sentry.urdf.xacro')
    return match.group(1)


def load(path=None):
    """The camera as a plain dict: size, field of view, intrinsics, mount."""
    with open(path or paths.source('sentry_urdf'), encoding='utf-8') as handle:
        text = handle.read()
    hfov = float(_one(_ARG.format(name='camera_hfov'), text, 'camera_hfov'))
    width = int(_one(_ARG.format(name='camera_width'), text, 'camera_width'))
    height = int(_one(_ARG.format(name='camera_height'), text, 'camera_height'))
    fx = width / 2.0 / math.tan(hfov / 2.0)
    mount = tuple(float(v) for v in _one(_MOUNT, text, 'pitch_to_camera').split())
    if len(mount) != 3:
        raise ValueError(f'pitch_to_camera origin needs 3 numbers: {mount}')
    return {
        'width': width,
        'height': height,
        'hfov_rad': hfov,
        'fx': fx,
        'fy': fx,
        'cx': width / 2.0,
        'cy': height / 2.0,
        'rate_hz': float(_one(_RATE, text, 'camera update_rate')),
        'mount_xyz': list(mount),
        'parent_link': 'pitch_link',
    }


if __name__ == '__main__':
    camera = load()
    print(f"{camera['width']}x{camera['height']} at {camera['rate_hz']:g} Hz, "
          f"hfov {math.degrees(camera['hfov_rad']):.1f} deg, "
          f"fx {camera['fx']:.1f}, mount {camera['mount_xyz']}")
