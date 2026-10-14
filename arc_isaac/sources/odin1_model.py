"""Read the simulated Odin1 out of the Gazebo robot description.

Pure standard library. No xacro, no ROS, no Isaac Sim.

Sources of truth, in controls_odin1_nav (see arc_isaac/paths.py):
    ros_ws/src/sentry_sim/urdf/odin1.urdf.xacro    sensor body, lidar and IMU
    ros_ws/src/sentry_sim/urdf/sentry_dims.xacro   mount and adapter bracket

The lidar and IMU specifications are the default parameters of the `odin1`
macro. `sentry.urdf.xacro` instantiates the macro with only `parent`, `xyz`
and `rpy`, so the defaults are what Gazebo simulates.

The mount is `odin1_*` in sentry_dims.xacro, which copies `odin1.body_to_imu`
from `config/deployments/shanghai_sentry.yaml`. `test_odin1_mount.py` in
controls_odin1_nav keeps those two equal; `tests/unit/test_odin1.py` here
checks the same thing against what this reader returns.

The ray grid built from these numbers is in arc_isaac/sensors/odin1_grid.py.
"""
import re

from .. import paths
from . import sentry_dims

_MACRO = re.compile(r'<xacro:macro\s+name="odin1"\s+params="([^"]*)"', re.S)
_PARAM = re.compile(r"(\w+):=('[^']*'|\S+)")
_BODY_BOX = re.compile(
    r'<link\s+name="\$\{name\}_link">.*?<collision>\s*<geometry>\s*'
    r'<box\s+size="([^"]+)"', re.S)
_BODY_MASS = re.compile(
    r'<link\s+name="\$\{name\}_link">.*?<mass\s+value="([^"]+)"', re.S)
_BODY_INERTIA = re.compile(
    r'<link\s+name="\$\{name\}_link">.*?<inertia\s+ixx="([^"]+)"\s+ixy="[^"]*"'
    r'\s+ixz="[^"]*"\s+iyy="([^"]+)"\s+iyz="[^"]*"\s+izz="([^"]+)"', re.S)

# Macro parameters this reader requires. A rename in odin1.urdf.xacro fails
# here instead of producing a sensor with a silently wrong value.
REQUIRED = (
    'name', 'lidar_frame', 'imu_frame',
    'hfov_deg', 'vfov_deg', 'ang_res_deg', 'min_range', 'max_range',
    'update_rate', 'range_noise_stddev',
    'imu_rate', 'gyro_noise', 'gyro_bias', 'accel_noise', 'accel_bias',
    'lidar_xyz', 'lidar_rpy',
)
_TEXT = ('name', 'lidar_frame', 'imu_frame')
_VECTORS = ('lidar_xyz', 'lidar_rpy')


def _one(pattern, text, what):
    match = pattern.search(text)
    if not match:
        raise ValueError(f'{what} not found in odin1.urdf.xacro')
    return match


def _macro_defaults(text):
    params = dict(_PARAM.findall(_one(_MACRO, text, 'the odin1 macro').group(1)))
    missing = [k for k in REQUIRED if k not in params]
    if missing:
        raise ValueError(f'odin1 macro is missing {missing}')
    out = {}
    for key in REQUIRED:
        value = params[key].strip("'")
        if key in _TEXT:
            out[key] = value
        elif key in _VECTORS:
            out[key] = [float(v) for v in value.split()]
        else:
            out[key] = float(value)
    return out


def load(path=None, dims_path=None):
    """The Odin1 as a plain dict: body, mount, adapter, lidar and IMU."""
    with open(path or paths.source('odin1_xacro'), encoding='utf-8') as handle:
        text = handle.read()
    p = _macro_defaults(text)
    d = sentry_dims.load(dims_path)

    box = [float(v) for v in _one(_BODY_BOX, text, 'odin1 body box').group(1).split()]
    inertia = [float(v) for v in _one(_BODY_INERTIA, text, 'odin1 inertia').groups()]
    horizontal = int(p['hfov_deg'] / p['ang_res_deg'])
    vertical = int(p['vfov_deg'] / p['ang_res_deg'])
    return {
        'link': f"{p['name']}_link",
        'body': {
            'size': box,
            'mass': float(_one(_BODY_MASS, text, 'odin1 mass').group(1)),
            'diagonal_inertia': inertia,
        },
        # sentry.urdf.xacro: <xacro:odin1 parent="turret_link" xyz=odin1_x.. rpy=odin1_roll..>
        'mount': {
            'parent': 'turret_link',
            'xyz': [d['odin1_x'], d['odin1_y'], d['odin1_z']],
            'rpy': [d['odin1_roll'], d['odin1_pitch'], d['odin1_yaw']],
        },
        # The adapter bracket is a collision box on turret_link in the URDF.
        'adapter': {
            'min': [d['adapter_x_min'], d['adapter_y_min'], d['adapter_z_min']],
            'max': [d['adapter_x_max'], d['adapter_y_max'], d['adapter_z_max']],
        },
        'lidar': {
            'frame': p['lidar_frame'],
            'xyz': p['lidar_xyz'],
            'rpy': p['lidar_rpy'],
            'horizontal_fov_deg': p['hfov_deg'],
            'vertical_fov_deg': p['vfov_deg'],
            'angular_resolution_deg': p['ang_res_deg'],
            'horizontal_samples': horizontal,
            'vertical_samples': vertical,
            'min_range_m': p['min_range'],
            'max_range_m': p['max_range'],
            'rate_hz': p['update_rate'],
            'range_noise_stddev_m': p['range_noise_stddev'],
        },
        # The IMU frame is the odin1_link origin: identity joint in the macro.
        'imu': {
            'frame': p['imu_frame'],
            'rate_hz': p['imu_rate'],
            'gyro_noise_stddev': p['gyro_noise'],
            'gyro_bias_stddev': p['gyro_bias'],
            'accel_noise_stddev': p['accel_noise'],
            'accel_bias_stddev': p['accel_bias'],
        },
    }


if __name__ == '__main__':
    odin1 = load()
    lidar, imu = odin1['lidar'], odin1['imu']
    print(f"{odin1['link']} on {odin1['mount']['parent']} at {odin1['mount']['xyz']} "
          f"rpy {odin1['mount']['rpy']}")
    print(f"lidar {lidar['horizontal_samples']}x{lidar['vertical_samples']} over "
          f"{lidar['horizontal_fov_deg']:g}x{lidar['vertical_fov_deg']:g} deg at "
          f"{lidar['rate_hz']:g} Hz, {lidar['min_range_m']}-{lidar['max_range_m']} m, "
          f"sigma {lidar['range_noise_stddev_m']} m")
    print(f"imu {imu['rate_hz']:g} Hz, gyro {imu['gyro_noise_stddev']}/{imu['gyro_bias_stddev']}, "
          f"accel {imu['accel_noise_stddev']}/{imu['accel_bias_stddev']}")
