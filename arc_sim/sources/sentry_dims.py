"""Read the Sentry dimensions out of the Gazebo xacro.

Pure standard library: no xacro, no ROS, no simulator. It exists so a
non-Gazebo backend can build the Sentry from the same numbers Gazebo uses.

Source of truth, in the pinned controls_odin1_nav (deps/controls_odin1_nav):
    ros_ws/src/sentry_sim/urdf/sentry_dims.xacro

That file is the team's measured Onshape geometry plus the RoboMaster motor
datasheet limits. Its own header says "Edit numbers here, not in
sentry.urdf.xacro", so it is the one place both simulators read.

Every property in that file is a plain numeric literal, so a regex is enough
and the full xacro expression evaluator is not needed. `load()` raises if a
value is not numeric, which is the signal that the file gained an expression
and this reader must grow.
"""
import math
import re

from .. import paths

DEP = 'controls_odin1_nav'

_PROPERTY = re.compile(
    r'<xacro:property\s+name="([^"]+)"\s+value="([^"]*)"\s*/>')

# Properties a backend needs to build the Sentry. Reading them through one list means a
# rename in sentry_dims.xacro fails here instead of silently producing a
# robot with a zero-size link.
REQUIRED = (
    'chassis_len', 'chassis_wid', 'chassis_z_bot', 'chassis_z_top',
    'armor_len', 'armor_wid', 'armor_z_bot', 'armor_z_top',
    'wheel_radius', 'wheel_width', 'wheel_x', 'wheel_y',
    'chassis_mass', 'chassis_com_z',
    'wheel_mass', 'steer_mass', 'wheel_mu',
    'wheel_torque', 'wheel_max_rate',
    'steer_torque', 'steer_max_rate',
    'ring_radius', 'ring_z_bot', 'ring_z_top',
    'post_x_min', 'post_x_max', 'post_y', 'post_thick',
    'post_z_bot', 'post_z_top',
    'topplate_x_min', 'topplate_x_max', 'topplate_z_bot', 'topplate_z_top',
    'locbr_x_min', 'locbr_x_max', 'locbr_y_min', 'locbr_y_max',
    'locbr_z_bot', 'locbr_z_top',
    'turret_mass', 'turret_com_z',
    'pitch_x', 'pitch_z', 'pitch_min_deg', 'pitch_max_deg',
    'pitchbody_x_min', 'pitchbody_x_max', 'pitchbody_y',
    'pitchbody_z_min', 'pitchbody_z_max', 'pitch_mass', 'pitch_effort',
    'max_speed', 'max_yaw_rate', 'max_accel',
)


def default_dims_path():
    return paths.dep_file(DEP, 'ros_ws', 'src', 'sentry_sim', 'urdf', 'sentry_dims.xacro')


def load(path=None):
    """{name: float} for every property in sentry_dims.xacro."""
    path = path or default_dims_path()
    with open(path, encoding='utf-8') as f:
        text = f.read()
    dims = {}
    for name, value in _PROPERTY.findall(text):
        try:
            dims[name] = float(value)
        except ValueError:
            raise ValueError(
                f'{name} in {path} is {value!r}, not a number. This reader '
                'handles numeric literals only; add an evaluator if the '
                'xacro gained an expression.') from None
    missing = [k for k in REQUIRED if k not in dims]
    if missing:
        raise ValueError(f'{path} is missing {missing}')
    return dims


def derived(dims):
    """Values sentry.urdf.xacro computes from the raw properties.

    Kept here so another backend's model and the Gazebo model agree by
    construction rather than by a copied constant.
    """
    body_mass = dims['chassis_mass'] + dims['turret_mass']
    body_com_z = (dims['chassis_mass'] * dims['chassis_com_z']
                  + dims['turret_mass'] * dims['turret_com_z']) / body_mass
    return {
        # turret_link is one rigid body: chassis block, yaw ring, turret frame.
        'body_mass': body_mass,
        'body_com_z': body_com_z,
        # URDF/ROS convention: positive pitch is nose DOWN, so the joint limits
        # are the negated degree limits. See sentry.urdf.xacro pitch_joint.
        'pitch_lower': -math.radians(dims['pitch_max_deg']),
        'pitch_upper': -math.radians(dims['pitch_min_deg']),
        # Swerve module centres, body frame.
        'module_positions': {
            'fl': (dims['wheel_x'], dims['wheel_y']),
            'fr': (dims['wheel_x'], -dims['wheel_y']),
            'rl': (-dims['wheel_x'], dims['wheel_y']),
            'rr': (-dims['wheel_x'], -dims['wheel_y']),
        },
    }


if __name__ == '__main__':
    d = load()
    e = derived(d)
    print(f'{len(d)} properties from {default_dims_path()}')
    for k in ('chassis_len', 'armor_len', 'wheel_radius', 'wheel_x',
              'pitch_z', 'max_speed', 'wheel_max_rate'):
        print(f'  {k:16} {d[k]}')
    print('derived:')
    print(f"  body_mass        {e['body_mass']}")
    print(f"  body_com_z       {e['body_com_z']:.6f}")
    print(f"  pitch limits     [{e['pitch_lower']:.5f}, {e['pitch_upper']:.5f}] rad")
    print(f"  modules          {e['module_positions']}")
