"""Trajectory parameters shared by aim_target_driver.py and aim_metrics.py, so both nodes compute the
same target motion from the same launch arguments."""
import math

from sentry_autoaim_sim.geometry import TargetGeometry, Trajectory

T0_TOPIC = '/aim_target/t0'


def trajectory_from_params(node):
    """Build the Trajectory from this node's parameters (shared with the metrics node)."""
    p = {name: node.get_parameter(name).value for name in (
        'trajectory', 'sentry_x', 'sentry_y', 'sentry_yaw', 'bearing_deg', 'distance', 'height',
        'speed', 'amplitude', 'frequency', 'spin_rate', 'offset_x', 'offset_y', 'speed_scale')}
    spin_rate = p['spin_rate']
    if p['trajectory'] == 'spin' and spin_rate == 0.0:
        spin_rate = 6.0
    # target_speed_scale: linear speed, angular rate and oscillation frequency together, so every
    # trajectory keeps its shape (path and amplitude) and only runs slower or faster.
    scale = p['speed_scale']
    heading = p['sentry_yaw'] - math.radians(p['bearing_deg'])
    trajectory = Trajectory(p['trajectory'], p['sentry_x'], p['sentry_y'], heading, distance=p['distance'],
                            z=p['height'], speed=p['speed'] * scale, amplitude=p['amplitude'],
                            frequency=p['frequency'] * scale, spin_rate=spin_rate * scale)
    # World offset of the whole trajectory (target_offset_x/y), e.g. to move the target out of view.
    trajectory.center0 = trajectory.center0 + [p['offset_x'], p['offset_y']]
    return trajectory


def declare_trajectory_params(node):
    node.declare_parameter('trajectory', 'static')
    node.declare_parameter('sentry_x', 0.0)
    node.declare_parameter('sentry_y', 0.0)
    node.declare_parameter('sentry_yaw', 0.0)
    node.declare_parameter('bearing_deg', 15.0)
    node.declare_parameter('distance', 3.0)
    node.declare_parameter('height', 0.35)
    node.declare_parameter('speed', 1.0)
    node.declare_parameter('amplitude', 1.0)
    node.declare_parameter('frequency', 0.5)
    node.declare_parameter('spin_rate', 0.0)
    node.declare_parameter('offset_x', 0.0)
    node.declare_parameter('offset_y', 0.0)
    node.declare_parameter('speed_scale', 1.0)


def declare_target_geometry_params(node):
    node.declare_parameter('plate_count', 4)
    node.declare_parameter('radius_a', 0.26)
    node.declare_parameter('radius_b', 0.26)
    node.declare_parameter('height_offset_b', 0.0)
    node.declare_parameter('plate_tilt_deg', 15.0)
    node.declare_parameter('plate_width', 0.135)
    node.declare_parameter('plate_height', 0.055)


def target_geometry_from_params(node):
    p = {name: node.get_parameter(name).value for name in (
        'plate_count', 'radius_a', 'radius_b', 'height_offset_b', 'plate_tilt_deg', 'plate_width',
        'plate_height')}
    return TargetGeometry(count=p['plate_count'], radius_a=p['radius_a'], radius_b=p['radius_b'],
                          height_offset_b=p['height_offset_b'], tilt=math.radians(p['plate_tilt_deg']),
                          width=p['plate_width'], height=p['plate_height'])
