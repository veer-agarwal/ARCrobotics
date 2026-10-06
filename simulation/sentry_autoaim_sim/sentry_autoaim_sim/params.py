"""Trajectory parameters shared by aim_target_driver.py and aim_metrics.py, so both nodes compute the
same target motion from the same launch arguments."""
import math

from sentry_autoaim_sim.geometry import TargetGeometry, Trajectory

T0_TOPIC = '/aim_target/t0'

# Per-trajectory defaults for the default scene (camera at x = -2.0, z 0.554, 79.2 deg HFOV; target body
# 0.40 m square): lateral motion within +-1.3 m keeps the plate 0.25 m inside the image at 2 m
# (half-width 2.0 tan 39.6 deg = 1.65 m, minus the plate half-width 0.07 m) and >= 0.5 m from the
# centre block (y <= -2.3); the 0.8 m circle (through the start point, x 0..1.6) stays >= 0.5 m from the
# short walls (x = +-2.41). Frequencies are at target_speed_scale 1.
# autoaim_sim.launch.py applies them to the trajectory it launches; aim_target_driver.py applies them
# again when the trajectory is changed at run time, so both paths use the same numbers.
TRAJECTORY_DEFAULTS = {
    'static': {'amplitude': 0.0, 'frequency': 0.0, 'spin_rate': 0.0},
    'constant': {'amplitude': 1.3, 'frequency': 0.0, 'spin_rate': 0.0},
    'strafe': {'amplitude': 1.3, 'frequency': 0.5, 'spin_rate': 0.0},
    'circle': {'amplitude': 0.8, 'frequency': 0.25, 'spin_rate': 0.0},
    'spin': {'amplitude': 0.0, 'frequency': 0.0, 'spin_rate': 6.0},
    'keyboard': {'amplitude': 0.0, 'frequency': 0.0, 'spin_rate': 0.0},
}


# The motion parameters each trajectory kind uses; the rest of TRAJECTORY_DEFAULTS' row is zero.
SCALED_PARAMS = ('amplitude', 'frequency', 'spin_rate')


def scaled_params_for(kind, current):
    """{amplitude, frequency, spin_rate} for `kind`, given the values a node currently has.

    A kind that does not use one of them gets zero, so nothing survives a mode change that the new mode
    does not ask for: after a spin, `static` must not keep turning because spin_rate is still 6 rad/s.
    A kind that does use one keeps a value that was tuned for the run, and takes TRAJECTORY_DEFAULTS
    when it is still zero, so a run launched as static can be switched to strafe and actually move.
    """
    defaults = TRAJECTORY_DEFAULTS[kind]
    values = {}
    for name in SCALED_PARAMS:
        default = float(defaults[name])
        value = float(current.get(name, 0.0))
        values[name] = 0.0 if default == 0.0 else (value if value != 0.0 else default)
    return values


class TrajectoryClock:
    """Trajectory phase in simulation seconds, with pause and resume.

    A trajectory is a function of the time since the run started, so pausing cannot simply stop the
    clock: the time the run spent paused has to be subtracted for ever after. `paused_total` does that,
    which makes resume continue the trajectory from the phase it was paused at (a strafe picks up mid
    sweep; it does not restart). With no pause the phase is exactly `now - t0`, so an unpaused run
    behaves as it always has.
    """

    def __init__(self):
        self.t0 = None
        self.paused_total = 0.0
        self.last = None
        self.paused = False

    def start(self, now):
        self.t0 = now
        self.last = now

    def restart(self, now):
        """Begin the phase again at `now`, forgetting the time already spent paused. Entering a new
        automatic trajectory uses this, so the trajectory starts at phase 0 from where the target is
        instead of resuming an old phase it never travelled."""
        self.t0 = now
        self.paused_total = 0.0
        self.last = now

    def advance(self, now, paused):
        """Account for `now` and return the trajectory phase, or None before the run starts."""
        if self.t0 is None:
            self.paused = paused
            return None
        if self.last is not None and now > self.last and (paused or self.paused):
            # Count the interval as paused when it was paused at either end, so a pause that starts
            # between two ticks does not leak phase.
            self.paused_total += now - self.last
        self.last = now
        self.paused = paused
        return max(0.0, now - self.t0 - self.paused_total)


def trajectory_from_params(node, kind=None):
    """Build the Trajectory from this node's parameters (shared with the metrics node).

    `kind` overrides the `trajectory` parameter, for a node that builds a trajectory for a mode it is
    about to enter.
    """
    p = {name: node.get_parameter(name).value for name in (
        'trajectory', 'sentry_x', 'sentry_y', 'sentry_yaw', 'bearing_deg', 'distance', 'height',
        'speed', 'amplitude', 'frequency', 'spin_rate', 'offset_x', 'offset_y', 'speed_scale')}
    if kind is not None:
        p['trajectory'] = kind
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
