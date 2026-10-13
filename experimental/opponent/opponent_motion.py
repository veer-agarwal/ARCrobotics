"""Scripted opponent motion.

The trajectory is NOT implemented here. It is imported from
`sentry_autoaim_sim.geometry.Trajectory`, the same pure-NumPy class the
auto-aim simulation uses, so the Isaac opponent and the Gazebo auto-aim target
sweep identically and the existing unit tests
(`sentry_autoaim_sim/test/test_target_motion.py`) still cover the maths.

`Trajectory` supports 'static', 'constant', 'strafe', 'circle', 'spin' and
'keyboard'. The prototype uses 'strafe': a lateral sinusoid perpendicular to
the line from the Sentry to the opponent, which is the left-right motion the
prototype scope asks for.

The opponent is a kinematic rigid body. This module computes a pose; the
caller writes it. Nothing here touches PhysX.
"""
import math

from sentry_autoaim_sim.geometry import Trajectory

# Trajectory kinds that sweep side to side. 'constant' is a triangle wave at a
# fixed speed; 'strafe' is a sinusoid. Both satisfy "scripted left-right".
LATERAL_KINDS = ('strafe', 'constant')


class ScriptedOpponent:
    """Opponent pose over time, from a geometry.Trajectory.

    sentry_xy   where the Sentry starts; the opponent is placed `distance`
                metres along `heading` from there and faces back at it
    heading     the Sentry's heading, rad
    z           height of the opponent's body origin; its chassis box sits on
                top of this, so 0.0 puts the chassis on the floor
    """

    def __init__(self, sentry_xy, heading=0.0, distance=4.0, z=0.012,
                 kind='strafe', amplitude=1.5, frequency=0.2, speed=1.0,
                 spin_rate=0.0):
        if kind not in Trajectory.KINDS:
            raise ValueError(
                f'kind must be one of {Trajectory.KINDS}, not {kind!r}')
        self.kind = kind
        # Trajectory's own z is the plate centre height for the auto-aim
        # metrics. Here the pose drives a rigid body whose origin is at the
        # floor, so z is carried separately and the trajectory's z is ignored.
        self.z = z
        self.trajectory = Trajectory(
            kind, origin_x=sentry_xy[0], origin_y=sentry_xy[1],
            heading=heading, distance=distance, z=z,
            speed=speed, amplitude=amplitude, frequency=frequency,
            spin_rate=spin_rate)

    @property
    def is_lateral(self):
        return self.kind in LATERAL_KINDS

    def pose(self, t):
        """((x, y, z), yaw) at time t seconds."""
        x, y, _, yaw = self.trajectory.state(t)
        return (x, y, self.z), yaw

    def base_pose(self):
        return self.pose(0.0)

    def describe(self):
        tr = self.trajectory
        if self.kind == 'strafe':
            detail = (f'amplitude {tr.amplitude} m, '
                      f'{tr.frequency} Hz '
                      f'(period {1.0 / tr.frequency:.1f} s)')
        elif self.kind == 'constant':
            detail = (f'amplitude {tr.amplitude} m at {tr.speed} m/s')
        elif self.kind == 'circle':
            detail = f'radius {tr.amplitude} m, {tr.frequency} rev/s'
        elif self.kind == 'spin':
            detail = f'{tr.spin_rate} rad/s'
        else:
            detail = 'stationary'
        (x, y, _), yaw = self.base_pose()
        return (f'{self.kind}: {detail}; starts at '
                f'({x:.2f}, {y:.2f}) facing {math.degrees(yaw):.0f} deg')
