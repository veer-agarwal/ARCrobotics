"""Drive the Sentry chassis from a (vx, vy, yaw_rate) command.

The kinematics are NOT implemented here. They are imported from
`sentry_sim.swerve_kinematics`, the same pure-Python module
`scripts/swerve_controller.py` and `scripts/wheel_odometry.py` use in Gazebo.
This file only maps that module's output onto PhysX joint drives.

What the Gazebo stack does, and what this mirrors:

    cmd_vel -> swerve_controller.py -> per-module (steer angle, wheel rate)
            -> gz JointController in velocity mode

    cmd_vel -> this file            -> per-module (steer angle, wheel rate)
            -> PhysX angular velocity drive targets

The steer joints take a velocity drive, not a position drive, because that is
what the Gazebo model does: the angle loop is a proportional controller in
software so both simulators share one tuning. `steer_kp`, the rate cap and the
acceleration cap all come from `SWERVE_PARAMS` in
`sentry_sim/launch/sim.launch.py`, quoted in `DEFAULTS` below.
"""
import math

from sentry_sim.swerve_kinematics import (MODULES, module_positions,
                                          module_targets, wrap)

# From SWERVE_PARAMS in sentry_sim/launch/sim.launch.py. Kept as a literal
# because that dict lives inside a ROS launch file, which cannot be imported
# without `launch`. Geometry and limits come from sentry_dims.xacro instead,
# via arc_isaac.sources.sentry_dims, so only the controller gains are duplicated.
DEFAULTS = {
    'steer_kp': 10.0,
    'steer_tolerance': 0.35,   # rad; above this the wheel is not driven
    'wheel_deadband': 0.3,     # rad/s; below this the wheel is held still
}


class SwerveChassis:
    """Turn body velocity commands into swerve joint drive targets.

    dims    the dict from arc_isaac.sources.sentry_dims
    """

    def __init__(self, dims, steer_kp=None, steer_tolerance=None,
                 wheel_deadband=None):
        self.radius = dims['wheel_radius']
        self.positions = module_positions(dims['wheel_x'], dims['wheel_y'])
        self.max_speed = dims['max_speed']
        self.max_yaw_rate = dims['max_yaw_rate']
        self.steer_max_rate = dims['steer_max_rate']
        self.wheel_max_rate = dims['wheel_max_rate']
        self.steer_kp = steer_kp or DEFAULTS['steer_kp']
        self.steer_tolerance = (steer_tolerance
                                or DEFAULTS['steer_tolerance'])
        self.wheel_deadband = wheel_deadband or DEFAULTS['wheel_deadband']
        # Last commanded steer angle per module. When a module's ground speed
        # is zero the kinematics return angle 0; holding the previous angle
        # instead stops the wheels snapping straight every time the robot
        # stops, which is what swerve_controller.py does.
        self._held_angle = {m: 0.0 for m in MODULES}

    def clamp_command(self, vx, vy, yaw_rate):
        """Apply the CONTRACT.md speed limits from sentry_dims.xacro."""
        speed = math.hypot(vx, vy)
        if speed > self.max_speed:
            scale = self.max_speed / speed
            vx, vy = vx * scale, vy * scale
        yaw_rate = max(-self.max_yaw_rate,
                       min(self.max_yaw_rate, yaw_rate))
        return vx, vy, yaw_rate

    def targets(self, vx, vy, yaw_rate, steer_angles):
        """Drive targets for one step.

        vx, vy        body linear velocity, m/s
        yaw_rate      body yaw rate, rad/s
        steer_angles  {module: measured steer angle, rad}

        Returns ({module: steer rate rad/s}, {module: wheel rate rad/s}).
        """
        vx, vy, yaw_rate = self.clamp_command(vx, vy, yaw_rate)
        raw = module_targets(vx, vy, yaw_rate, self.positions, self.radius)

        steer_rates, wheel_rates = {}, {}
        for module in MODULES:
            angle, wheel = raw[module]
            if abs(wheel) < 1e-9:
                # Module is not asked to move: hold the last angle.
                angle = self._held_angle[module]
            else:
                # Reversing the wheel is cheaper than steering more than 90
                # degrees, so flip if that is the shorter move.
                error = wrap(angle - steer_angles[module])
                if abs(error) > math.pi / 2.0:
                    angle = wrap(angle + math.pi)
                    wheel = -wheel
                self._held_angle[module] = angle

            error = wrap(angle - steer_angles[module])
            rate = max(-self.steer_max_rate,
                       min(self.steer_max_rate, self.steer_kp * error))
            steer_rates[module] = rate

            # Do not drive the wheel until the module points close enough to
            # its target, or the robot crabs sideways while re-steering.
            if abs(error) > self.steer_tolerance:
                wheel = 0.0
            elif abs(wheel) < self.wheel_deadband:
                wheel = 0.0
            wheel_rates[module] = max(-self.wheel_max_rate,
                                      min(self.wheel_max_rate, wheel))

        return steer_rates, wheel_rates
