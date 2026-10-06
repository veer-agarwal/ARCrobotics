#!/usr/bin/env python3
"""Move the simulated target robot along a trajectory (sentry_autoaim_sim.geometry.Trajectory).

Publishes the target joint commands at `rate` Hz in simulation time and, once, the run start time on
/aim_target/t0 (latched). Before t0 the target holds its start state; the ground-truth detector stays
silent until t0, so every run starts from the same un-aimed gimbal.

This node is the only publisher of the target joint commands, in every mode, so automatic motion and
manual driving can never fight over the target: both arrive here.

Parameters (set by autoaim_sim.launch.py; `trajectory` and `paused` can also be changed while the
simulation runs, which is what scripts/autoaim_control.py does):
  trajectory  static | constant | strafe | circle | spin | keyboard
              keyboard: the target follows geometry_msgs/Twist commands on /aim_target/cmd_vel (body
              frame: x where the plate faces, y left, z counter-clockwise), stopping
              keyboard_timeout_s after the last one and staying inside keyboard_bounds
              [x_min, x_max, y_min, y_max] (world; empty = unbounded). run-autoaim.sh drive-target.
              Changing it at run time puts the target back at its base pose first
              (target_motion.TargetMotion): it stops, returns to the pose and heading it spawned at,
              and the chosen mode starts there at phase 0 once it has had time to travel home. Nothing
              from the mode before survives: no position, no accumulated yaw from a spin, no phase and
              no manual velocity. Asking for the mode that is already running does the same, so a mode
              key always re-arms the demo. The base pose is Trajectory.state(0.0) for this node's
              parameters, which is what the launch spawned the model with. An amplitude, frequency or spin rate still at zero takes the new
              kind's default from params.TRAJECTORY_DEFAULTS, so a run launched as static can be
              switched to strafe and actually move.
  paused      true: the target holds its pose. The trajectory phase stops with it, so resuming
              continues the same sweep instead of restarting it (params.TrajectoryClock). In keyboard
              mode a pause ignores the commands that arrive while it lasts. Switching to keyboard
              clears it, so manual driving is never handed a frozen target.

Service:
  ~/reset_target (std_srvs/Trigger)  put the target back at the pose it spawned at, with no velocity
              and the trajectory phase restarted. The mode is kept and the Sentry is not touched. It
              moves nothing else: no model is respawned and the Gazebo world is not reset.
  sentry_x, sentry_y, sentry_yaw   sentry spawn pose (world); the target starts `distance` m away at
              `bearing_deg` to the right of the sentry heading (positive = right, like gimbal yaw)
  distance, height, speed, amplitude, frequency, spin_rate   see Trajectory
  start_delay_s  simulation seconds before the target starts moving (default 3)
"""
import importlib.util
import os
import sys

# colcon --symlink-install links each file that existed at build time, so a module added since the last
# build is missing from the installed package. Fall back to the source tree instead of failing to start.
if importlib.util.find_spec('sentry_autoaim_sim') is None or \
        importlib.util.find_spec('sentry_autoaim_sim.target_motion') is None:
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.realpath(__file__))))

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float64

from rcl_interfaces.msg import SetParametersResult
from std_srvs.srv import Trigger

from sentry_autoaim_sim.geometry import KeyboardTarget
from sentry_autoaim_sim.params import (declare_trajectory_params, scaled_params_for, SCALED_PARAMS,
                                       T0_TOPIC, TRAJECTORY_DEFAULTS, trajectory_from_params)
from sentry_autoaim_sim.target_model import JOINT_TOPICS
from sentry_autoaim_sim.target_motion import TargetMotion

KEYBOARD_TOPIC = '/aim_target/cmd_vel'
RESET_SERVICE = 'reset_target'


class AimTargetDriver(Node):
    def __init__(self):
        super().__init__('aim_target_driver')
        declare_trajectory_params(self)
        self.declare_parameter('rate', 100.0)
        self.declare_parameter('start_delay_s', 3.0)
        self.declare_parameter('keyboard_bounds', [0.0])   # [0.0]: unset (an empty list has no type)
        self.declare_parameter('keyboard_timeout_s', 0.5)
        self.declare_parameter('paused', False)
        trajectory = trajectory_from_params(self)
        # The manual integrator exists in every mode, so a run can be handed over to manual driving
        # without restarting: TargetMotion reads it only while the mode is 'keyboard'.
        bounds = list(self.get_parameter('keyboard_bounds').value)
        self.bounds = bounds if len(bounds) == 4 else None
        x, y, _, yaw = trajectory.state(0.0)
        keyboard = KeyboardTarget(x, y, yaw, self.bounds,
                                  self.get_parameter('keyboard_timeout_s').value)
        self.motion = TargetMotion(
            trajectory, keyboard, rebuild=self.trajectory_for,
            sentry_position=(self.get_parameter('sentry_x').value,
                             self.get_parameter('sentry_y').value))
        self.create_subscription(Twist, KEYBOARD_TOPIC, self.on_keyboard, 10)
        self.create_service(Trigger, '~/' + RESET_SERVICE, self.on_reset)
        self.start_delay = self.get_parameter('start_delay_s').value
        self.pubs = {axis: self.create_publisher(Float64, topic, 10) for axis, topic in JOINT_TOPICS.items()}
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.t0_pub = self.create_publisher(Float64, T0_TOPIC, latched)
        self.first_time = None
        self.t0 = None
        self.requested_kind = None      # set by the parameter callback, applied in the next tick
        self.pending_reset = False      # set by the service, applied in the next tick
        self.add_on_set_parameters_callback(self.on_set_parameters)
        self.create_timer(1.0 / self.get_parameter('rate').value, self.tick)
        self.get_logger().info(
            f'trajectory={self.motion.kind} start=({x:.2f}, {y:.2f}) '
            f'spin_rate={trajectory.spin_rate:.2f} rad/s; manual Twist on {KEYBOARD_TOPIC}, '
            f'bounds {self.bounds}; reset service ~/{RESET_SERVICE}')

    def trajectory_for(self, kind):
        """A Trajectory for `kind` from this node's parameters. TargetMotion re-anchors it at the
        target's current pose, so the pose this is built around is irrelevant."""
        return trajectory_from_params(self, kind=kind)

    # ---- run-time mode changes ---------------------------------------------------------------------
    def on_set_parameters(self, parameters):
        """Accept a new trajectory or pause state. The new value is only in the parameter store after
        this returns, so the kind is remembered and rebuilt in the next tick."""
        for parameter in parameters:
            if parameter.name == 'trajectory':
                if parameter.value not in TRAJECTORY_DEFAULTS:
                    return SetParametersResult(
                        successful=False,
                        reason='trajectory must be one of ' + ', '.join(TRAJECTORY_DEFAULTS))
                self.requested_kind = parameter.value
        return SetParametersResult(successful=True)

    def apply_requested_kind(self, now):
        """Enter the mode that was asked for, from the base pose.

        Asking for the mode that is already running is not a no-op: setting the `trajectory` parameter
        is how a mode key arrives, and a mode key means "start this from the beginning".
        """
        kind, self.requested_kind = self.requested_kind, None
        # The new kind's motion parameters: it keeps what it uses and zeroes what it does not, so no
        # spin rate or amplitude from the mode before survives into this one.
        current = {name: self.get_parameter(name).value for name in SCALED_PARAMS}
        values = scaled_params_for(kind, current)
        changed = []
        for name, value in values.items():
            if value != current[name]:
                self.set_parameters([Parameter(name, Parameter.Type.DOUBLE, value)])
                changed.append(f'{name}={value:g}')
        settle = self.motion.settle_time(self.motion.pose)
        self.motion.set_mode(kind, now)
        # Choosing a mode is never frozen: only P freezes, and only until P again.
        if bool(self.get_parameter('paused').value):
            self.set_parameters([Parameter('paused', Parameter.Type.BOOL, False)])
        x, y, yaw = self.motion.pose
        self.get_logger().info(
            f'trajectory -> {kind}: target back to base ({x:.2f}, {y:.2f}, yaw {yaw:.2f}), '
            f'phase 0 in {settle:.2f} s' + (f'; {", ".join(changed)}' if changed else ''))

    def on_reset(self, _request, response):
        """std_srvs/Trigger: put the target back at its base pose, in the next tick."""
        self.pending_reset = True
        x, y, yaw = self.motion.base_pose
        response.success = True
        response.message = f'target returning to its spawn pose ({x:.2f}, {y:.2f}, yaw {yaw:.2f})'
        return response

    def tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now <= 0.0:
            return  # /clock not received yet
        if self.requested_kind is not None:
            self.apply_requested_kind(now)
        if self.pending_reset:
            self.pending_reset = False
            settle = self.motion.reset(now)
            x, y, yaw = self.motion.pose
            self.get_logger().info(f'reset: target back to base ({x:.2f}, {y:.2f}, yaw {yaw:.2f}), '
                                   f'{self.motion.kind} restarted, phase 0 in {settle:.2f} s')
        if self.first_time is None:
            self.first_time = now
        if self.t0 is None and now - self.first_time >= self.start_delay:
            self.t0 = now
            self.motion.start(now)
            self.t0_pub.publish(Float64(data=now))
            self.get_logger().info(f'run started at sim time {now:.3f} s')
        paused = bool(self.get_parameter('paused').value)
        if paused != self.motion.paused:
            self.motion.set_paused(paused, now)
            self.get_logger().info('paused: the target holds its pose and its trajectory phase'
                                   if paused else 'resumed from the same phase')
        x, y, yaw = self.motion.step(now)
        for axis, value in (('x', x), ('y', y), ('yaw', yaw)):
            self.pubs[axis].publish(Float64(data=value))

    def on_keyboard(self, msg):
        # TargetMotion accepts the command only in manual mode and only while not paused, so an
        # automatic trajectory is never fought by a manual command.
        if self.t0 is None:
            return  # before the run starts the target holds its start pose
        now = self.get_clock().now().nanoseconds * 1e-9
        self.motion.command(now, msg.linear.x, msg.linear.y, msg.angular.z)


def main():
    rclpy.init(args=sys.argv)
    node = AimTargetDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
