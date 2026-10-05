#!/usr/bin/env python3
"""Move the simulated target robot along a trajectory (sentry_autoaim_sim.geometry.Trajectory).

Publishes the target joint commands at `rate` Hz in simulation time and, once, the run start time on
/aim_target/t0 (latched). Before t0 the target holds its start state; the ground-truth detector stays
silent until t0, so every run starts from the same un-aimed gimbal.

Parameters (all in the launch file autoaim_sim.launch.py):
  trajectory  static | constant | strafe | circle | spin | keyboard
              keyboard: the target starts like static and then follows geometry_msgs/Twist commands on
              /aim_target/cmd_vel (body frame: x where the plate faces, y left, z counter-clockwise),
              stopping keyboard_timeout_s after the last one and staying inside keyboard_bounds
              [x_min, x_max, y_min, y_max] (world; empty = unbounded). run-autoaim.sh drive-target.
  sentry_x, sentry_y, sentry_yaw   sentry spawn pose (world); the target starts `distance` m away at
              `bearing_deg` to the right of the sentry heading (positive = right, like gimbal yaw)
  distance, height, speed, amplitude, frequency, spin_rate   see Trajectory
  start_delay_s  simulation seconds before the target starts moving (default 3)
"""
import sys

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float64

from sentry_autoaim_sim.geometry import KeyboardTarget
from sentry_autoaim_sim.params import declare_trajectory_params, T0_TOPIC, trajectory_from_params
from sentry_autoaim_sim.target_model import JOINT_TOPICS

KEYBOARD_TOPIC = '/aim_target/cmd_vel'


class AimTargetDriver(Node):
    def __init__(self):
        super().__init__('aim_target_driver')
        declare_trajectory_params(self)
        self.declare_parameter('rate', 100.0)
        self.declare_parameter('start_delay_s', 3.0)
        self.declare_parameter('keyboard_bounds', [0.0])   # [0.0]: unset (an empty list has no type)
        self.declare_parameter('keyboard_timeout_s', 0.5)
        self.trajectory = trajectory_from_params(self)
        self.keyboard = None
        if self.trajectory.kind == 'keyboard':
            x, y, _, yaw = self.trajectory.state(0.0)
            bounds = list(self.get_parameter('keyboard_bounds').value)
            self.keyboard = KeyboardTarget(x, y, yaw, bounds if len(bounds) == 4 else None,
                                           self.get_parameter('keyboard_timeout_s').value)
            self.create_subscription(Twist, KEYBOARD_TOPIC, self.on_keyboard, 10)
            self.get_logger().info(f'keyboard target: Twist on {KEYBOARD_TOPIC}, bounds {bounds}')
        self.start_delay = self.get_parameter('start_delay_s').value
        self.pubs = {axis: self.create_publisher(Float64, topic, 10) for axis, topic in JOINT_TOPICS.items()}
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.t0_pub = self.create_publisher(Float64, T0_TOPIC, latched)
        self.first_time = None
        self.t0 = None
        self.create_timer(1.0 / self.get_parameter('rate').value, self.tick)
        self.get_logger().info(
            f'trajectory={self.trajectory.kind} start=({self.trajectory.center0[0]:.2f}, '
            f'{self.trajectory.center0[1]:.2f}) spin_rate={self.trajectory.spin_rate:.2f} rad/s')

    def tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now <= 0.0:
            return  # /clock not received yet
        if self.first_time is None:
            self.first_time = now
        if self.t0 is None and now - self.first_time >= self.start_delay:
            self.t0 = now
            self.t0_pub.publish(Float64(data=now))
            self.get_logger().info(f'run started at sim time {now:.3f} s')
        if self.keyboard is not None:
            x, y, yaw = self.keyboard.step(now)
        else:
            x, y, _, yaw = self.trajectory.state(0.0 if self.t0 is None else now - self.t0)
        for axis, value in (('x', x), ('y', y), ('yaw', yaw)):
            self.pubs[axis].publish(Float64(data=value))

    def on_keyboard(self, msg):
        if self.t0 is None:
            return  # the run has not started: the target holds its start pose
        now = self.get_clock().now().nanoseconds * 1e-9
        self.keyboard.command(now, msg.linear.x, msg.linear.y, msg.angular.z)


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
