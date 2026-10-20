#!/usr/bin/env python3
"""Measure the target's actual speed in the running simulation, from the plate pose Gazebo publishes
(/aim_target/plate_pose): the median of |displacement| / dt over 0.1 s windows (sim time), after the run
starts. The median ignores the short slow-downs at reversals.

  ros2 run sentry_autoaim_sim measure_target_speed.py [--window 8]
"""
import argparse
import sys
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Float64

from sentry_autoaim_sim.params import T0_TOPIC
from sentry_autoaim_sim.target_model import PLATE_POSE_TOPIC


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--window', type=float, default=8.0, help='wall seconds to record (default 8)')
    parser.add_argument('--timeout', type=float, default=60.0)
    parser.add_argument('--topic', default=PLATE_POSE_TOPIC,
                        help='plate pose topic (default %(default)s; robot 2: /aim_target/plate_<i>/pose)')
    args, _ = parser.parse_known_args()
    rclpy.init()
    node = Node('measure_target_speed', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
    samples, t0 = [], []
    node.create_subscription(Odometry, args.topic, lambda m: samples.append(
        (Time.from_msg(m.header.stamp).nanoseconds * 1e-9,
         np.array([m.pose.pose.position.x, m.pose.pose.position.y]))), 200)
    node.create_subscription(Float64, T0_TOPIC, lambda m: t0.append(m.data),
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    end = time.monotonic() + args.timeout
    while time.monotonic() < end and not t0:
        rclpy.spin_once(node, timeout_sec=0.05)
    samples.clear()
    end = time.monotonic() + args.window
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.01)
    moving = [(t, p) for t, p in samples if t0 and t >= t0[0] + 0.5]
    speeds = []
    j = 0
    for i, (t, p) in enumerate(moving):
        while j < len(moving) and moving[j][0] < t + 0.1:
            j += 1
        if j < len(moving):
            dt = moving[j][0] - t
            speeds.append(float(np.linalg.norm(moving[j][1] - p)) / dt)
    if not speeds:
        print('FAIL  no plate motion recorded')
        return 1
    print(f'MEDIAN_SPEED {np.median(speeds):.4f} m/s  (from {len(moving)} plate poses over '
          f'{moving[-1][0] - moving[0][0]:.1f} s sim time; max {max(speeds):.4f})')
    return 0


if __name__ == '__main__':
    sys.exit(main())
