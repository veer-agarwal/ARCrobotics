#!/usr/bin/env python3
"""Passively sample Part 2 cloud and odometry; never publish movement commands."""
import argparse
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2

from sentry_sim.part2_validation import OdomSample, validate_cloud_layout, validate_odometry


class InterfaceCheck(Node):
    def __init__(self, count):
        super().__init__('part2_interface_check', parameter_overrides=[
            Parameter('use_sim_time', value=True)])
        self.count = count
        self.samples = []
        self.clouds = 0
        self.cloud_errors = set()
        self.create_subscription(Odometry, '/robot/odometry', self.on_odom,
                                 qos_profile_sensor_data)
        self.create_subscription(PointCloud2, '/odin1/cloud_raw', self.on_cloud,
                                 qos_profile_sensor_data)

    def on_odom(self, msg):
        if len(self.samples) >= self.count:
            return
        p, q, t = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist
        self.samples.append(OdomSample(
            msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9,
            msg.header.frame_id, msg.child_frame_id,
            (p.x, p.y, p.z), (q.x, q.y, q.z, q.w),
            (t.linear.x, t.linear.y, t.linear.z),
            (t.angular.x, t.angular.y, t.angular.z)))

    def on_cloud(self, msg):
        self.clouds += 1
        self.cloud_errors.update(validate_cloud_layout(msg))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode', choices=['any', 'forward', 'sideways', 'turn', 'stopped'],
                        default='any')
    parser.add_argument('--samples', type=int, default=100)
    parser.add_argument('--timeout', type=float, default=30.0, help='wall seconds')
    args, ros_args = parser.parse_known_args()
    if args.samples < 2 or not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error('samples must be >= 2 and timeout must be finite and positive')
    rclpy.init(args=ros_args)
    node = InterfaceCheck(args.samples)
    deadline = time.monotonic() + args.timeout
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if len(node.samples) >= args.samples and node.clouds >= 2:
                break
        errors, summary = validate_odometry(node.samples, args.mode)
        if len(node.samples) < args.samples:
            errors.append(f'received {len(node.samples)}/{args.samples} odometry samples')
        if node.clouds < 2:
            errors.append('need at least two PointCloud2 messages on /odin1/cloud_raw')
        errors.extend(sorted(node.cloud_errors))
        # Typed subscriptions prove receipt; graph checks reject conflicting topic types.
        topics = dict(node.get_topic_names_and_types())
        for topic, expected in [('/robot/odometry', 'nav_msgs/msg/Odometry'),
                                ('/odin1/cloud_raw', 'sensor_msgs/msg/PointCloud2')]:
            if topics.get(topic) != [expected]:
                errors.append(f'{topic}: expected only {expected}, found {topics.get(topic)}')
        print(f'mode: {args.mode}; clouds: {node.clouds}; odometry: {summary}')
        for error in errors:
            print(f'FAIL: {error}')
        if not errors:
            print('PASS: Part 2 cloud and odometry interfaces')
        return 1 if errors else 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
