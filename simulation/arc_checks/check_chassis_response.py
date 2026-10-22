#!/usr/bin/env python3
"""Chassis command response: command /cmd_vel like a controller, measure what the
simulated Sentry does. MOVES THE ROBOT (./arc parity --drive only).

Cases: forward, sideways, yaw, combined, over-limit, stop, command timeout.
Achieved velocity is the body-frame twist of /robot/odometry, averaged over the
last 40 % of each hold. Expected velocity is the command after the limits of
the path under test: --max-linear/--max-angular are the production adapter's
in chassis: mcu, the simulated drivetrain's in chassis: direct. In mcu mode the
adapter's command echo (/mcu/cmd_vel_echo) and health (/mcu/bridge_healthy) are
checked too.

    check_chassis_response.py --mode mcu|direct --max-linear 0.2 --max-angular 0.35
        --timeout 0.25 [--hold 2.0]
"""
import argparse
import json
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool


def limited(vx, vy, wz, max_linear, max_angular):
    """The same clamp as production mcu_velocity_protocol.limit_velocity."""
    speed = math.hypot(vx, vy)
    if speed > max_linear:
        vx, vy = vx * max_linear / speed, vy * max_linear / speed
    return vx, vy, max(-max_angular, min(max_angular, wz))


class Probe(Node):
    def __init__(self):
        super().__init__('arc_check_chassis',
                         parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.odom, self.echo, self.healthy = [], [], []
        self.create_subscription(Odometry, '/robot/odometry', self.on_odom, 50)
        self.create_subscription(Twist, '/mcu/cmd_vel_echo', lambda m: self.echo.append(
            (self.now(), m.linear.x, m.linear.y, m.angular.z)), 50)
        self.create_subscription(Bool, '/mcu/bridge_healthy', lambda m: self.healthy.append(m.data), 10)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odom(self, m):
        t = m.twist.twist
        self.odom.append((self.now(), t.linear.x, t.linear.y, t.angular.z))

    def spin_for(self, seconds, command=None, rate=20.0):
        end = time.monotonic() + seconds
        next_send = 0.0
        while time.monotonic() < end:
            if command is not None and time.monotonic() >= next_send:
                msg = Twist()
                msg.linear.x, msg.linear.y, msg.angular.z = command
                self.pub.publish(msg)
                next_send = time.monotonic() + 1.0 / rate
            rclpy.spin_once(self, timeout_sec=0.01)


def mean_tail(samples, start, end, fraction=0.4):
    window = [s for s in samples if start + (end - start) * (1 - fraction) <= s[0] <= end]
    if not window:
        return None
    return tuple(sum(s[i] for s in window) / len(window) for i in (1, 2, 3))


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--mode', choices=['mcu', 'direct'], required=True)
    parser.add_argument('--max-linear', type=float, required=True)
    parser.add_argument('--max-angular', type=float, required=True)
    parser.add_argument('--timeout', type=float, required=True)
    parser.add_argument('--hold', type=float, default=2.0)
    args, _ = parser.parse_known_args()
    rclpy.init()
    node = Probe()
    # A new node needs seconds to discover the publishers (DDS participant discovery).
    deadline = time.monotonic() + 10.0
    while not node.odom and time.monotonic() < deadline:
        node.spin_for(0.1)
    if not node.odom:
        print('FAIL  no /robot/odometry')
        print('PARITY_JSON ' + json.dumps({'chassis_response': {'pass': False, 'error': 'no odometry'}}))
        return 1
    # Small enough to stay near the spawn whatever the limits (a few decimetres per case).
    lin, ang = min(0.6 * args.max_linear, 0.3), min(0.6 * args.max_angular, 0.6)
    cases = [('forward', (lin, 0.0, 0.0)), ('backward', (-lin, 0.0, 0.0)),
             ('strafe_left', (0.0, lin, 0.0)), ('strafe_right', (0.0, -lin, 0.0)),
             ('turn_left', (0.0, 0.0, ang)), ('turn_right', (0.0, 0.0, -ang)),
             ('combined', (lin * 0.7, -lin * 0.7, ang * 0.7))]
    if args.mode == 'mcu':
        # Only where the limit is the robot's (the production adapter's): 2.5 x 0.2 m/s is still slow.
        cases.append(('over_limit', (args.max_linear * 2.5, 0.0, args.max_angular * 2.5)))
    results, ok = [], True
    for name, command in cases:
        node.spin_for(1.0, (0.0, 0.0, 0.0))                   # settle
        start = node.now()
        node.spin_for(args.hold, command)
        end = node.now()
        want = limited(*command, args.max_linear, args.max_angular)
        got = mean_tail(node.odom, start, end)
        if got is None:
            results.append({'case': name, 'pass': False, 'error': 'no odometry in the window'})
            ok = False
            continue
        lin_err = math.hypot(got[0] - want[0], got[1] - want[1])
        yaw_err = abs(got[2] - want[2])
        lin_tol = max(0.03, 0.15 * math.hypot(want[0], want[1]))
        yaw_tol = max(0.05, 0.15 * abs(want[2]))
        passed = lin_err <= lin_tol and yaw_err <= yaw_tol
        ok &= passed
        entry = {'case': name, 'pass': passed, 'commanded': command, 'expected': want,
                 'achieved': [round(v, 4) for v in got], 'linear_error': round(lin_err, 4),
                 'yaw_rate_error': round(yaw_err, 4)}
        if args.mode == 'mcu':
            echo = mean_tail(node.echo, start, end)
            entry['adapter_echo'] = None if echo is None else [round(v, 4) for v in echo]
            if echo is None or math.dist(echo, want) > 0.01:
                entry['pass'] = passed = False
                ok = False
        results.append(entry)
        print(f"{'PASS' if passed else 'FAIL'}  {name:<11} commanded {command} expected "
              f"({want[0]:+.3f}, {want[1]:+.3f}, {want[2]:+.3f}) achieved "
              f"({got[0]:+.3f}, {got[1]:+.3f}, {got[2]:+.3f})", flush=True)
    # stop
    node.spin_for(args.hold, (lin, 0.0, 0.0))
    start = node.now()
    node.spin_for(1.5, (0.0, 0.0, 0.0))
    tail = [s for s in node.odom if s[0] >= node.now() - 0.3]
    speed = max((math.hypot(s[1], s[2]) for s in tail), default=None)
    stop_ok = speed is not None and speed < 0.03
    ok &= stop_ok
    results.append({'case': 'stop', 'pass': stop_ok, 'final_speed': speed})
    print(f"{'PASS' if stop_ok else 'FAIL'}  stop        speed after 1.5 s of zero: {speed}")
    # command timeout: stop publishing
    node.spin_for(args.hold, (lin, 0.0, 0.0))
    silent_from = node.now()
    node.spin_for(args.timeout + 1.5)
    stopped_at = next((s[0] for s in node.odom if s[0] >= silent_from + args.timeout
                       and math.hypot(s[1], s[2]) < 0.03), None)
    to_ok = stopped_at is not None and stopped_at - silent_from <= args.timeout + 1.0
    ok &= to_ok
    results.append({'case': 'command_timeout', 'pass': to_ok, 'timeout_s': args.timeout,
                    'stopped_after_s': None if stopped_at is None else round(stopped_at - silent_from, 3)})
    print(f"{'PASS' if to_ok else 'FAIL'}  timeout     commands stopped; robot still after "
          f"{'never' if stopped_at is None else round(stopped_at - silent_from, 2)} s "
          f"(path timeout {args.timeout} s)")
    health = None
    if args.mode == 'mcu':
        health = bool(node.healthy) and all(node.healthy[-5:])
        print(f"{'PASS' if health else 'FAIL'}  adapter     /mcu/bridge_healthy {node.healthy[-5:]}")
        ok &= health
    print('PARITY_JSON ' + json.dumps({'chassis_response': {
        'pass': ok, 'mode': args.mode, 'limits': [args.max_linear, args.max_angular],
        'adapter_healthy': health, 'cases': results}}))
    node.destroy_node()
    rclpy.try_shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
