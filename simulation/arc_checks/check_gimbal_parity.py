#!/usr/bin/env python3
"""Gimbal interface parity: does the virtual Type C board present gimbal/attitude
and consume aim_solution the way stm32_serial_bridge and the Type C board do?
Listens only.

  attitude  gimbal/attitude: frame gimbal_inertial, rate (bridge: 100 Hz),
            strictly increasing stamps, valid, source_timestamped false (the
            bridge stamps receive time), radians
  signs     the reported attitude equals the attitude of pitch_link in TF
            (geometry.attitude_of_link: +yaw right, +pitch up); a flipped sign
            or degrees would show as a large error
  limits    pitch within the firmware clamp
  commands  aim_solution: frame gimbal_inertial, output_mode absolute, radians,
            increasing stamps (what the bridge accepts)
  tracking  while solutions arrive, the attitude converges on the command

    check_gimbal_parity.py [--window 4] [--pitch-min -28 --pitch-max 25]
"""
import argparse
import json
import math
import sys
import time

import rclpy
from cv_auto_aim_interfaces.msg import AimSolution, GimbalAttitude
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from sentry_autoaim_sim import geometry as g


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--window', type=float, default=4.0)
    parser.add_argument('--pitch-min', type=float, default=-28.0)
    parser.add_argument('--pitch-max', type=float, default=25.0)
    parser.add_argument('--rate', type=float, default=100.0)
    parser.add_argument('--timing-only', action='store_true',
                        help='require moving-gimbal timing accuracy; omit settled tracking acceptance')
    parser.add_argument('--serial', action='store_true',
                        help='require the production bridge as the sole attitude publisher')
    args, _ = parser.parse_known_args()
    rclpy.init()
    node = Node('arc_check_gimbal',
                parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
    tf = Buffer()
    TransformListener(tf, node)
    attitudes, solutions = [], []
    node.create_subscription(GimbalAttitude, 'gimbal/attitude', attitudes.append, 200)
    node.create_subscription(AimSolution, 'aim_solution', solutions.append, 200)
    end = time.monotonic() + args.window + 1.0
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.02)
    results, ok = {}, True

    def report(name, passed, detail):
        nonlocal ok
        ok &= bool(passed)
        results[name] = {'pass': bool(passed), 'detail': detail}
        print(f"{'PASS' if passed else 'FAIL'}  {name:<9} {detail}", flush=True)

    if args.serial:
        publishers = node.get_publishers_info_by_topic('/gimbal/attitude')
        subscribers = {endpoint.node_name for endpoint in
                       node.get_subscriptions_info_by_topic('/aim_solution')}
        names = [endpoint.node_name for endpoint in publishers]
        report('serial_bridge', names == ['stm32_serial_bridge_node']
               and 'stm32_serial_bridge_node' in subscribers
               and 'typec_gimbal_emulator' not in subscribers,
               f'attitude publishers {names}; production bridge consumes aim_solution; '
               f'virtual board ROS command subscription {"typec_gimbal_emulator" in subscribers}')

    if len(attitudes) < 10:
        report('attitude', False, f'only {len(attitudes)} gimbal/attitude messages')
    else:
        stamps = [Time.from_msg(a.header.stamp).nanoseconds * 1e-9 for a in attitudes]
        span = stamps[-1] - stamps[0]
        rate = (len(stamps) - 1) / span if span > 0 else 0.0
        frames = {a.header.frame_id for a in attitudes}
        increasing = all(b > a for a, b in zip(stamps, stamps[1:]))
        valid = all(a.valid and math.isfinite(a.yaw) and math.isfinite(a.pitch) for a in attitudes)
        report('attitude', frames == {'gimbal_inertial'} and increasing and valid
               and abs(rate - args.rate) <= 0.2 * args.rate
               and not any(a.source_timestamped for a in attitudes),
               f'frame {sorted(frames)}, {rate:.1f} Hz (bridge {args.rate:.0f}), stamps increasing '
               f'{increasing}, valid {valid}')
        errors = []
        for a in attitudes[-60:]:
            try:
                t = tf.lookup_transform('odom', 'pitch_link', a.header.stamp)
            except TransformException:
                continue
            q = t.transform.rotation
            yaw, pitch, _ = g.attitude_of_link(g.quaternion_to_matrix(q.x, q.y, q.z, q.w))
            errors.append((math.degrees(g.wrap_angle(a.yaw - yaw)), math.degrees(a.pitch - pitch)))
        if errors:
            worst = max(max(abs(e[0]), abs(e[1])) for e in errors)
            # Diagnostic only: SP has no source timestamp. Keep the original
            # verdict at the bridge's configured receive timestamp; separately
            # measure a common transport delay for calibration, never silently
            # shift samples to make the check pass.
            delayed = []
            for delay_ms in range(0, 41, 2):
                residuals = []
                for a in attitudes[-60:]:
                    stamp = Time.from_msg(a.header.stamp) - Duration(nanoseconds=delay_ms * 1000000)
                    try:
                        t = tf.lookup_transform('odom', 'pitch_link', stamp)
                    except TransformException:
                        continue
                    q = t.transform.rotation
                    yaw, pitch, _ = g.attitude_of_link(g.quaternion_to_matrix(q.x, q.y, q.z, q.w))
                    residuals.append(max(abs(math.degrees(g.wrap_angle(a.yaw - yaw))),
                                         abs(math.degrees(a.pitch - pitch))))
                if len(residuals) >= 30:
                    delayed.append((max(residuals), delay_ms))
            diagnostic = ''
            if delayed:
                residual, delay_ms = min(delayed)
                diagnostic = f'; diagnostic best common delay {delay_ms} ms, residual {residual:.3f} deg'
            report('signs', len(errors) >= 30 and worst < 1.0, f'reported vs TF attitude, worst {worst:.3f} deg over '
                   f'{len(errors)} samples (+yaw right, +pitch up, radians)' + diagnostic)
        else:
            report('signs', False, 'no TF odom -> pitch_link at the attitude stamps')
        pitches = [math.degrees(a.pitch) for a in attitudes]
        report('limits', args.pitch_min - 0.5 <= min(pitches) and max(pitches) <= args.pitch_max + 0.5,
               f'pitch {min(pitches):.1f} to {max(pitches):.1f} deg (firmware clamp '
               f'{args.pitch_min} to {args.pitch_max})')
        if args.timing_only:
            # Timing cannot be validated from a stationary angle. A 5-degree
            # excursion also makes a sign reversal exceed the unchanged 1-degree
            # agreement threshold. Unwrap yaw across the +/-pi boundary.
            yaw = [attitudes[0].yaw]
            for previous, current in zip(attitudes, attitudes[1:]):
                yaw.append(yaw[-1] + g.wrap_angle(current.yaw - previous.yaw))
            excursion = math.degrees(max(max(yaw) - min(yaw),
                                         max(a.pitch for a in attitudes) - min(a.pitch for a in attitudes)))
            report('motion', excursion >= 5.0, f'measured excursion {excursion:.2f} deg (minimum 5)')
    if not solutions:
        report('commands', False, 'no aim_solution')
    else:
        # Production publish_no_target deliberately leaves frame_id empty.
        # It carries no aim coordinates; the production bridge sends mode=0.
        # Validate coordinates only for actual solutions, and still require
        # monotonic stamps across both command and no-target messages.
        good = [s for s in solutions if s.has_solution]
        frames = {s.header.frame_id for s in good}
        modes = {s.output_mode for s in solutions}
        radians = all(abs(s.yaw) <= 2 * math.pi and abs(s.pitch) <= math.pi for s in good)
        stamps = [Time.from_msg(s.header.stamp).nanoseconds for s in solutions]
        increasing = all(b > a for a, b in zip(stamps, stamps[1:]))
        share = sum(s.has_solution for s in solutions) / len(solutions)
        report('commands', frames == {'gimbal_inertial'} and modes == {'absolute'} and radians
               and increasing, f'frame {sorted(frames)}, output_mode {sorted(modes)}, radians '
               f'{radians}, increasing stamps {increasing}, {share:.0%} with a solution')
        if good and attitudes:
            last = good[-1]
            att = attitudes[-1]
            err = max(abs(math.degrees(g.wrap_angle(att.yaw - last.yaw))),
                      abs(math.degrees(att.pitch - last.pitch)))
            if args.timing_only:
                print(f'INFO  dynamic tracking: instantaneous error {err:.2f} deg; '
                      'performance observation, not settled acceptance', flush=True)
                results['dynamic_tracking'] = {'error_deg': err, 'acceptance': False}
            else:
                report('tracking', err < 3.0, f'attitude vs last command {err:.2f} deg')
    print('PARITY_JSON ' + json.dumps({'gimbal': {'pass': ok, 'checks': results}}))
    node.destroy_node()
    rclpy.try_shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
