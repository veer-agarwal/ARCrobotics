#!/usr/bin/env python3
"""Scripted demo drive for the simulated Sentry (for the deliverable video).

Publishes /cmd_vel (geometry_msgs/Twist) and /gimbal/pitch_cmd (std_msgs/Float64)
at 20 Hz and uses /robot/odometry (nav_msgs/Odometry, ground truth) for the closed-loop
`goto` section.

Sections (--section <name>|all):
    settle        2 s zero twist
    forward       3 s  vx = +v
    backward      3 s  vx = -v
    strafe_left   3 s  vy = +v
    strafe_right  3 s  vy = -v
    spin          3 s  wz = +2 rad/s, then 3 s wz = -2 rad/s
    figure8       10 s vx = v, vy = v*sin(2*pi*t/5), wz = 0
    gimbal        pitch sweep: to pitch_min, hold 1 s, to pitch_max, hold 1 s, center (0.5 rad/s ramp)
    goto          P-controller to odom waypoints (default: up the red high-ground west ramp and back)
    stop          1 s zero twist

Always finishes with a zero Twist, also on Ctrl-C.
Time comes from the node clock; pass --use-sim-time false to run against wall time.
"""
import argparse
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64

PITCH_MIN = -0.4363   # 25 deg nose up (URDF: positive = nose down); Type C PITCH_MAX_ANGLE
PITCH_MAX = 0.4887    # 28 deg nose down; Type C PITCH_MIN_ANGLE
PITCH_RAMP = 0.5      # rad/s
RATE = 20.0

# arc_arena (worlds/make_arena.py): red_high_ground model pose (-3.9, -2.7), platform 1.6 x 2.0 m,
# 15 deg ramps on the east and west sides, ramp run d = 0.2/tan(15deg) = 0.746 m.
# West ramp foot is at x = -3.9 - 0.8 - 0.746 = -5.45; the west arena wall is at x = -6.0.
# Red spawn is the centre of red_start at (-5.25, 3.0).
RED_HG_CENTER = (-3.9, -2.7)
RED_HG_WEST_FOOT = (-5.6, -2.7)
DEFAULT_WAYPOINTS = [RED_HG_WEST_FOOT, RED_HG_CENTER, RED_HG_WEST_FOOT]

SECTION_ORDER = ['settle', 'forward', 'backward', 'strafe_left', 'strafe_right',
                 'spin', 'figure8', 'gimbal', 'goto', 'stop']


def yaw_from_quat(q):
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


class DemoDrive(Node):
    def __init__(self, speed, waypoints, tolerance):
        super().__init__('demo_drive')
        self.speed = float(speed)
        self.waypoints = waypoints
        self.tol = float(tolerance)
        self.pub_twist = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_pitch = self.create_publisher(Float64, '/gimbal/pitch_cmd', 10)
        self.create_subscription(Odometry, '/robot/odometry', self.on_odom, 10)
        self.odom = None      # (x, y, yaw)
        self.pitch = 0.0
        self.period = 1.0 / RATE

    # ---- io ------------------------------------------------------------
    def on_odom(self, msg):
        p = msg.pose.pose.position
        self.odom = (p.x, p.y, yaw_from_quat(msg.pose.pose.orientation))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def publish(self, vx=0.0, vy=0.0, wz=0.0, pitch=None):
        tw = Twist()
        tw.linear.x = float(vx)
        tw.linear.y = float(vy)
        tw.angular.z = float(wz)
        self.pub_twist.publish(tw)
        if pitch is not None:
            self.pitch = max(PITCH_MIN, min(PITCH_MAX, float(pitch)))
        m = Float64()
        m.data = float(self.pitch)
        self.pub_pitch.publish(m)

    def tick(self):
        """Spin callbacks and sleep one control period (wall clock pacing)."""
        rclpy.spin_once(self, timeout_sec=0.0)
        time.sleep(self.period)

    def wait_for_clock(self, timeout=10.0):
        """With use_sim_time the clock reads 0 until /clock arrives."""
        t0 = time.monotonic()
        while rclpy.ok() and self.now() <= 0.0:
            rclpy.spin_once(self, timeout_sec=0.1)
            if time.monotonic() - t0 > timeout:
                self.get_logger().warn('no clock after %.0f s; is the sim running / use_sim_time set?' % timeout)
                return False
        return True

    # ---- primitives ----------------------------------------------------
    def run_for(self, duration, fn):
        """Call fn(t) -> (vx, vy, wz) for `duration` seconds of node time."""
        t0 = self.now()
        while rclpy.ok():
            t = self.now() - t0
            if t >= duration:
                break
            vx, vy, wz = fn(t)
            self.publish(vx, vy, wz)
            self.tick()

    def constant(self, duration, vx=0.0, vy=0.0, wz=0.0):
        self.run_for(duration, lambda t: (vx, vy, wz))

    def ramp_pitch(self, target, rate=PITCH_RAMP):
        start = self.pitch
        dur = abs(target - start) / rate
        t0 = self.now()
        while rclpy.ok():
            t = self.now() - t0
            if t >= dur:
                break
            frac = t / dur if dur > 0 else 1.0
            self.publish(0.0, 0.0, 0.0, start + (target - start) * frac)
            self.tick()
        self.publish(0.0, 0.0, 0.0, target)

    # ---- sections ------------------------------------------------------
    def sec_settle(self):
        self.constant(2.0)

    def sec_forward(self):
        self.constant(3.0, vx=self.speed)

    def sec_backward(self):
        self.constant(3.0, vx=-self.speed)

    def sec_strafe_left(self):
        self.constant(3.0, vy=self.speed)

    def sec_strafe_right(self):
        self.constant(3.0, vy=-self.speed)

    def sec_spin(self):
        self.constant(3.0, wz=2.0)
        self.constant(3.0, wz=-2.0)

    def sec_figure8(self):
        v = self.speed
        self.run_for(10.0, lambda t: (v, v * math.sin(2.0 * math.pi * t / 5.0), 0.0))

    def sec_gimbal(self):
        self.ramp_pitch(PITCH_MIN)
        self.constant(1.0)
        self.ramp_pitch(PITCH_MAX)
        self.constant(1.0)
        self.ramp_pitch(0.0)

    def sec_goto(self, kp=1.0, timeout_per_wp=30.0):
        t0 = time.monotonic()
        while rclpy.ok() and self.odom is None:
            rclpy.spin_once(self, timeout_sec=0.1)
            if time.monotonic() - t0 > 5.0:
                self.get_logger().error('goto: no /robot/odometry received; skipping section')
                return
        for i, (gx, gy) in enumerate(self.waypoints):
            self.get_logger().info('goto: waypoint %d/%d (%.2f, %.2f)' % (i + 1, len(self.waypoints), gx, gy))
            ts = self.now()
            while rclpy.ok():
                x, y, yaw = self.odom
                ex, ey = gx - x, gy - y
                dist = math.hypot(ex, ey)
                if dist < self.tol:
                    self.get_logger().info('goto: reached (%.2f, %.2f), err %.2f m' % (x, y, dist))
                    break
                if self.now() - ts > timeout_per_wp:
                    self.get_logger().warn('goto: timeout at (%.2f, %.2f), %.2f m from goal' % (x, y, dist))
                    break
                # P controller in odom frame, rotated into body frame (heading held; swerve strafes)
                ux, uy = kp * ex, kp * ey
                mag = math.hypot(ux, uy)
                if mag > self.speed:
                    ux, uy = ux * self.speed / mag, uy * self.speed / mag
                c, s = math.cos(yaw), math.sin(yaw)
                bx = c * ux + s * uy
                by = -s * ux + c * uy
                self.publish(bx, by, 0.0)
                self.tick()
            self.constant(0.5)

    def sec_stop(self):
        self.constant(1.0)

    def run(self, sections):
        for name in sections:
            if not rclpy.ok():
                break
            self.get_logger().info('=== section: %s ===' % name)
            getattr(self, 'sec_' + name)()
        self.get_logger().info('demo complete')


def parse_waypoints(text):
    if not text:
        return list(DEFAULT_WAYPOINTS)
    pts = []
    for tok in text.split(';'):
        tok = tok.strip()
        if not tok:
            continue
        x, y = tok.split(',')
        pts.append((float(x), float(y)))
    return pts


def str2bool(v):
    return str(v).lower() in ('1', 'true', 'yes', 'on')


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    ap = argparse.ArgumentParser(description='Sentry scripted demo drive')
    ap.add_argument('--section', default='all',
                    help='one of %s, or all (default all); comma-separated list allowed' % ','.join(SECTION_ORDER))
    ap.add_argument('--speed', type=float, default=1.0, help='m/s (default 1.0)')
    ap.add_argument('--waypoints', default='', help='"x,y;x,y;..." odom-frame goto targets (default: red ramp)')
    ap.add_argument('--tolerance', type=float, default=0.15, help='goto tolerance m (default 0.15)')
    ap.add_argument('--use-sim-time', type=str2bool, default=True, metavar='BOOL',
                    help='set use_sim_time parameter (default true)')
    cli, ros_args = ap.parse_known_args(argv)

    if cli.section == 'all':
        sections = list(SECTION_ORDER)
    else:
        sections = [s.strip() for s in cli.section.split(',') if s.strip()]
        bad = [s for s in sections if s not in SECTION_ORDER]
        if bad:
            print('unknown section(s): %s ; choose from %s' % (bad, SECTION_ORDER), file=sys.stderr)
            return 2
        if sections[-1] != 'stop':
            sections.append('stop')

    rclpy.init(args=[sys.argv[0]] + ros_args)
    node = DemoDrive(cli.speed, parse_waypoints(cli.waypoints), cli.tolerance)
    if cli.use_sim_time:
        node.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        node.wait_for_clock()
    node.get_logger().info('demo_drive: speed %.2f m/s, sections %s' % (cli.speed, sections))
    rc = 0
    try:
        node.run(sections)
    except KeyboardInterrupt:
        node.get_logger().info('interrupted')
        rc = 130
    finally:
        try:
            for _ in range(3):
                node.publish(0.0, 0.0, 0.0)
                time.sleep(0.02)
        except Exception:
            pass
        try:
            node.destroy_node()
            rclpy.shutdown()
        except Exception:
            pass
    return rc


if __name__ == '__main__':
    sys.exit(main())
