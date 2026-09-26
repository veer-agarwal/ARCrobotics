#!/usr/bin/env python3
"""Keyboard teleop for the simulated Sentry (swerve drive + gimbal pitch).

Publishes
    /cmd_vel           geometry_msgs/Twist   body frame: x forward, y left, angular z yaw
    /gimbal/pitch_cmd  std_msgs/Float64      rad, URDF convention positive = nose DOWN

Key map
    W / S        forward / back            (linear.x  + / -)
    A / D        turn (yaw) left / right   (angular.z + / -)
    Q / E        strafe left / right       (linear.y  + / -)
    R / F        gimbal pitch UP / DOWN    (R decreases the value, F increases it)
    Shift+key    boost (uppercase W A S D Q E)  x boost_factor
    Space        stop everything (zero twist, hold pitch; clears latches)
    T / G        linear_speed x1.1 / /1.1, clamped [0.1, 3.0]; yaw_rate scales with it
    C            center gimbal (pitch 0)
    V            cycle the Gazebo camera: third-person chase -> first-person (robot camera
                 window) -> free camera -> ... (scripts/chase_cam.py --cycle)
    Esc / Ctrl-C quit (publishes a zero Twist first)

Modes
    hold   (default) a movement key is active while it keeps arriving via autorepeat
           (released when no repeat for key_timeout seconds). Run
           `xset r rate 200 30` for faster autorepeat and a smoother feel.
    latch  a key press toggles that movement on/off (for SSH sessions without
           autorepeat). Space clears everything.

Parameters (ROS params and/or CLI flags; CLI wins):
    linear_speed 1.0  boost_factor 2.0  yaw_rate 1.5  pitch_rate 1.0
    pitch_min -0.4363  pitch_max 0.4887  key_timeout 0.5  mode hold|latch  rate 30

`--selftest` runs the pure key-handling logic through a scripted key sequence
and needs neither a tty nor ROS.
"""
import argparse
import math
import os
import select
import subprocess
import sys
import time

try:  # guarded so --selftest works without ROS installed
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import Twist
    from std_msgs.msg import Float64
    HAVE_ROS = True
except ImportError:  # pragma: no cover
    rclpy = None
    Node = object
    HAVE_ROS = False

ESC = '\x1b'
CTRL_C = '\x03'

KEYMAP_TEXT = """
Sentry WASD teleop
  W/S  forward/back      A/D  turn left/right      Q/E  strafe left/right
  R/F  gimbal up/down    C    center gimbal        Shift+key = boost
  T/G  speed x1.1 / /1.1 Space = stop              V = cycle camera (third/first/free)
  Esc or Ctrl-C = quit
"""


def _cycle_chase_cam():
    """Run scripts/chase_cam.py --cycle in the background (third -> first -> free -> third)."""
    here = os.path.dirname(os.path.abspath(__file__))
    script = os.path.join(here, 'chase_cam.py')
    if not os.path.isfile(script):
        sys.stdout.write('\r\nchase_cam.py not found next to this script\r\n')
        return
    try:
        subprocess.Popen([sys.executable, script, '--cycle', '--retries', '1'],
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    except OSError as e:
        sys.stdout.write(f'\r\ncamera cycle failed: {e}\r\n')

# key (lowercase) -> (vx, vy, wz) unit contribution
MOVE_KEYS = {
    'w': (1.0, 0.0, 0.0),
    's': (-1.0, 0.0, 0.0),
    'a': (0.0, 0.0, 1.0),    # turn left  (yaw +)
    'd': (0.0, 0.0, -1.0),   # turn right (yaw -)
    'q': (0.0, 1.0, 0.0),    # strafe left  (+y)
    'e': (0.0, -1.0, 0.0),   # strafe right (-y)
}
PITCH_KEYS = {'r': -1.0, 'f': 1.0}   # R = nose up = decrease value (URDF: + is nose down)


class TeleopState:
    """Pure key-handling logic, no ROS, no terminal. Time is passed in explicitly."""

    def __init__(self, linear_speed=1.0, boost_factor=2.0, yaw_rate=1.5,
                 pitch_rate=1.0, pitch_min=-0.4363, pitch_max=0.4887,
                 key_timeout=0.5, mode='hold'):
        if mode not in ('hold', 'latch'):
            raise ValueError("mode must be 'hold' or 'latch'")
        self.linear_speed = float(linear_speed)
        self.base_linear = float(linear_speed)
        self.base_yaw = float(yaw_rate)
        self.yaw_rate = float(yaw_rate)
        self.boost_factor = float(boost_factor)
        self.pitch_rate = float(pitch_rate)
        self.pitch_min = float(pitch_min)
        self.pitch_max = float(pitch_max)
        self.key_timeout = float(key_timeout)
        self.mode = mode

        self.pitch = 0.0
        self.quit = False
        self.cycle_camera = False
        # per-key last_seen timestamps (movement + pitch), and boost flag per key
        self.last_seen = {}
        self.boost = {}
        # latch mode: set of active movement keys
        self.latched = set()
        self.last_compute = None

    # ---- helpers -------------------------------------------------------
    @property
    def speed_scale(self):
        return self.linear_speed / self.base_linear if self.base_linear else 1.0

    def _scale_speed(self, factor):
        self.linear_speed = max(0.1, min(3.0, self.linear_speed * factor))
        self.yaw_rate = self.base_yaw * self.speed_scale

    def stop(self):
        for k in MOVE_KEYS:
            self.last_seen.pop(k, None)
            self.boost.pop(k, None)
        for k in PITCH_KEYS:
            self.last_seen.pop(k, None)
        self.latched.clear()

    # ---- input ---------------------------------------------------------
    def press(self, key, now):
        """Feed one key press at time `now` (seconds)."""
        if key in (ESC, CTRL_C):
            self.quit = True
            self.stop()
            return
        if key == ' ':
            self.stop()
            return
        low = key.lower()
        if low == 't':
            self._scale_speed(1.1)
            return
        if low == 'g':
            self._scale_speed(1.0 / 1.1)
            return
        if low == 'c':
            self.pitch = 0.0
            self.last_seen.pop('r', None)
            self.last_seen.pop('f', None)
            return
        if low == 'v':
            self.cycle_camera = True   # handled by the node (needs gz on PATH), not by the pure logic
            return
        if low in MOVE_KEYS:
            boosted = key.isupper()
            if self.mode == 'latch':
                if low in self.latched and self.boost.get(low, False) == boosted:
                    self.latched.discard(low)
                    self.boost.pop(low, None)
                else:
                    self.latched.add(low)
                    self.boost[low] = boosted
            else:
                self.last_seen[low] = now
                self.boost[low] = boosted
            return
        if low in PITCH_KEYS:
            if self.mode == 'latch':
                # toggle in latch mode as well
                if low in self.latched:
                    self.latched.discard(low)
                else:
                    self.latched.add(low)
                    self.latched.discard('r' if low == 'f' else 'f')
            else:
                self.last_seen[low] = now
            return
        # unknown key: ignore

    def _active(self, key, now):
        if self.mode == 'latch':
            return key in self.latched
        t = self.last_seen.get(key)
        return t is not None and (now - t) < self.key_timeout

    # ---- output --------------------------------------------------------
    def compute(self, now):
        """Return (vx, vy, wz, pitch) for time `now`; integrates pitch since last call."""
        if self.last_compute is None:
            dt = 0.0
        else:
            dt = max(0.0, now - self.last_compute)
        self.last_compute = now

        vx = vy = wz = 0.0
        for k, (ux, uy, uw) in MOVE_KEYS.items():
            if not self._active(k, now):
                continue
            f = self.boost_factor if self.boost.get(k, False) else 1.0
            vx += ux * self.linear_speed * f
            vy += uy * self.linear_speed * f
            wz += uw * self.yaw_rate * f

        pd = 0.0
        for k, sgn in PITCH_KEYS.items():
            if self._active(k, now):
                pd += sgn
        if pd != 0.0 and dt > 0.0:
            self.pitch += pd * self.pitch_rate * dt
        self.pitch = max(self.pitch_min, min(self.pitch_max, self.pitch))
        return vx, vy, wz, self.pitch

    def status(self, vx, vy, wz):
        return ('speed x%.2f (%.2f m/s)  vx %+.2f vy %+.2f wz %+.2f  pitch %+6.1f deg  mode %s   '
                % (self.speed_scale, self.linear_speed, vx, vy, wz,
                   math.degrees(self.pitch), self.mode))


# ---------------------------------------------------------------------------
def selftest():
    def close(a, b, eps=1e-6):
        return abs(a - b) < eps

    s = TeleopState(linear_speed=1.0, boost_factor=2.0, yaw_rate=1.5,
                    pitch_rate=1.0, pitch_min=-0.4363, pitch_max=0.4887,
                    key_timeout=0.5, mode='hold')
    t = 0.0
    s.compute(t)

    # W -> vx = linear_speed
    s.press('w', t)
    vx, vy, wz, p = s.compute(t)
    assert close(vx, 1.0) and close(vy, 0.0) and close(wz, 0.0), (vx, vy, wz)

    # W + Q -> forward + strafe left (diagonal)
    s.press('q', t)
    vx, vy, wz, p = s.compute(t)
    assert close(vx, 1.0) and close(vy, 1.0) and close(wz, 0.0), (vx, vy, wz)

    # uppercase W -> boost
    s.press('W', t)
    vx, vy, wz, p = s.compute(t)
    assert close(vx, 2.0) and close(vy, 1.0), (vx, vy)

    # timeout releases keys
    t += 0.6
    vx, vy, wz, p = s.compute(t)
    assert close(vx, 0.0) and close(vy, 0.0) and close(wz, 0.0), (vx, vy, wz)

    # A -> turn left (yaw +), no translation
    s.press('a', t)
    vx, vy, wz, p = s.compute(t)
    assert close(wz, 1.5) and close(vx, 0.0) and close(vy, 0.0), (vx, vy, wz)
    t += 0.6
    s.compute(t)
    # D -> turn right, E -> strafe right
    s.press('d', t)
    s.press('e', t)
    vx, vy, wz, p = s.compute(t)
    assert close(wz, -1.5) and close(vy, -1.0) and close(vx, 0.0), (vx, vy, wz)
    t += 0.6
    s.compute(t)
    # V flags a camera cycle for the node, no motion
    s.press('v', t)
    assert s.cycle_camera
    s.cycle_camera = False

    # R lowers pitch (nose up = negative), integrates at pitch_rate
    s.press('r', t)
    t += 0.1
    s.press('r', t)
    vx, vy, wz, p = s.compute(t)
    assert close(p, -0.1), p

    # hold R long enough (with repeats) to hit clamp at pitch_min
    for _ in range(20):
        t += 0.1
        s.press('r', t)
        vx, vy, wz, p = s.compute(t)
    assert close(p, -0.4363), p

    # C recenters
    s.press('c', t)
    vx, vy, wz, p = s.compute(t)
    assert close(p, 0.0), p

    # F raises the value (nose down), clamp at pitch_max
    for _ in range(20):
        t += 0.1
        s.press('f', t)
        vx, vy, wz, p = s.compute(t)
    assert close(p, 0.4887), p
    t += 0.6
    s.compute(t)

    # Space zeroes movement, holds pitch
    s.press('w', t)
    s.press('d', t)
    s.press('f', t)
    s.press(' ', t)
    vx, vy, wz, p = s.compute(t)
    assert close(vx, 0.0) and close(vy, 0.0) and close(wz, 0.0), (vx, vy, wz)
    assert close(p, 0.4887), p

    # T scales linear_speed x1.1 and yaw_rate proportionally
    s.press('t', t)
    assert close(s.linear_speed, 1.1), s.linear_speed
    assert close(s.yaw_rate, 1.65), s.yaw_rate
    s.press('w', t)
    vx, vy, wz, p = s.compute(t)
    assert close(vx, 1.1), vx
    # G scales back
    s.press('g', t)
    assert close(s.linear_speed, 1.0), s.linear_speed
    # clamp at 3.0 and 0.1
    for _ in range(40):
        s.press('t', t)
    assert close(s.linear_speed, 3.0), s.linear_speed
    for _ in range(80):
        s.press('g', t)
    assert close(s.linear_speed, 0.1), s.linear_speed

    # latch mode: press toggles, space clears
    l = TeleopState(mode='latch')
    l.compute(0.0)
    l.press('w', 0.0)
    vx, vy, wz, p = l.compute(5.0)   # long after press, still active
    assert close(vx, 1.0), vx
    l.press('w', 5.0)                # toggle off
    vx, vy, wz, p = l.compute(5.0)
    assert close(vx, 0.0), vx
    l.press('Q', 5.0)                # boosted strafe left
    l.press('a', 5.0)                # turn left
    vx, vy, wz, p = l.compute(6.0)
    assert close(vy, 2.0) and close(wz, 1.5), (vy, wz)
    l.press(' ', 6.0)
    vx, vy, wz, p = l.compute(6.0)
    assert close(vy, 0.0) and close(wz, 0.0), (vy, wz)

    # Esc sets quit and stops
    s.press(ESC, t)
    assert s.quit
    vx, vy, wz, p = s.compute(t)
    assert close(vx, 0.0), vx

    print('PASS')
    return 0


# ---------------------------------------------------------------------------
def build_argparser():
    ap = argparse.ArgumentParser(description='Sentry WASD teleop', add_help=True)
    ap.add_argument('--linear-speed', type=float, default=None)
    ap.add_argument('--boost-factor', type=float, default=None)
    ap.add_argument('--yaw-rate', type=float, default=None)
    ap.add_argument('--pitch-rate', type=float, default=None)
    ap.add_argument('--pitch-min', type=float, default=None)
    ap.add_argument('--pitch-max', type=float, default=None)
    ap.add_argument('--key-timeout', type=float, default=None)
    ap.add_argument('--mode', choices=['hold', 'latch'], default=None)
    ap.add_argument('--rate', type=float, default=None)
    ap.add_argument('--selftest', action='store_true', help='run logic self-test (no tty, no ROS)')
    return ap


DEFAULTS = dict(linear_speed=1.0, boost_factor=2.0, yaw_rate=1.5, pitch_rate=1.0,
                pitch_min=-0.4363, pitch_max=0.4887, key_timeout=0.5, mode='hold', rate=30.0)


class TeleopNode(Node):
    def __init__(self, cli):
        super().__init__('wasd_teleop')
        cfg = {}
        for name, default in DEFAULTS.items():
            self.declare_parameter(name, default)
            v = self.get_parameter(name).value
            cli_v = getattr(cli, name, None)
            cfg[name] = cli_v if cli_v is not None else v
        self.cfg = cfg
        self.rate_hz = float(cfg.pop('rate'))
        self.state = TeleopState(**cfg)
        self.pub_twist = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_pitch = self.create_publisher(Float64, '/gimbal/pitch_cmd', 10)

    def publish(self, vx, vy, wz, pitch):
        tw = Twist()
        tw.linear.x = float(vx)
        tw.linear.y = float(vy)
        tw.angular.z = float(wz)
        self.pub_twist.publish(tw)
        m = Float64()
        m.data = float(pitch)
        self.pub_pitch.publish(m)


def read_keys(fd, timeout):
    """Return list of key strings available on fd within timeout (non-blocking)."""
    r, _, _ = select.select([fd], [], [], timeout)
    if not r:
        return []
    data = os.read(fd, 64)
    try:
        text = data.decode('utf-8', errors='ignore')
    except Exception:
        return []
    keys = []
    i = 0
    while i < len(text):
        ch = text[i]
        if ch == ESC and i + 1 < len(text):
            # escape sequence (arrow keys etc.): swallow it
            i = len(text)
            break
        keys.append(ch)
        i += 1
    return keys


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    ap = build_argparser()
    cli, ros_args = ap.parse_known_args(argv)

    if cli.selftest:
        return selftest()

    if not HAVE_ROS:
        print('rclpy not available: source a ROS 2 environment (or use --selftest)', file=sys.stderr)
        return 1

    import termios
    import tty

    if not sys.stdin.isatty():
        print('stdin is not a tty; run from a terminal (or use --selftest)', file=sys.stderr)
        return 1

    rclpy.init(args=[sys.argv[0]] + ros_args)
    node = TeleopNode(cli)
    st = node.state
    print(KEYMAP_TEXT)
    print('mode: %s   rate: %.0f Hz   linear %.2f m/s  yaw %.2f rad/s  boost x%.1f'
          % (st.mode, node.rate_hz, st.linear_speed, st.yaw_rate, st.boost_factor))
    if st.mode == 'hold':
        print("hint: `xset r rate 200 30` makes keyboard autorepeat faster for a smoother feel;"
              " use --mode latch over SSH without autorepeat.")
    print()

    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    period = 1.0 / node.rate_hz
    try:
        tty.setraw(fd)
        next_t = time.monotonic()
        while rclpy.ok() and not st.quit:
            now = time.monotonic()
            wait = max(0.0, next_t - now)
            for k in read_keys(fd, wait):
                st.press(k, time.monotonic())
            if st.cycle_camera:
                st.cycle_camera = False
                _cycle_chase_cam()
            now = time.monotonic()
            if now >= next_t:
                next_t += period
                if next_t < now:
                    next_t = now + period
                vx, vy, wz, pitch = st.compute(now)
                node.publish(vx, vy, wz, pitch)
                sys.stdout.write('\r' + st.status(vx, vy, wz))
                sys.stdout.flush()
                rclpy.spin_once(node, timeout_sec=0.0)
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        try:
            node.publish(0.0, 0.0, 0.0, st.pitch)
            time.sleep(0.05)
        except Exception:
            pass
        sys.stdout.write('\n')
        try:
            node.destroy_node()
            rclpy.shutdown()
        except Exception:
            pass
    return 0


if __name__ == '__main__':
    sys.exit(main())
