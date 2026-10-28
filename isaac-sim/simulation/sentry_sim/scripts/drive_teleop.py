#!/usr/bin/env python3
"""WASD keyboard driving for the simulated Sentry (run-sim.sh drive, run-autoaim.sh drive).

Publishes geometry_msgs/Twist on cmd_vel (resolves to /cmd_vel; remap it, e.g. to /aim_target/cmd_vel
for run-autoaim.sh drive-target) at a fixed rate, ramping towards the keys held so the swerve modules
are not jerked.

Keys
    W / S        forward / back              (linear.x)
    A / D        strafe left / right         (linear.y)
    Q / E        rotate left / right         (angular.z, counter-clockwise / clockwise)
    Shift+key    boost (x boost_factor)
    Space        stop now
    + / -        speed scale up / down (0.25 steps, 0.25 .. 3)
    C            chase camera <-> free camera in the Gazebo GUI (chase_cam.py --toggle)
    Esc / Ctrl-C quit (publishes zero first); so does closing the terminal

A key counts as held while the terminal's autorepeat keeps sending it: initial_hold_s after the first
press (covers the autorepeat delay), then repeat_hold_s after each repeat.

Options: --linear-speed 1.0 --yaw-rate 1.5 --boost 2.0 --linear-accel 2.0 --yaw-accel 6.0 --rate 30
"""
import argparse
import fcntl
import signal
import math
import os
import select
import subprocess
import sys
import time

KEYMAP = """Sentry drive (cmd_vel {topic})
  W/S forward/back   A/D strafe left/right   Q/E rotate left/right
  Shift+key boost    Space stop   +/- speed   C chase/free camera   Esc quit
"""

# key -> (axis index, sign); axes: 0 linear.x, 1 linear.y, 2 angular.z
MOTION_KEYS = {'w': (0, 1.0), 's': (0, -1.0), 'a': (1, 1.0), 'd': (1, -1.0), 'q': (2, 1.0), 'e': (2, -1.0)}


class DriveLogic:
    """Key state and ramped velocity, without a terminal or ROS (tested in test/test_drive_teleop.py)."""

    def __init__(self, linear_speed=1.0, yaw_rate=1.5, boost=2.0, linear_accel=2.0, yaw_accel=6.0,
                 initial_hold_s=0.6, repeat_hold_s=0.15):
        self.base = (linear_speed, linear_speed, yaw_rate)
        self.accel = (linear_accel, linear_accel, yaw_accel)
        self.boost = boost
        self.initial_hold_s = initial_hold_s
        self.repeat_hold_s = repeat_hold_s
        self.scale = 1.0
        self.keys = {}               # key -> (last press time, repeating, boosted)
        self.velocity = [0.0, 0.0, 0.0]

    def press(self, char, now):
        """Handle one character. Returns 'quit', 'camera' or None."""
        if char in ('\x1b', '\x03'):
            return 'quit'
        if char == ' ':
            self.keys.clear()
            self.velocity = [0.0, 0.0, 0.0]
        elif char in ('+', '='):
            self.scale = min(3.0, self.scale + 0.25)
        elif char in ('-', '_'):
            self.scale = max(0.25, self.scale - 0.25)
        elif char in ('c', 'C'):
            return 'camera'
        elif char.lower() in MOTION_KEYS:
            key = char.lower()
            previous = self.keys.get(key)
            repeating = previous is not None and now - previous[0] < self.initial_hold_s
            self.keys[key] = (now, repeating, char.isupper())
        return None

    def target(self, now):
        """Velocity the held keys ask for: opposite keys cancel; boost if any held key is shifted."""
        target = [0.0, 0.0, 0.0]
        for key, (last, repeating, boosted) in list(self.keys.items()):
            if now - last > (self.repeat_hold_s if repeating else self.initial_hold_s):
                del self.keys[key]
                continue
            axis, sign = MOTION_KEYS[key]
            target[axis] += sign * self.base[axis] * self.scale * (self.boost if boosted else 1.0)
        return target

    def step(self, now, dt):
        """Move the published velocity towards the target at the acceleration limits; returns it."""
        for axis, goal in enumerate(self.target(now)):
            limit = self.accel[axis] * dt
            self.velocity[axis] += max(-limit, min(limit, goal - self.velocity[axis]))
        return tuple(self.velocity)


def toggle_camera():
    """chase_cam.py lives next to this script (installed lib dir or source scripts/)."""
    script = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'chase_cam.py')
    try:
        subprocess.Popen([sys.executable, script, '--toggle'], stdout=subprocess.DEVNULL,
                         stderr=subprocess.DEVNULL, start_new_session=True)
    except OSError:
        pass


def main():
    import rclpy
    from rclpy.utilities import remove_ros_args
    from geometry_msgs.msg import Twist

    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--linear-speed', type=float, default=1.0)
    parser.add_argument('--yaw-rate', type=float, default=1.5)
    parser.add_argument('--boost', type=float, default=2.0)
    parser.add_argument('--linear-accel', type=float, default=2.0)
    parser.add_argument('--yaw-accel', type=float, default=6.0)
    parser.add_argument('--rate', type=float, default=30.0)
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    if not sys.stdin.isatty():
        print('drive_teleop.py needs an interactive terminal (run it with docker exec -it / a terminal).',
              file=sys.stderr)
        return 1

    import termios
    import tty
    ownership = open(f'/tmp/arc_operator_{os.environ.get("ROS_DOMAIN_ID", "0")}.lock', 'a')
    try:
        fcntl.flock(ownership, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        print('Another ArcSim controller owns driving; close it first.', file=sys.stderr)
        return 1
    ownership.seek(0)
    ownership.truncate()
    ownership.write(str(os.getpid()))
    ownership.flush()
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(args=sys.argv, signal_handler_options=SignalHandlerOptions.NO)
    stopping = False
    def stop_on_signal(signum, frame):
        nonlocal stopping
        stopping = True
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, stop_on_signal)
    node = rclpy.create_node('drive_teleop')
    pub = node.create_publisher(Twist, 'cmd_vel', 10)
    logic = DriveLogic(args.linear_speed, args.yaw_rate, args.boost, args.linear_accel, args.yaw_accel)
    fd = sys.stdin.fileno()
    saved = termios.tcgetattr(fd)
    print(KEYMAP.format(topic=pub.topic_name), flush=True)

    def publish(v):
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = v
        pub.publish(msg)

    period = 1.0 / args.rate
    last = time.monotonic()
    shown = None
    try:
        tty.setcbreak(fd)
        while rclpy.ok() and not stopping:
            ready, _, _ = select.select([fd], [], [], period)
            now = time.monotonic()
            if ready:
                try:
                    data = os.read(fd, 64).decode(errors='ignore')
                except OSError:
                    data = ''
                if not data:      # end of input: the terminal or docker exec client went away
                    break
                if data.startswith('\x1b') and len(data) > 1:
                    continue      # an arrow / function key escape sequence, not Esc
                action = None
                for char in data:
                    action = logic.press(char, now) or action
                if action == 'quit':
                    break
                if action == 'camera':
                    toggle_camera()
            if now - last >= period:
                v = logic.step(now, now - last)
                last = now
                publish(v)
                status = (f'\rvx {v[0]:+.2f}  vy {v[1]:+.2f}  wz {v[2]:+.2f}  speed x{logic.scale:.2f}   ')
                if status != shown:
                    sys.stdout.write(status)
                    sys.stdout.flush()
                    shown = status
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(3):
            publish((0.0, 0.0, 0.0))
            time.sleep(0.02)
        termios.tcsetattr(fd, termios.TCSADRAIN, saved)
        print('\nstopped', flush=True)
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
