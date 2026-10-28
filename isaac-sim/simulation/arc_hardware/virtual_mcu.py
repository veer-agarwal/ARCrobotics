#!/usr/bin/env python3
"""ArcSim virtual MCU: the Sentry's MCU radar PTY, simulated (chassis: mcu).

Creates a pseudo-terminal, links its device path to --link (default
/tmp/arc_mcu_radar) for the production mcu_velocity_adapter.py, decodes its
frames with vmcu.VirtualMcu (framing from the production codec), echoes A6
frames back, and publishes the executed body velocity for the simulated motor
layer (swerve_controller.py, launched with chassis_cmd_topic). It replaces the
MCU and its motor drivers; it never touches production code.

    python3 virtual_mcu.py --protocol-dir DIR [--link /tmp/arc_mcu_radar]
        [--out /arc/vmcu/cmd_vel] [--rate 50] [--wire-signs 1,-1,1]
        [--echo-signs -1,-1,1] [--angular-scale 15000] [--actuator-delay 0]
"""
import argparse
import collections
import os
import pty
import select
import sys
import threading
import time
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from vmcu import VirtualMcu  # noqa: E402


def signs(text):
    values = tuple(float(v) for v in text.split(','))
    if len(values) != 3 or any(v not in (-1.0, 1.0) for v in values):
        raise argparse.ArgumentTypeError('three signs, each -1 or 1')
    return values


class VirtualMcuNode(Node):
    def __init__(self, args, protocol):
        super().__init__('arc_virtual_mcu',
                         parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.mcu = VirtualMcu(protocol, args.wire_signs, args.echo_signs, args.angular_scale)
        self.master, slave = pty.openpty()
        tty.setraw(slave)
        self.slave_name = os.ttyname(slave)
        tmp = args.link + '.tmp'
        if os.path.lexists(tmp):
            os.remove(tmp)
        os.symlink(self.slave_name, tmp)
        os.replace(tmp, args.link)
        self._slave_fd = slave                 # kept open so the PTY never hangs up
        self.lock = threading.Lock()
        self.delay = max(0.0, args.actuator_delay)
        self.pending = collections.deque()     # (due wall time, command)
        self.executed = (0.0, 0.0, 0.0)
        self.publisher = self.create_publisher(Twist, args.out, 10)
        self.create_timer(1.0 / args.rate, self.publish)
        threading.Thread(target=self.serve, daemon=True).start()
        self.get_logger().info(f'virtual MCU on {self.slave_name} (linked as {args.link}); '
                               f'motor command on {args.out}; actuator delay {self.delay:.3f} s')

    def serve(self):
        while rclpy.ok():
            ready, _, _ = select.select([self.master], [], [], 0.1)
            if not ready:
                continue
            try:
                data = os.read(self.master, 4096)
            except OSError:
                time.sleep(0.05)
                continue
            with self.lock:
                echoes = self.mcu.feed(data)
                self.pending.append((time.monotonic() + self.delay, self.mcu.command))
            for frame in echoes:
                os.write(self.master, frame)

    def publish(self):
        now = time.monotonic()
        with self.lock:
            while self.pending and self.pending[0][0] <= now:
                self.executed = self.pending.popleft()[1]
            vx, vy, wz = self.executed
        message = Twist()
        message.linear.x, message.linear.y, message.angular.z = float(vx), float(vy), float(wz)
        self.publisher.publish(message)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--protocol-dir', required=True,
                        help='directory of the production mcu_velocity_protocol.py')
    parser.add_argument('--link', default='/tmp/arc_mcu_radar')
    parser.add_argument('--out', default='/arc/vmcu/cmd_vel')
    parser.add_argument('--rate', type=float, default=50.0)
    parser.add_argument('--wire-signs', type=signs, default=(1.0, -1.0, 1.0))
    parser.add_argument('--echo-signs', type=signs, default=(-1.0, -1.0, 1.0))
    parser.add_argument('--angular-scale', type=float, default=15000.0)
    parser.add_argument('--actuator-delay', type=float, default=0.0)
    args, _ = parser.parse_known_args()
    sys.path.insert(0, args.protocol_dir)
    import mcu_velocity_protocol as protocol
    rclpy.init()
    node = VirtualMcuNode(args, protocol)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
