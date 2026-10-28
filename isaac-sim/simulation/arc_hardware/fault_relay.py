#!/usr/bin/env python3
"""ArcSim fault relay: republishes simulated hardware topics on their real names
with injected faults (faults.Channel). Started by ./arc only when a scenario's
`faults` block turns a channel on; otherwise the simulator publishes the real
names directly and this node does not exist.

    python3 fault_relay.py --config '{"lidar": {"dropout": 0.3}, ...}' [--seed 0]

Each channel reads its source (bridged under /arc/raw, or the production
topic the simulated hardware would consume) and writes the topic the consumer
reads. It never subscribes to truth topics and never changes production code.
"""
import argparse
import collections
import copy
import json
import math
import os
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from faults import Channel  # noqa: E402

# channel: (message type, source topic, destination topic). The ./arc backend
# moves each source there (raw_sensor_topics, aim_command_topic,
# chassis_cmd_topic) when the channel is on.
CHANNELS = {
    'lidar': ('sensor_msgs.msg.PointCloud2', '/arc/raw/odin1/cloud_raw', '/odin1/cloud_raw'),
    'imu': ('sensor_msgs.msg.Imu', '/arc/raw/odin1/imu', '/odin1/imu'),
    'odometry': ('nav_msgs.msg.Odometry', '/arc/raw/robot/odometry', '/robot/odometry'),
    'camera': ('sensor_msgs.msg.Image', '/arc/raw/camera/image', '/camera/image'),
    'aim_command': ('cv_auto_aim_interfaces.msg.AimSolution', '/aim_solution',
                    '/arc/faults/aim_solution'),
    'chassis_command': ('geometry_msgs.msg.Twist', '/arc/faults/cmd_vel_in', '/arc/faults/cmd_vel'),
}


def message_type(dotted):
    module, name = dotted.rsplit('.', 1)
    return getattr(__import__(module, fromlist=[name]), name)


def stamp_of(message, now):
    header = getattr(message, 'header', None)
    return header.stamp if header is not None else now.to_msg()


class FaultRelay(Node):
    def __init__(self, config, seed, chassis_source):
        super().__init__('arc_fault_relay',
                         parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.queue = collections.deque()
        self.channels = {}
        self.last = {}
        for name, settings in config.items():
            dotted, source, destination = CHANNELS[name]
            if name == 'chassis_command':
                source = chassis_source
            channel = Channel(name, settings, seed)
            kind = message_type(dotted)
            qos = qos_profile_sensor_data if name in ('lidar', 'imu', 'camera') else 10
            publisher = self.create_publisher(kind, destination, qos)
            self.create_subscription(kind, source,
                                     lambda m, n=name: self.received(n, m), qos)
            self.channels[name] = (channel, publisher)
            self.get_logger().warning(f'FAULT INJECTION {name}: {source} -> {destination} {settings}')
        self.create_timer(0.002, self.deliver)
        self.create_timer(5.0, self.report)

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def received(self, name, message):
        channel, _ = self.channels[name]
        now = self.now_s()
        due = channel.admit(now)
        if due is None:
            return
        if channel.frozen(now):
            if name not in self.last:
                self.last[name] = copy.deepcopy(message)
            frozen = copy.deepcopy(self.last[name])
            if hasattr(frozen, 'header'):
                frozen.header.stamp = stamp_of(message, self.get_clock().now())
            message = frozen
        else:
            self.last[name] = message
            message = self.noisy(name, channel, message)
        self.queue.append((due, name, message))

    def noisy(self, name, channel, message):
        if name == 'odometry' and (channel.noise_m or channel.noise_rad):
            message = copy.deepcopy(message)
            pose = message.pose.pose
            pose.position.x += channel.position_noise()
            pose.position.y += channel.position_noise()
            if channel.noise_rad:
                q = pose.orientation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                yaw += channel.heading_noise()
                q.x, q.y, q.z, q.w = 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)
        elif name == 'lidar' and channel.noise_m:
            import numpy as np
            offsets = {f.name: f.offset for f in message.fields}
            if {'x', 'y', 'z'} <= set(offsets) and message.point_step:
                message = copy.deepcopy(message)
                data = np.frombuffer(bytes(message.data), dtype=np.uint8).copy()
                count = len(data) // message.point_step
                rows = data[:count * message.point_step].reshape(count, message.point_step)
                for axis in 'xyz':
                    view = rows[:, offsets[axis]:offsets[axis] + 4].copy().view(np.float32)
                    view += np.float32(channel.noise_m) * np.random.default_rng(
                        channel.rng.randrange(1 << 30)).standard_normal(view.shape).astype(np.float32)
                    rows[:, offsets[axis]:offsets[axis] + 4] = view.view(np.uint8)
                message.data = data.tobytes()
        return message

    def deliver(self):
        now = self.now_s()
        keep = collections.deque()
        while self.queue:
            due, name, message = self.queue.popleft()
            if due <= now:
                self.channels[name][1].publish(message)
            else:
                keep.append((due, name, message))
        self.queue = keep

    def report(self):
        for channel, _ in self.channels.values():
            self.get_logger().info('FAULTS ' + json.dumps(channel.summary()))


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--config', required=True, help='JSON: {channel: settings}')
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--chassis-source', default='/cmd_vel')
    args, _ = parser.parse_known_args()
    config = json.loads(args.config)
    unknown = set(config) - set(CHANNELS)
    if unknown:
        raise SystemExit(f'unknown fault channels: {sorted(unknown)}')
    rclpy.init()
    node = FaultRelay(config, args.seed, args.chassis_source)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
