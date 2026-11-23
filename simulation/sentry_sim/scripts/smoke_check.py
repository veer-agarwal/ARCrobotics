#!/usr/bin/env python3
"""Acceptance check for a running sentry_sim: clock, topic rates, TF tree, real-time factor and
use_sim_time on every node. Prints one PASS/FAIL line per check and exits 1 on any failure.

  ros2 run sentry_sim smoke_check.py                         # defaults below
  ros2 run sentry_sim smoke_check.py --min-rtf 0.5 --duration 20
  ros2 run sentry_sim smoke_check.py --rate /odin1/cloud_raw=10 --rate /robot/odometry=50

Rates are measured against simulation time (/clock), so they are the rates the simulated
sensors produce whatever the real-time factor is. The real-time factor is measured separately as
sim seconds per wall second over the same window. Messages are received serialized (raw) and never
decoded, so a 1.4 MB point cloud costs nothing to count.

The default TF edges follow the robot that is running: with the auto-aim gimbal (gimbal_yaw_link in
the tree) pitch_link's parent is gimbal_yaw_link instead of turret_link (AIM_GIMBAL_TF_EDGES).

scripts/smoke_test.sh wraps this for the Docker containers and native installs.
"""
import argparse
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rcl_interfaces.srv import GetParameters
from rosgraph_msgs.msg import Clock
from rosidl_runtime_py.utilities import get_message
from tf2_msgs.msg import TFMessage

DEFAULT_RATES = {
    '/odin1/cloud_raw': 10.0,
    '/odin1/imu': 400.0,
    '/robot/odometry': 50.0,
    '/joint_states': 100.0,
}

# Parent -> child edges of the sim TF tree (see docs/simulation/ODIN1_SIM.md).
DEFAULT_TF_EDGES = [
    ('odom', 'base_footprint'),
    ('base_footprint', 'turret_link'),
    ('turret_link', 'pitch_link'),
    ('turret_link', 'odin1_link'),
    ('odin1_link', 'lidar'),
    ('odin1_link', 'imu'),
]

# The same tree with the auto-aim gimbal (sim.launch.py aim_gimbal:=true, used by the auto-aim sim's
# gimbal_mode:=tracking): its yaw joint puts gimbal_yaw_link between turret_link and pitch_link. Every
# other edge, the odometry and Odin1 ones included, is the same.
AIM_GIMBAL_TF_EDGES = [
    ('odom', 'base_footprint'),
    ('base_footprint', 'turret_link'),
    ('turret_link', 'gimbal_yaw_link'),
    ('gimbal_yaw_link', 'pitch_link'),
    ('turret_link', 'odin1_link'),
    ('odin1_link', 'lidar'),
    ('odin1_link', 'imu'),
]


def default_tf_edges(edges_seen):
    """The default edges for the tree that is running: AIM_GIMBAL_TF_EDGES when the TF seen so far
    has a gimbal_yaw_link (child -> parents map), else DEFAULT_TF_EDGES. Either way every edge is
    checked as a direct parent -> child edge."""
    return AIM_GIMBAL_TF_EDGES if 'gimbal_yaw_link' in edges_seen else DEFAULT_TF_EDGES

# Short-lived or tool nodes whose use_sim_time does not affect the simulation.
IGNORED_NODE_PREFIXES = ('_ros2cli', 'launch_ros', 'transform_listener_impl', 'spawn_sentry',
                         'smoke_check')
# Nodes that run on wall time on purpose; either value passes.
#   fake_referee: an injected test-state heartbeat whose consumers expire it by
#     monotonic wall time (sentry_sim/autonomy.py referee_actions).
#   mcu_velocity_adapter: the production adapter's freshness limits are wall
#     clock; ArcSim moves it to sim time only in navigation runs.
WALL_CLOCK_NODES = {'fake_referee', 'mcu_velocity_adapter'}


def parse_rate(text):
    topic, _, hz = text.partition('=')
    if not topic.startswith('/') or not hz:
        raise argparse.ArgumentTypeError(f'expected /topic=HZ, got {text!r}')
    return topic, float(hz)


def parse_edge(text):
    parent, _, child = text.partition(':')
    if not parent or not child:
        raise argparse.ArgumentTypeError(f'expected parent:child, got {text!r}')
    return parent, child


class SmokeCheck(Node):
    def __init__(self):
        super().__init__('smoke_check')
        self.sim_time = None
        self.counts = {}
        self.window_open = False
        self.edges = {}
        self.create_subscription(Clock, '/clock', self._on_clock,
                                 QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(TFMessage, '/tf', self._on_tf, QoSProfile(depth=100))
        self.create_subscription(
            TFMessage, '/tf_static', self._on_tf,
            QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def _on_clock(self, msg):
        self.sim_time = msg.clock.sec + msg.clock.nanosec * 1e-9

    def _on_tf(self, msg):
        for transform in msg.transforms:
            child = transform.child_frame_id.lstrip('/')
            parent = transform.header.frame_id.lstrip('/')
            self.edges.setdefault(child, set()).add(parent)

    def count_topic(self, topic, type_name):
        self.counts[topic] = 0

        def on_message(_raw, topic=topic):
            if self.window_open:
                self.counts[topic] += 1

        self.create_subscription(get_message(type_name), topic, on_message,
                                 QoSProfile(depth=10), raw=True)

    def topic_type(self, topic):
        for name, types in self.get_topic_names_and_types():
            if name == topic and types:
                return types[0]
        return None

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def spin_until(self, predicate, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if predicate():
                return True
            rclpy.spin_once(self, timeout_sec=0.1)
        return predicate()

    def use_sim_time_of(self, full_name):
        client = self.create_client(GetParameters, f'{full_name}/get_parameters')
        try:
            if not client.wait_for_service(timeout_sec=2.0):
                return None
            future = client.call_async(GetParameters.Request(names=['use_sim_time']))
            if not self.spin_until(future.done, 3.0) or future.result() is None:
                return None
            values = future.result().values
            return bool(values and values[0].bool_value)
        finally:
            self.destroy_client(client)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--wait', type=float, default=120.0,
                        help='seconds to wait for /clock and the topics to appear (default 120)')
    parser.add_argument('--duration', type=float, default=10.0,
                        help='measurement window in wall seconds (default 10)')
    parser.add_argument('--warmup', type=float, default=5.0,
                        help='wall seconds to let the simulation settle before measuring (default 5)')
    parser.add_argument('--min-rtf', type=float, default=0.8,
                        help='minimum real-time factor (default 0.8)')
    parser.add_argument('--tolerance', type=float, default=0.15,
                        help='allowed relative rate error (default 0.15)')
    parser.add_argument('--rate', type=parse_rate, action='append',
                        help='/topic=HZ to check instead of the defaults (repeatable)')
    parser.add_argument('--tf', type=parse_edge, action='append',
                        help='parent:child TF edge to require instead of the defaults (repeatable)')
    parser.add_argument('--skip-param-check', action='store_true',
                        help='do not query use_sim_time on the running nodes')
    args, _ros_args = parser.parse_known_args()

    rates = dict(args.rate) if args.rate else dict(DEFAULT_RATES)

    rclpy.init()
    node = SmokeCheck()
    results = []

    def report(ok, name, detail):
        results.append(ok)
        print(f"{'PASS' if ok else 'FAIL'}  {name:<36} {detail}", flush=True)

    # ---- /clock -------------------------------------------------------------------------------
    if not node.spin_until(lambda: node.sim_time is not None, args.wait):
        report(False, '/clock', f'no message within {args.wait:.0f} s; is the simulation running '
                                'on this ROS_DOMAIN_ID?')
        node.destroy_node()
        rclpy.shutdown()
        return 1
    report(True, '/clock', f'sim time {node.sim_time:.2f} s')

    # ---- discover the topic types, then count raw messages ------------------------------------
    deadline = time.monotonic() + args.wait
    missing = []
    for topic in rates:
        type_name = None
        while type_name is None and time.monotonic() < deadline:
            type_name = node.topic_type(topic)
            if type_name is None:
                node.spin_for(0.5)
        if type_name is None:
            missing.append(topic)
        else:
            node.count_topic(topic, type_name)
    # Let the subscriptions match and the world finish loading before opening the window.
    node.spin_for(max(args.warmup, 1.0))

    wall_start, sim_start = time.monotonic(), node.sim_time
    node.window_open = True
    node.spin_for(args.duration)
    node.window_open = False
    wall_elapsed, sim_elapsed = time.monotonic() - wall_start, node.sim_time - sim_start

    rtf = sim_elapsed / wall_elapsed if wall_elapsed > 0 else 0.0
    report(rtf >= args.min_rtf, 'real-time factor',
           f'{rtf:.2f} (minimum {args.min_rtf:.2f}; {sim_elapsed:.1f} sim s in {wall_elapsed:.1f} wall s)')

    for topic, expected in rates.items():
        if topic in missing:
            report(False, topic, 'topic not advertised')
            continue
        measured = node.counts[topic] / sim_elapsed if sim_elapsed > 0 else 0.0
        error = abs(measured - expected) / expected
        report(error <= args.tolerance, topic,
               f'{measured:.1f} Hz sim time (expected {expected:g} +/- {args.tolerance:.0%})')

    # ---- TF tree ------------------------------------------------------------------------------
    # Without --tf, the expected tree follows the robot model that is running (default_tf_edges).
    edges = args.tf if args.tf else default_tf_edges(node.edges)
    if not args.tf and edges is AIM_GIMBAL_TF_EDGES:
        print('INFO  tf tree: auto-aim gimbal (gimbal_yaw_link present), so pitch_link hangs under '
              'gimbal_yaw_link', flush=True)
    for parent, child in edges:
        parents = node.edges.get(child, set())
        if parent in parents and len(parents) == 1:
            report(True, f'tf {parent} -> {child}', 'present')
        elif parent in parents:
            report(False, f'tf {parent} -> {child}',
                   f'{child} has more than one parent: {sorted(parents)}')
        else:
            report(False, f'tf {parent} -> {child}',
                   f'missing; {child} parents seen: {sorted(parents) or "none"}')

    # ---- use_sim_time on every node -----------------------------------------------------------
    if not args.skip_param_check:
        for name, namespace in sorted(node.get_node_names_and_namespaces()):
            if name.startswith(IGNORED_NODE_PREFIXES):
                continue
            full_name = (namespace.rstrip('/') + '/' + name) if namespace != '/' else '/' + name
            value = node.use_sim_time_of(full_name)
            if value is None:
                print(f'SKIP  {"use_sim_time " + full_name:<36} parameter service did not answer',
                      flush=True)
            elif name in WALL_CLOCK_NODES:
                report(True, f'use_sim_time {full_name}',
                       ('true' if value else 'false') + ' (wall time by design)')
            else:
                report(value, f'use_sim_time {full_name}', 'true' if value else 'false')

    node.destroy_node()
    rclpy.shutdown()
    failed = results.count(False)
    print(f'SMOKE TEST {"PASSED" if failed == 0 else "FAILED"}: '
          f'{len(results) - failed} passed, {failed} failed', flush=True)
    return 0 if failed == 0 else 1


if __name__ == '__main__':
    sys.exit(main())
