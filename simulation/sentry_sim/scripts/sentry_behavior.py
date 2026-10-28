#!/usr/bin/env python3
"""Production-review candidate connecting mission decisions to Nav2 and Type C.

The production mission manager owns referee policy. This node only maps its
symbolic output onto configured poses, Nav2 actions, and optional gimbal sweep
commands. It contains no referee thresholds or simulator state.
"""
import json
import math
import sys

import rclpy
import yaml
from cv_auto_aim_interfaces.msg import AimSolution
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose, Spin
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


ACTIVE = 'APPROACH_OBJECTIVE'
RECOVER = 'RECOVER_HOME'
STOPPED = {'DISABLED', 'FAULT_DUPLICATE_SOURCE', 'WAITING_FOR_STATE',
           'FAULT_STALE_STATE', 'STANDBY'}


def load_behavior(path):
    with open(path, encoding='utf-8') as stream:
        data = yaml.safe_load(stream)
    if not isinstance(data, dict) or set(data) != {'frame', 'patrol', 'homes', 'spin', 'sweep'}:
        raise ValueError('behavior config needs exactly frame, patrol, homes, spin, sweep')
    if not isinstance(data['patrol'], list) or not data['patrol']:
        raise ValueError('patrol must contain at least one pose')
    poses = data['patrol'] + list(data['homes'].values())
    for pose in poses:
        if set(pose) != {'x', 'y', 'yaw'} or not all(
                isinstance(pose[k], (int, float)) and not isinstance(pose[k], bool)
                and math.isfinite(pose[k]) for k in ('x', 'y', 'yaw')):
            raise ValueError('every behavior pose needs finite x, y and yaw')
    if set(data['homes']) != {'red', 'blue'}:
        raise ValueError('homes must define red and blue')
    return data


class SentryBehavior(Node):
    def __init__(self):
        super().__init__('sentry_behavior')
        self.declare_parameter('config_file', '')
        self.declare_parameter('config_source', '')
        self.declare_parameter('team', 'red')
        self.declare_parameter('publish_aim', True)
        path = self.get_parameter('config_file').value
        self.config = load_behavior(path)
        self.team = self.get_parameter('team').value
        if self.team not in ('red', 'blue'):
            raise ValueError('team must be red or blue')

        retained = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_pub = self.create_publisher(String, '/behavior/state', retained)
        self.aim_pub = (self.create_publisher(AimSolution, '/aim_solution', 10)
                        if self.get_parameter('publish_aim').value else None)
        self.nav = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.spin = ActionClient(self, Spin, '/spin')
        self.create_subscription(String, '/mission/state', self.on_mission, retained)

        self.mission = 'WAITING_FOR_STATE'
        self.mode = 'stopped'
        self.goal_name = None
        self.goal_handle = None
        self.spin_handle = None
        self.generation = 0
        self.patrol_index = 0
        self.spin_done = set()
        self.retry_timer = None
        sweep_hz = float(self.config['sweep']['rate_hz'])
        if not 0.1 <= sweep_hz <= 20.0:
            raise ValueError('sweep.rate_hz must be from 0.1 through 20')
        self.create_timer(1.0 / sweep_hz, self.sweep_tick)
        self.publish_state('waiting for production mission state')

    def publish_state(self, detail=''):
        msg = String()
        msg.data = json.dumps({'mission': self.mission, 'mode': self.mode,
                               'goal': self.goal_name, 'patrol_index': self.patrol_index,
                               'config': self.get_parameter('config_source').value,
                               'detail': detail}, separators=(',', ':'))
        self.state_pub.publish(msg)

    def cancel_motion(self, detail):
        self.generation += 1
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
            self.goal_handle = None
        if self.spin_handle is not None:
            self.spin_handle.cancel_goal_async()
            self.spin_handle = None
        self.mode, self.goal_name = 'stopped', None
        self.publish_state(detail)

    def on_mission(self, msg):
        decision = msg.data.strip()
        if decision == self.mission:
            return
        self.mission = decision
        if decision in STOPPED:
            self.cancel_motion('mission is fail-closed; Nav2 goal canceled')
        elif decision == RECOVER:
            self.start_pose('home_' + self.team, self.config['homes'][self.team], 'retreat')
        elif decision == ACTIVE:
            self.patrol_index = 0
            self.start_patrol()
        else:
            self.cancel_motion('unknown mission decision')

    def pose(self, values):
        msg = PoseStamped()
        msg.header.frame_id = self.config['frame']
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y = float(values['x']), float(values['y'])
        half = float(values['yaw']) / 2.0
        msg.pose.orientation.z, msg.pose.orientation.w = math.sin(half), math.cos(half)
        return msg

    def start_patrol(self):
        self.start_pose(f'patrol_{self.patrol_index}',
                        self.config['patrol'][self.patrol_index], 'patrol')

    def start_pose(self, name, values, mode):
        self.generation += 1
        generation = self.generation
        previous, self.goal_handle = self.goal_handle, None
        if self.spin_handle is not None:
            self.spin_handle.cancel_goal_async()
            self.spin_handle = None
        self.mode, self.goal_name = mode, name
        self.publish_state('waiting for production Nav2')
        if not self.nav.wait_for_server(timeout_sec=0.0):
            if previous is not None:
                previous.cancel_goal_async()
            if self.retry_timer is None:
                self.retry_timer = self.create_timer(
                    0.25, lambda: self.retry_pose(generation, name, values, mode))
            return
        request = NavigateToPose.Goal()
        request.pose = self.pose(values)
        # The previous NavigateToPose goal is not cancelled: Nav2 preempts it with this
        # one. A cancel that Nav2 handles after this goal has arrived aborts both
        # (bt_navigator "Aborting handle"), which left the Sentry idle in RECOVER_HOME.
        future = self.nav.send_goal_async(request)
        future.add_done_callback(lambda f: self.goal_response(f, generation, name, mode, previous))

    def retry_pose(self, generation, name, values, mode):
        if generation != self.generation:
            self.destroy_timer(self.retry_timer)
            self.retry_timer = None
        elif self.nav.server_is_ready():
            self.destroy_timer(self.retry_timer)
            self.retry_timer = None
            self.start_pose(name, values, mode)

    def goal_response(self, future, generation, name, mode, previous=None):
        handle = future.result()
        if generation != self.generation:
            if handle.accepted and self.mode == 'stopped':
                handle.cancel_goal_async()    # stopped while this goal was on its way
            return
        if not handle.accepted:
            if previous is not None:
                previous.cancel_goal_async()  # nothing replaced it
            self.cancel_motion('Nav2 rejected goal')
            return
        self.goal_handle = handle
        self.publish_state('Nav2 accepted goal')
        handle.get_result_async().add_done_callback(
            lambda f: self.goal_result(f, generation, name, mode))

    def goal_result(self, future, generation, name, mode):
        if generation != self.generation:
            return
        self.goal_handle = None
        if future.result().status != 4:
            self.cancel_motion('Nav2 goal did not succeed')
            return
        if mode != 'patrol' or self.mission != ACTIVE:
            self.mode = 'holding'
            self.publish_state('destination reached')
            return
        if self.config['spin']['at_patrol'] and name not in self.spin_done:
            self.spin_done.add(name)
            self.start_spin(generation)
            return
        self.patrol_index = (self.patrol_index + 1) % len(self.config['patrol'])
        self.start_patrol()

    def start_spin(self, generation):
        self.mode = 'spin'
        self.publish_state('Nav2 Spin action through production control chain')
        if not self.spin.wait_for_server(timeout_sec=1.0):
            self.cancel_motion('Nav2 Spin action unavailable')
            return
        request = Spin.Goal()
        request.target_yaw = float(self.config['spin']['radians'])
        request.time_allowance.sec = int(self.config['spin']['timeout_s'])
        future = self.spin.send_goal_async(request)
        future.add_done_callback(lambda f: self.spin_response(f, generation))

    def spin_response(self, future, generation):
        if generation != self.generation:
            return
        handle = future.result()
        if not handle.accepted:
            self.cancel_motion('Nav2 rejected Spin action')
            return
        self.spin_handle = handle
        handle.get_result_async().add_done_callback(lambda f: self.spin_result(f, generation))

    def spin_result(self, future, generation):
        if generation != self.generation or self.mission != ACTIVE:
            return
        self.spin_handle = None
        if future.result().status != 4:
            self.cancel_motion('Nav2 Spin action did not succeed')
            return
        self.patrol_index = (self.patrol_index + 1) % len(self.config['patrol'])
        self.start_patrol()

    def sweep_tick(self):
        if self.mission != ACTIVE or self.aim_pub is None:
            return
        now = self.get_clock().now()
        period = float(self.config['sweep']['period_s'])
        phase = (now.nanoseconds * 1e-9 % period) / period
        yaw = float(self.config['sweep']['yaw_deg']) * math.sin(phase * 2.0 * math.pi)
        pitch = float(self.config['sweep']['pitch_deg'])
        msg = AimSolution()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = 'gimbal_inertial'
        msg.has_solution = True
        msg.output_mode = 'absolute'
        msg.yaw, msg.pitch = math.radians(yaw), math.radians(pitch)
        self.aim_pub.publish(msg)


def main():
    rclpy.init(args=sys.argv)
    node = SentryBehavior()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cancel_motion('shutdown')
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
