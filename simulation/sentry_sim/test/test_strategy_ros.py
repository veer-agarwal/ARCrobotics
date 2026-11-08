"""Real ROS action transport against fake Nav2 servers in an isolated DDS domain.

This sends no commands to Gazebo or a physical robot. SENTRY_TREE_BIN may point
at a freshly linked executable; ament supplies it for the package test suite.
"""
import contextlib
import json
import os
from pathlib import Path
import signal
import subprocess
import threading
import time

import pytest

rclpy = pytest.importorskip('rclpy')
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from nav2_msgs.action import NavigateToPose, Spin
from rm_decision_interfaces.msg import GameStatus, RobotStatus
from std_msgs.msg import String, UInt16

TREES = Path(__file__).resolve().parents[1] / 'behavior_trees'
RETAINED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL)


class FakeNav(Node):
    def __init__(self):
        super().__init__('xml_strategy_test_server')
        group = ReentrantCallbackGroup()
        self.phase, self.hp = 0, 100
        self.publish_enabled, self.reject, self.accept_delay = True, False, 0.0
        self.requests, self.accepted, self.cancels, self.states = [], [], [], []
        self.exiting = False
        self.cancel_completion = threading.Event()
        self.cancel_completion.set()
        self.game = self.create_publisher(GameStatus, '/game_status', 1)
        self.robot = self.create_publisher(RobotStatus, '/robot_status', 1)
        # Same profile as the dashboard bridge: retained, sent only on change.
        self.ammo = self.create_publisher(UInt16, '/arc/referee/ammo', RETAINED)
        self.create_timer(0.05, self.publish_inputs, callback_group=group)
        self.create_subscription(String, '/behavior/state',
            lambda msg: self.states.append(json.loads(msg.data)), RETAINED, callback_group=group)
        self.nav = ActionServer(self, NavigateToPose, '/navigate_to_pose',
            execute_callback=self.execute_nav, goal_callback=self.goal,
            cancel_callback=self.cancel, callback_group=group)
        self.spin = ActionServer(self, Spin, '/spin', execute_callback=self.execute_spin,
            goal_callback=lambda _: GoalResponse.ACCEPT, cancel_callback=self.cancel,
            callback_group=group)

    def publish_inputs(self):
        if not self.publish_enabled:
            return
        game = GameStatus()
        game.game_progress, game.stage_remain_time = self.phase, 180
        robot = RobotStatus()
        robot.current_hp, robot.shooter_heat, robot.team_color = self.hp, 0, False
        self.game.publish(game)
        self.robot.publish(robot)

    def goal(self, request):
        self.requests.append(request)
        time.sleep(self.accept_delay)
        return GoalResponse.REJECT if self.reject else GoalResponse.ACCEPT

    def cancel(self, handle):
        self.cancels.append(handle)
        return CancelResponse.ACCEPT

    def execute_nav(self, handle):
        self.accepted.append(handle.request)
        while not self.exiting:
            if handle.is_cancel_requested and self.cancel_completion.wait(0.02):
                handle.canceled()
                return NavigateToPose.Result()
            time.sleep(0.01)
        handle.abort()
        return NavigateToPose.Result()

    def execute_spin(self, handle):
        while not self.exiting and not handle.is_cancel_requested:
            time.sleep(0.01)
        if handle.is_cancel_requested:
            handle.canceled()
        else:
            handle.abort()
        return Spin.Result()


@contextlib.contextmanager
def running_tree(tmp_path, domain_offset, rules=TREES / 'sentry_rules.xml'):
    """Start FakeNav and sentry_tree in one isolated domain; yield (node, wait, latest)."""
    binary = os.environ.get('SENTRY_TREE_BIN')
    if not binary:
        pytest.skip('run through ament or set SENTRY_TREE_BIN to the compiled node')
    if not Path(binary).is_file():
        pytest.fail(f'SENTRY_TREE_BIN is not an executable file: {binary!r}')
    # Both participants must use the same discovery scope. Restricting only
    # the child to localhost prevents Fast DDS discovery in some containers.
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    # One domain per test, so a test never sees the previous test's participants.
    domain = 85 + (os.getpid() % 7) * 2 + domain_offset
    rclpy.init(domain_id=domain)
    node = FakeNav()
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    worker = threading.Thread(target=executor.spin, daemon=True)
    worker.start()
    # A temporary ament marker supplies the default package lookup even when
    # testing an executable before colcon install. The XML paths are explicit.
    prefix = tmp_path / 'prefix'
    marker = prefix / 'share/ament_index/resource_index/packages/sentry_sim'
    marker.parent.mkdir(parents=True)
    marker.write_text('')
    env = dict(os.environ, ROS_DOMAIN_ID=str(domain), ROS_LOCALHOST_ONLY='1',
               AMENT_PREFIX_PATH=str(prefix) + ':' + os.environ.get('AMENT_PREFIX_PATH', ''))
    log = (tmp_path / 'tree.log').open('w+')
    proc = subprocess.Popen([binary, '--ros-args', '-p', f'tree_file:={TREES / "sentry_match.xml"}',
                             '-p', f'rules_file:={rules}', '-p', 'publish_aim:=false'],
                            env=env, stdout=log, stderr=log)

    def wait(predicate, timeout=8):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return
            if proc.poll() is not None:
                break
            time.sleep(0.02)
        log.flush()
        raise AssertionError((tmp_path / 'tree.log').read_text())

    def latest(key):
        return node.states[-1].get(key) if node.states else None

    try:
        yield node, wait, latest
    finally:
        proc.send_signal(signal.SIGINT) if proc.poll() is None else None
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait(timeout=5)
        node.exiting = True
        node.cancel_completion.set()
        executor.shutdown(timeout_sec=5)
        worker.join(timeout=5)
        node.destroy_node()
        rclpy.try_shutdown()
        log.close()


def test_xml_tree_cancels_and_serializes_real_ros_actions(tmp_path):
    with running_tree(tmp_path, 0) as (node, wait, latest):
        def mission(value):
            return latest('mission') == value

        wait(lambda: mission('STANDBY'))
        assert not node.requests
        node.phase = 4
        wait(lambda: mission('APPROACH_OBJECTIVE') and len(node.accepted) == 1)
        assert node.states[-1]['engine'] == 'BehaviorTree.CPP'
        assert node.states[-1]['active_nodes']
        assert latest('rule') == 'Default' and latest('action') == 'patrol'
        assert latest('rules') == str(TREES / 'sentry_rules.xml')
        node.cancel_completion.clear()
        node.hp = 25
        wait(lambda: len(node.cancels) >= 1 and mission('RECOVER_HOME'))
        assert latest('rule') == 'Low health retreat'
        time.sleep(0.3)
        assert len(node.accepted) == 1, 'replacement started before old cancellation completed'
        node.cancel_completion.set()
        wait(lambda: len(node.accepted) == 2)
        assert node.accepted[-1].pose.pose.position.x == pytest.approx(-1.8)
        node.hp = 100
        wait(lambda: len(node.accepted) == 3 and mission('APPROACH_OBJECTIVE'))
        node.publish_enabled = False
        wait(lambda: mission('FAULT_STALE_STATE'))
        wait(lambda: len(node.cancels) >= 3)
        assert latest('rule') is None
        node.publish_enabled = True
        node.phase = 0
        wait(lambda: mission('STANDBY'))
        # A rejected goal must latch one failure, rather than retry every tick.
        node.reject = True
        node.phase = 4
        wait(lambda: mission('FAULT_ACTION'))
        count = len(node.requests)
        time.sleep(0.4)
        assert len(node.requests) == count
        node.phase = 0
        wait(lambda: mission('STANDBY'))
        node.reject, node.accept_delay = False, 0.6
        node.phase = 4
        wait(lambda: len(node.requests) > count)
        # Stop while the goal response is still in flight. Late acceptance
        # must be canceled instead of leaving the fake robot navigating.
        node.phase = 0
        wait(lambda: mission('STANDBY'))
        previous_cancels = len(node.cancels)
        wait(lambda: len(node.cancels) > previous_cancels)
        assert node.states[-1]['mode'] == 'stopped'


def test_rules_read_simulated_ammo_and_hold_position(tmp_path):
    rules = tmp_path / 'ammo_rules.xml'
    rules.write_text(
        '<root main_tree_to_execute="Rules"><BehaviorTree ID="Rules">'
        '<WhileDoElse name="Low ammo hold">'
        '<CompareStat subject="self" stat="ammo" op="lt" value="10"/>'
        '<Decide name="Low ammo hold" action="hold_position"/>'
        '<Decide name="Default" action="patrol"/>'
        '</WhileDoElse></BehaviorTree></root>')
    with running_tree(tmp_path, 1, rules) as (node, wait, latest):
        node.phase = 4
        # No ammo publisher yet: unknown ammo never satisfies the box.
        wait(lambda: latest('mission') == 'APPROACH_OBJECTIVE' and len(node.accepted) == 1)
        assert latest('ammo') is None
        node.cancel_completion.clear()
        node.ammo.publish(UInt16(data=5))
        wait(lambda: latest('mission') == 'HOLD_POSITION' and len(node.cancels) == 1)
        assert latest('ammo') == 5 and latest('mode') == 'holding'
        assert latest('rule') == 'Low ammo hold' and latest('action') == 'hold_position'
        node.cancel_completion.set()
        time.sleep(0.4)
        assert len(node.requests) == 1, 'hold position must not send a goal'
        node.ammo.publish(UInt16(data=50))
        wait(lambda: latest('mission') == 'APPROACH_OBJECTIVE' and len(node.accepted) == 2)
        assert latest('ammo') == 50
