"""sentry_behavior.py goal handover with Nav2, against a fake action client (no ROS graph).

Nav2 preempts its active NavigateToPose goal when a new one arrives. Cancelling the
active goal first races with that and can abort the new goal as well, so a goal that
is being replaced must not be cancelled; one that nothing replaces must be.
"""
import importlib.util
import os

import pytest
import rclpy
import yaml
from std_msgs.msg import String

PKG = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
spec = importlib.util.spec_from_file_location('sentry_behavior',
                                              os.path.join(PKG, 'scripts', 'sentry_behavior.py'))
behavior = importlib.util.module_from_spec(spec)
spec.loader.exec_module(behavior)


class FakeFuture:
    def __init__(self):
        self.value, self.callbacks = None, []

    def add_done_callback(self, callback):
        self.callbacks.append(callback)

    def result(self):
        return self.value

    def resolve(self, value):
        self.value = value
        for callback in self.callbacks:
            callback(self)


class FakeHandle:
    def __init__(self, accepted=True):
        self.accepted, self.cancelled = accepted, False

    def cancel_goal_async(self):
        self.cancelled = True

    def get_result_async(self):
        return FakeFuture()          # the goal is still running


class FakeNav:
    def __init__(self):
        self.ready, self.sent = True, []

    def wait_for_server(self, timeout_sec=0.0):
        return self.ready

    def server_is_ready(self):
        return self.ready

    def send_goal_async(self, goal):
        future = FakeFuture()
        self.sent.append(future)
        return future


def make_node(tmp_path):
    config = tmp_path / 'behavior.yaml'
    config.write_text(yaml.safe_dump({
        'frame': 'map', 'patrol': [{'x': 1.0, 'y': 0.0, 'yaw': 0.0}],
        'homes': {'red': {'x': -1.8, 'y': -1.5, 'yaw': 0.0}, 'blue': {'x': 1.8, 'y': 1.5, 'yaw': 3.14}},
        'spin': {'at_patrol': False, 'radians': 6.28, 'timeout_s': 20},
        'sweep': {'rate_hz': 10.0, 'period_s': 6.0, 'yaw_deg': 45.0, 'pitch_deg': 0.0}}))
    rclpy.init(args=['--ros-args', '-p', f'config_file:={config}', '-p', 'publish_aim:=false'])
    node = behavior.SentryBehavior()
    node.nav = FakeNav()
    return node


@pytest.fixture
def sentry(tmp_path):
    node = make_node(tmp_path)
    yield node
    node.destroy_node()
    rclpy.try_shutdown()


def mission(node, decision):
    message = String()
    message.data = decision
    node.on_mission(message)


def test_a_replaced_goal_is_left_to_nav2_preemption(sentry):
    mission(sentry, behavior.ACTIVE)
    patrol = FakeHandle()
    sentry.nav.sent[-1].resolve(patrol)
    mission(sentry, behavior.RECOVER)
    assert len(sentry.nav.sent) == 2
    assert not patrol.cancelled
    home = FakeHandle()
    sentry.nav.sent[-1].resolve(home)
    assert sentry.goal_handle is home
    assert (sentry.mode, sentry.goal_name) == ('retreat', 'home_red')


def test_a_rejected_replacement_cancels_the_previous_goal(sentry):
    mission(sentry, behavior.ACTIVE)
    patrol = FakeHandle()
    sentry.nav.sent[-1].resolve(patrol)
    mission(sentry, behavior.RECOVER)
    sentry.nav.sent[-1].resolve(FakeHandle(accepted=False))
    assert patrol.cancelled
    assert sentry.mode == 'stopped'


def test_no_nav2_server_cancels_the_previous_goal(sentry):
    mission(sentry, behavior.ACTIVE)
    patrol = FakeHandle()
    sentry.nav.sent[-1].resolve(patrol)
    sentry.nav.ready = False
    mission(sentry, behavior.RECOVER)
    assert patrol.cancelled
    assert len(sentry.nav.sent) == 1


def test_a_goal_accepted_after_a_stop_is_cancelled(sentry):
    mission(sentry, behavior.ACTIVE)
    in_flight = sentry.nav.sent[-1]
    mission(sentry, 'STANDBY')
    late = FakeHandle()
    in_flight.resolve(late)
    assert late.cancelled
    assert sentry.goal_handle is None
