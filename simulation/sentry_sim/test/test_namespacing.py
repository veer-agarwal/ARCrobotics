"""The robot namespace argument of sim.launch.py (sentry_sim/namespacing.py). No ROS, no Gazebo.

    python3 -m pytest test/test_namespacing.py
"""
import os
import sys

import pytest
import yaml

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, PKG)
from sentry_sim.namespacing import (GLOBAL_TOPICS, bridge_entries, entity_name, remappings,  # noqa: E402
                                    topic, validate)

LAUNCH_FILE = os.path.join(PKG, 'launch', 'sim.launch.py')
BRIDGE_CONFIG = os.path.join(PKG, 'config', 'gazebo_bridge.yaml')


def _bridge():
    with open(BRIDGE_CONFIG, encoding='utf-8') as f:
        return yaml.safe_load(f)


def test_no_namespace_changes_nothing():
    entries = _bridge()
    assert bridge_entries(entries, '') == entries
    assert remappings('', ['/cmd_vel', '/joint_states']) == []
    assert topic('', '/odin1/cloud_raw') == '/odin1/cloud_raw'
    assert entity_name('') == 'sentry'


def test_validate_accepts_one_segment_and_strips_slashes():
    assert validate('') == ''
    assert validate(None) == ''
    assert validate('red_sentry') == 'red_sentry'
    assert validate('/blue_sentry_2/') == 'blue_sentry_2'


@pytest.mark.parametrize('bad', ['red/sentry', '2red', 'red-sentry', 'red sentry', '_red'])
def test_validate_refuses_anything_but_one_name_segment(bad):
    with pytest.raises(ValueError):
        validate(bad)


def test_per_robot_topics_move_and_shared_ones_stay():
    out = {e['gz_topic_name']: e for e in bridge_entries(_bridge(), 'red_sentry')}
    assert out['/odin1/lidar/points']['ros_topic_name'] == '/red_sentry/arc/sim/odin1/cloud_gz'
    assert out['/odom']['ros_topic_name'] == '/red_sentry/robot/odometry'
    assert out['/joint_states']['ros_topic_name'] == '/red_sentry/joint_states'
    assert out['/swerve/fl/wheel']['ros_topic_name'] == '/red_sentry/swerve/fl/wheel'
    for shared in ('/clock', '/tf'):
        assert out[shared]['ros_topic_name'] == shared


def test_gazebo_side_and_message_types_are_untouched():
    """Only ros_topic_name moves; the Gazebo topics are namespaced in a later step."""
    before = _bridge()
    after = bridge_entries(before, 'red_sentry')
    assert len(after) == len(before)
    for old, new in zip(before, after):
        assert {k: v for k, v in new.items() if k != 'ros_topic_name'} == \
               {k: v for k, v in old.items() if k != 'ros_topic_name'}
    assert before == _bridge(), 'the input entries must not be modified'


def test_remappings_skip_the_shared_topics():
    rules = remappings('red_sentry', ['/cmd_vel', '/clock', '/tf', '/joint_states'])
    assert rules == [('/cmd_vel', '/red_sentry/cmd_vel'), ('/joint_states', '/red_sentry/joint_states')]
    assert set(GLOBAL_TOPICS) == {'/clock', '/tf', '/tf_static'}


def test_topic_needs_an_absolute_name():
    with pytest.raises(ValueError):
        topic('red_sentry', 'cmd_vel')


def test_launch_file_declares_namespace_with_an_empty_default():
    with open(LAUNCH_FILE, encoding='utf-8') as f:
        text = f.read()
    assert "DeclareLaunchArgument('namespace', default_value=''" in text
