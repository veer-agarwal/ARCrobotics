"""Which shared pieces a sim.launch.py run owns (sentry_sim/components.py), and the launch arguments
that choose them. No ROS, no Gazebo.

    python3 -m pytest test/test_components.py
"""
import os
import sys

import pytest
import yaml

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, PKG)
from sentry_sim.components import (CLOCK_RAW_TOPIC, PRACTICE_CLOCK_HZ, SINGLETONS, alias,  # noqa: E402
                                   bridge_entries_with_clock_topic, bridge_entries_without_clock,
                                   resolve, ros_clock_rate)

LAUNCH_FILE = os.path.join(PKG, 'launch', 'sim.launch.py')
BRIDGE_CONFIG = os.path.join(PKG, 'config', 'gazebo_bridge.yaml')


def test_defaults_are_the_behaviour_of_todays_command():
    """./scripts/run-sim.sh sim with no arguments: one world, one robot, RViz, both sensors."""
    flags = resolve()
    assert all(flags[name] for name in SINGLETONS)
    assert flags['lidar'] is True
    assert flags['camera'] is True        # auto: the GUI runs, so the robot camera is on
    assert flags['gui'] is True
    assert flags['headless'] is False


def test_standalone_false_drops_every_shared_singleton_and_keeps_the_sensors():
    """A composed run must not start a second world, robot, description, clock or RViz."""
    flags = resolve(standalone='false')
    for name in SINGLETONS:
        assert flags[name] is False, f'{name} is a shared singleton and must be off'
    assert flags['lidar'] is True         # per-robot choices are unchanged
    assert flags['camera'] is True


def test_headless_turns_off_the_gui_the_camera_rviz_and_the_chase_camera():
    flags = resolve(headless='true')
    assert (flags['gui'], flags['rviz'], flags['camera'], flags['chase']) == (False, False, False, False)
    # The Gazebo world is still this run's, headless or not.
    assert flags['gz_server'] is True


def test_lite_drops_rviz_and_the_robot_camera_but_not_the_lidar():
    flags = resolve(lite='true')
    assert flags['rviz'] is False
    assert flags['camera'] is False
    assert flags['lidar'] is True
    assert resolve(lite='auto', lite_env=True)['lite'] is True
    assert resolve(lite='false', lite_env=True)['lite'] is False     # explicit wins over the env


def test_enable_aliases_follow_the_older_arguments_unless_set():
    """One source of truth: 'auto' defers to with_odin1 / with_camera / rviz."""
    assert alias('auto', True) is True
    assert alias('auto', False) is False
    assert alias('false', True) is False
    assert alias('true', False) is True
    assert resolve(with_odin1='false')['lidar'] is False
    assert resolve(enable_lidar='false')['lidar'] is False
    assert resolve(with_odin1='false', enable_lidar='true')['lidar'] is True
    assert resolve(enable_rviz='false')['rviz'] is False
    # A camera asked for explicitly is built even headless (for a bag or a rendered-image test).
    assert resolve(headless='true', enable_camera='true')['camera'] is True


def test_clock_is_filtered_out_of_the_real_bridge_config():
    """standalone:=false bridges the same topics without /clock, which the master publishes."""
    with open(BRIDGE_CONFIG, encoding='utf-8') as f:
        entries = yaml.safe_load(f)
    names = [e['ros_topic_name'] for e in entries]
    assert '/clock' in names                           # the committed config does own /clock
    filtered = bridge_entries_without_clock(entries)
    filtered_names = [e['ros_topic_name'] for e in filtered]
    assert '/clock' not in filtered_names
    assert len(filtered) == len(entries) - 1
    for name in ('/robot/odometry', '/arc/sim/odin1/cloud_gz', '/joint_states', '/tf'):
        assert name in filtered_names, f'{name} must still be bridged'


def test_ros_clock_rate_defaults_to_every_tick_outside_practice():
    assert ros_clock_rate('') == 0.0                          # every Gazebo clock tick
    assert ros_clock_rate('', practice=True) == PRACTICE_CLOCK_HZ == 100.0
    assert ros_clock_rate('0', practice=True) == 0.0          # explicitly every tick
    assert ros_clock_rate(' 200 ') == 200.0
    assert ros_clock_rate('250', practice=True) == 250.0
    for bad in ('-1', 'inf', 'fast'):
        with pytest.raises(ValueError):
            ros_clock_rate(bad)


def test_match_autonomy_bounds_clock_without_disabling_validation_sensors():
    assert ros_clock_rate('', match_autonomy=True) == 100.0
    assert ros_clock_rate('0', match_autonomy=True) == 0.0
    assert ros_clock_rate('200', match_autonomy=True) == 200.0


def test_simulated_referee_heartbeat_matches_wall_time_freshness(monkeypatch):
    from types import ModuleType
    from sentry_sim.autonomy import referee_actions
    actions = ModuleType('launch_ros.actions')
    actions.Node = lambda **kwargs: kwargs
    monkeypatch.setitem(sys.modules, 'launch_ros.actions', actions)
    node, = referee_actions('/test-controls')
    params = node['parameters'][-1]
    assert node['executable'] == 'fake_referee'
    assert params['use_sim_time'] is False
    # The state publisher's heartbeat period must remain comfortably below
    # the consumer's 1.5 s wall-clock expiry, regardless of simulation RTF.
    assert 1.0 / params['publish_rate_hz'] <= 0.5
    from sentry_sim.health import SENTRY_MAX_HP
    assert params['current_hp'] == SENTRY_MAX_HP == 400      # full health, real HP


def test_a_clock_limit_moves_only_the_clock_entry():
    with open(BRIDGE_CONFIG, encoding='utf-8') as f:
        entries = yaml.safe_load(f)
    moved = bridge_entries_with_clock_topic(entries)
    assert [e['ros_topic_name'] for e in moved] == [
        CLOCK_RAW_TOPIC if e['ros_topic_name'] == '/clock' else e['ros_topic_name'] for e in entries]
    assert [e['gz_topic_name'] for e in moved] == [e['gz_topic_name'] for e in entries]
    assert any(e['ros_topic_name'] == '/clock' for e in entries)  # the input is not modified


def test_launch_file_declares_the_new_arguments_with_safe_defaults():
    """Read the launch file as text: no launch import, so this runs anywhere."""
    with open(LAUNCH_FILE, encoding='utf-8') as f:
        source = f.read()
    expected = {'standalone': "'true'", 'enable_lidar': "'auto'", 'enable_camera': "'auto'",
                'enable_rviz': "'auto'", 'control_rate': "''", 'real_time_factor': "''"}
    for argument, default in expected.items():
        assert f"DeclareLaunchArgument('{argument}', default_value={default}" in source, \
            f'{argument} must be declared with default {default}'
