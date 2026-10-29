"""Which parts an auto-aim run starts (sentry_autoaim_sim/components.py), and the launch arguments that
choose them. No ROS, no Gazebo.

    python3 -m pytest test/test_components.py
"""
import os
import sys

import pytest

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, PKG)
from sentry_autoaim_sim.components import resolve   # noqa: E402

LAUNCH_FILE = os.path.join(PKG, 'launch', 'autoaim_sim.launch.py')


def test_defaults_run_the_whole_stack():
    """An unchanged command behaves exactly as before: the aim stack, its own RViz, no rendered camera."""
    flags = resolve()
    assert flags['aim_stack'] is True
    assert flags['rviz'] is True
    assert flags['sim_standalone'] is True
    assert flags['camera_gazebo'] is False
    assert flags['detection_source'] == 'ideal'
    assert flags['warnings'] == []


def test_standalone_false_gives_up_the_shared_pieces():
    """A composed run keeps its own nodes and leaves RViz and sim.launch.py's singletons to the master."""
    flags = resolve(standalone='false')
    assert flags['sim_standalone'] is False
    assert flags['rviz'] is False
    assert flags['aim_stack'] is True          # subsystem nodes are not shared, so they stay


def test_scene_only_run_needs_no_cv_detection():
    """enable_autoaim:=false leaves the aim stack out but keeps the truth channel."""
    flags = resolve(enable_autoaim='false')
    assert flags['aim_stack'] is False
    assert flags['armor_truth'] is True
    assert flags['truth_eval'] is False        # nothing to evaluate
    assert any('truth_eval' in w for w in flags['warnings']) is False   # auto, so no complaint


def test_truth_eval_asked_for_without_the_aim_stack_is_reported():
    flags = resolve(enable_autoaim='false', truth_eval='true')
    assert flags['truth_eval'] is False
    assert any('enable_autoaim' in w for w in flags['warnings'])


def test_missing_vision_msgs_only_disables_the_truth_nodes():
    """A host without ros-$ROS_DISTRO-vision-msgs runs the simulation exactly as before."""
    flags = resolve(vision_msgs_available=False)
    assert flags['armor_truth'] is False
    assert flags['truth_eval'] is False
    assert flags['aim_stack'] is True
    assert flags['warnings'] == []                     # auto: nothing was promised
    asked = resolve(armor_truth='true', vision_msgs_available=False)
    assert asked['armor_truth'] is False
    assert any('vision_msgs' in w for w in asked['warnings'])   # explicit: say so


def test_detection_source_rendered_adds_the_camera_and_says_what_it_does_not_do():
    flags = resolve(detection_source='rendered')
    assert flags['camera_gazebo'] is True
    assert any('rendered-image detector' in w for w in flags['warnings'])
    # The older spelling still works and needs no warning.
    assert resolve(camera_mode='gazebo')['camera_gazebo'] is True
    assert resolve(camera_mode='gazebo')['warnings'] == []


def test_unknown_detection_source_is_refused():
    with pytest.raises(ValueError):
        resolve(detection_source='yolo')


def test_lite_and_headless_suppress_rviz():
    assert resolve(headless='true')['rviz'] is False
    assert resolve(lite='true')['rviz'] is False
    assert resolve(lite='auto', lite_env=True)['rviz'] is False


def test_launch_file_declares_the_new_arguments_with_safe_defaults():
    """The launch keeps its arguments in one dict; read it as text so no launch import is needed."""
    with open(LAUNCH_FILE, encoding='utf-8') as f:
        source = f.read()
    for argument, default in (("'standalone'", "'true'"), ("'enable_autoaim'", "'true'"),
                              ("'detection_source'", "'ideal'"), ("'armor_truth'", "'auto'"),
                              ("'truth_eval'", "'auto'")):
        assert f'{argument}: {default}' in source, f'{argument} must default to {default}'
