"""The TF edges smoke_check.py expects by default, for the plain and the auto-aim robot.

    python3 -m pytest test/test_smoke_check.py      (needs ROS 2 sourced: the script imports rclpy)
"""
import importlib.util
import os

import pytest

pytest.importorskip('rclpy')

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
_spec = importlib.util.spec_from_file_location('smoke_check', os.path.join(PKG, 'scripts', 'smoke_check.py'))
smoke_check = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(smoke_check)


def test_plain_robot_uses_the_default_edges():
    seen = {'base_footprint': {'odom'}, 'turret_link': {'base_footprint'}, 'pitch_link': {'turret_link'}}
    assert smoke_check.default_tf_edges(seen) is smoke_check.DEFAULT_TF_EDGES
    assert smoke_check.default_tf_edges({}) is smoke_check.DEFAULT_TF_EDGES


def test_aim_gimbal_robot_puts_pitch_link_under_gimbal_yaw_link():
    seen = {'gimbal_yaw_link': {'turret_link'}, 'pitch_link': {'gimbal_yaw_link'}}
    edges = smoke_check.default_tf_edges(seen)
    assert edges is smoke_check.AIM_GIMBAL_TF_EDGES
    assert ('turret_link', 'pitch_link') not in edges
    assert ('turret_link', 'gimbal_yaw_link') in edges and ('gimbal_yaw_link', 'pitch_link') in edges


def test_the_aim_tree_keeps_every_other_edge():
    """Only the pitch_link edge differs; odometry and the Odin1 edges are the same in both trees."""
    plain = set(smoke_check.DEFAULT_TF_EDGES) - {('turret_link', 'pitch_link')}
    assert plain <= set(smoke_check.AIM_GIMBAL_TF_EDGES)
    assert len(smoke_check.AIM_GIMBAL_TF_EDGES) == len(smoke_check.DEFAULT_TF_EDGES) + 1
