from rclpy.qos import DurabilityPolicy
from rclpy.qos import ReliabilityPolicy

from ultraviolet_mission_manager.mission_manager import input_qos
from ultraviolet_mission_manager.mission_manager import output_qos


def test_referee_inputs_are_reliable_and_volatile():
    profile = input_qos()
    assert profile.depth == 1
    assert profile.reliability is ReliabilityPolicy.RELIABLE
    assert profile.durability is DurabilityPolicy.VOLATILE


def test_state_output_is_reliable_and_transient_local():
    profile = output_qos()
    assert profile.depth == 1
    assert profile.reliability is ReliabilityPolicy.RELIABLE
    assert profile.durability is DurabilityPolicy.TRANSIENT_LOCAL
