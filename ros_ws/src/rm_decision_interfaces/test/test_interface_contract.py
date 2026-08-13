from rm_decision_interfaces.msg import AllRobotHP
from rm_decision_interfaces.msg import FriendLocation
from rm_decision_interfaces.msg import GameStatus
from rm_decision_interfaces.msg import RFID
from rm_decision_interfaces.msg import RobotControl
from rm_decision_interfaces.msg import RobotStatus


def test_reference_message_contracts():
    assert GameStatus.get_fields_and_field_types() == {
        "game_progress": "uint8",
        "stage_remain_time": "uint16",
    }
    assert RobotStatus.get_fields_and_field_types() == {
        "robot_id": "uint8",
        "current_hp": "uint16",
        "shooter_heat": "uint16",
        "team_color": "boolean",
        "is_attacked": "boolean",
    }
    assert RobotControl.get_fields_and_field_types() == {
        "stop_gimbal_scan": "boolean",
        "chassis_spin_vel": "float",
        "scan_enabled": "boolean",
        "allow_vision_control": "boolean",
        "search_when_target_lost": "boolean",
        "scan_yaw_rate_deg_s": "float",
        "search_pitch_deg": "float",
    }
    assert AllRobotHP.get_fields_and_field_types() == {
        "red_1_robot_hp": "uint16",
        "red_2_robot_hp": "uint16",
        "red_3_robot_hp": "uint16",
        "red_4_robot_hp": "uint16",
        "red_5_robot_hp": "uint16",
        "red_7_robot_hp": "uint16",
        "red_outpost_hp": "uint16",
        "red_base_hp": "uint16",
        "blue_1_robot_hp": "uint16",
        "blue_2_robot_hp": "uint16",
        "blue_3_robot_hp": "uint16",
        "blue_4_robot_hp": "uint16",
        "blue_5_robot_hp": "uint16",
        "blue_7_robot_hp": "uint16",
        "blue_outpost_hp": "uint16",
        "blue_base_hp": "uint16",
    }
    assert FriendLocation.get_fields_and_field_types() == {
        "hero_x": "double",
        "hero_y": "double",
        "engineer_x": "double",
        "engineer_y": "double",
        "standard_3_x": "double",
        "standard_3_y": "double",
        "standard_4_x": "double",
        "standard_4_y": "double",
        "standard_5_x": "double",
        "standard_5_y": "double",
    }
    assert RFID.get_fields_and_field_types() == {"rfid_patrol_status": "boolean"}
