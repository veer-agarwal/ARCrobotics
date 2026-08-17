from pathlib import Path

import pytest

from ultraviolet_mission_manager.define_mission_goal import main as define_main
from ultraviolet_mission_manager.list_mission_goals import main as list_main
from ultraviolet_mission_manager.mission_profile import MissionGoal
from ultraviolet_mission_manager.mission_profile import MissionProfileError
from ultraviolet_mission_manager.mission_profile import set_mission_goal


PACKAGE_ROOT = Path(__file__).resolve().parents[1]


def test_mission_manager_node_has_no_motion_or_pose_interface():
    runtime_text = "\n".join(
        (PACKAGE_ROOT / "ultraviolet_mission_manager" / filename).read_text()
        for filename in ("mission_manager.py", "policy.py")
    )
    for forbidden in (
        "ActionClient",
        "create_client",
        "geometry_msgs",
        "nav2_msgs",
        "PoseStamped",
        "tf2",
        "/cmd_vel",
        "/goal_pose",
    ):
        assert forbidden not in runtime_text


def test_separate_mission_goal_workflow_is_not_public_or_writable(tmp_path):
    setup_text = (PACKAGE_ROOT / "setup.py").read_text()
    assert "define_mission_goal =" not in setup_text
    assert "list_mission_goals =" not in setup_text

    legacy_path = tmp_path / "mission_goals.yaml"
    with pytest.raises(MissionProfileError, match="set-mission-goal.sh"):
        set_mission_goal(
            tmp_path,
            "objective",
            MissionGoal(x=1.0, y=2.0, yaw=0.0),
        )
    assert not legacy_path.exists()


@pytest.mark.parametrize("legacy_main", [define_main, list_main])
def test_legacy_goal_modules_point_to_the_deployment_profile(legacy_main):
    with pytest.raises(SystemExit, match="sealed deployment.yaml"):
        legacy_main([])


def test_configuration_keeps_map_coordinates_out_of_policy_file():
    text = (PACKAGE_ROOT / "config" / "mission_manager.yaml").read_text()
    assert "sealed deployment profile" in text
    assert "standby_pose" not in text
    assert "objective_pose" not in text
    assert "evaluation_rate_hz: 10.0" in text
