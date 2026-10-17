from pathlib import Path
import xml.etree.ElementTree as ET


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
PREVIEW_TREE = PACKAGE_ROOT / "behavior_trees" / "preview_path.xml"
REJECT_TREE = PACKAGE_ROOT / "behavior_trees" / "reject_navigate_through_poses.xml"


def tags(path):
    return [element.tag for element in ET.parse(path).iter()]


def test_preview_replans_without_motion_nodes():
    tree_tags = tags(PREVIEW_TREE)

    assert tree_tags.count("ComputePathToPose") == 1
    assert tree_tags.count("RateController") == 1
    assert "KeepRunningUntilFailure" in tree_tags
    assert "FollowPath" not in tree_tags
    assert "Spin" not in tree_tags
    assert "BackUp" not in tree_tags

    rate = ET.parse(PREVIEW_TREE).find(".//RateController")
    assert rate is not None
    assert rate.attrib["hz"] == "1.0"


def test_multi_pose_navigation_fails_without_motion():
    assert tags(REJECT_TREE) == ["root", "BehaviorTree", "AlwaysFailure"]
