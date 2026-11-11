"""Deployment goal overlays must preserve XML strategy and thresholds."""
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sentry_sim.strategy_config import resolve_tree

SOURCE = Path(__file__).resolve().parents[1] / 'behavior_trees/sentry_match.xml'
RULES = SOURCE.with_name('sentry_rules.xml')


def test_no_deployment_goals_uses_xml_defaults(tmp_path):
    assert resolve_tree(SOURCE, {}, tmp_path / 'generated.xml') == SOURCE
    assert not (tmp_path / 'generated.xml').exists()


def test_deployment_overlay_changes_only_poses(tmp_path):
    goals = {name: {'x_m': x, 'y_m': 0, 'yaw_deg': 90}
             for name, x in [('red_home', -2), ('blue_home', 2), ('objective', 1)]}
    output = resolve_tree(SOURCE, goals, tmp_path / 'generated.xml')
    root = ET.parse(output)
    home = root.find('.//Navigate[@goal="home_red"]')
    assert home.get('x') == '-2.0'
    assert float(home.get('yaw')) == pytest.approx(1.57079632679)
    assert root.find('.//EvaluateRules') is not None
    assert {node.get('action') for node in root.iter('ActionIs')} == {
        'patrol', 'retreat_home', 'hold_position'}
    assert root.find('.//Repeat').get('num_cycles') == '-1'
    assert root.find('.//Sweep').get('period_s') == '6'
    assert len(root.findall('.//Sequence[@name="PatrolCircuit"]/Navigate')) == 1
    assert ET.parse(SOURCE).find('.//Navigate[@goal="home_red"]').get('x') == '-1.8'


def test_invalid_deployment_pose_fails_before_launch(tmp_path):
    pose = {'x_m': float('nan'), 'y_m': 0, 'yaw_deg': 0}
    with pytest.raises(ValueError, match='non-finite'):
        resolve_tree(SOURCE, dict.fromkeys(['red_home', 'blue_home', 'objective'], pose),
                     tmp_path / 'generated.xml')


def test_every_deployment_patrol_pose_is_used(tmp_path):
    goals = {name: {'x_m': index, 'y_m': 0, 'yaw_deg': 0}
             for index, name in enumerate(['red_home', 'blue_home', 'objective',
                                          'patrol_0', 'patrol_1', 'patrol_2', 'patrol_3'])}
    output = resolve_tree(SOURCE, goals, tmp_path / 'generated.xml')
    nodes = ET.parse(output).findall('.//Sequence[@name="PatrolCircuit"]/Navigate')
    assert [node.get('goal') for node in nodes] == ['patrol_0', 'patrol_1', 'patrol_2', 'patrol_3']
    assert [float(node.get('x')) for node in nodes] == [3, 4, 5, 6]


def test_rules_hold_thresholds_and_no_poses():
    # Deployment overlays rewrite only sentry_match.xml. The rules file must
    # therefore contain no poses, only conditions and actions.
    rules = ET.parse(RULES).getroot()
    assert [tree.get('ID') for tree in rules.iter('BehaviorTree')] == ['Rules']
    assert not list(rules.iter('Navigate')) and not list(rules.iter('SubTree'))
    conditions = [(c.get('stat'), c.get('op'), c.get('value')) for c in rules.iter('CompareStat')]
    assert conditions == [('hp', 'lt', '252'), ('heat', 'gt', '350')]   # real HP, 0-400
    dispatched = {node.get('action') for node in ET.parse(SOURCE).iter('ActionIs')}
    assert {decide.get('action') for decide in rules.iter('Decide')} <= dispatched
