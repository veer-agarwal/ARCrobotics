"""combined_sim.launch.py: autoaim_sim.launch.py with three different defaults, and its RViz view.
No ROS, no Gazebo.

    python3 -m pytest test/test_combined_launch.py
"""
import ast
import os

import yaml

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
COMBINED = os.path.join(PKG, 'launch', 'combined_sim.launch.py')
AUTOAIM = os.path.join(PKG, 'launch', 'autoaim_sim.launch.py')
RVIZ = os.path.join(PKG, 'rviz')


def _dict_literal(path, name):
    """The dict literal assigned to `name` at module level in `path`."""
    with open(path, encoding='utf-8') as f:
        tree = ast.parse(f.read())
    for node in tree.body:
        if isinstance(node, ast.Assign) and any(isinstance(t, ast.Name) and t.id == name for t in node.targets):
            return ast.literal_eval(node.value)
    raise AssertionError(f'{name} not found in {path}')


def _autoaim_arguments():
    return {**_dict_literal(AUTOAIM, 'ARGUMENTS'), **_dict_literal(AUTOAIM, 'SIM_PASSTHROUGH')}


def test_combined_overrides_only_autoaim_arguments():
    combined = _dict_literal(COMBINED, 'COMBINED_DEFAULTS')
    arguments = _autoaim_arguments()
    assert set(combined) <= set(arguments), 'every combined default must be an autoaim_sim.launch.py argument'
    for name, value in combined.items():
        assert value != arguments[name], f'{name} has the same default in both; drop it from COMBINED_DEFAULTS'


def test_combined_defaults():
    combined = _dict_literal(COMBINED, 'COMBINED_DEFAULTS')
    assert combined['target'] == 'robot'                  # robot 2 replaces the single plate here
    assert _autoaim_arguments()['target'] == 'plate'       # run-autoaim.sh keeps it
    assert combined['gimbal_mode'] == 'tracking'          # the robot's own gimbal aims
    assert combined['with_camera'] == 'auto'              # the operator camera as in sim.launch.py
    assert _autoaim_arguments()['gimbal_mode'] == 'fixed'  # run-autoaim.sh keeps the fixed camera
    assert _autoaim_arguments()['world'] == 'arc_arena'


def test_combined_rviz_shows_the_cloud_the_odometry_and_the_aim():
    combined = _dict_literal(COMBINED, 'COMBINED_DEFAULTS')
    with open(os.path.join(RVIZ, combined['rviz_config'] + '.rviz'), encoding='utf-8') as f:
        displays = yaml.safe_load(f)['Visualization Manager']['Displays']
    topics = {d.get('Topic', {}).get('Value') for d in displays}
    assert {'/odin1/cloud_raw', '/robot/odometry', '/aim/markers'} <= topics
    with open(os.path.join(RVIZ, 'autoaim.rviz'), encoding='utf-8') as f:
        autoaim = yaml.safe_load(f)['Visualization Manager']['Displays']
    assert [d['Name'] for d in autoaim] == [d['Name'] for d in displays if d['Name'] in {a['Name'] for a in autoaim}]
