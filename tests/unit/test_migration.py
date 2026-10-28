"""The simulator packages imported from controls_odin1_nav, and arc's view of them.

  * every launch argument arc passes is one the launch file declares;
  * the spawn numbers in scenarios/worlds.yaml are the launch file's, recomputed;
"""
import ast
import importlib.util
import os
import re
import unittest

from arc_sim import paths, scenario
from arc_sim.backends import gazebo

SIM_LAUNCH = os.path.join(paths.SIMULATION_DIR, 'sentry_sim', 'launch', 'sim.launch.py')
AUTOAIM_LAUNCH = os.path.join(paths.SIMULATION_DIR, 'sentry_autoaim_sim', 'launch',
                              'autoaim_sim.launch.py')
COMBINED_LAUNCH = os.path.join(paths.SIMULATION_DIR, 'sentry_autoaim_sim', 'launch',
                               'combined_sim.launch.py')
LAYOUT = os.path.join(paths.SIMULATION_DIR, 'sentry_autoaim_sim', 'sentry_autoaim_sim', 'layout.py')
SCENARIOS = [os.path.join(paths.SCENARIOS_DIR, f) for f in sorted(os.listdir(paths.SCENARIOS_DIR))
             if f.endswith('.yaml') and f != 'worlds.yaml']

def _text(path):
    with open(path, encoding='utf-8') as handle:
        return handle.read()


def _assigned(path, name):
    for node in ast.parse(_text(path)).body:
        if isinstance(node, ast.Assign) and any(
                isinstance(t, ast.Name) and t.id == name for t in node.targets):
            return ast.literal_eval(node.value)
    raise AssertionError(f'{name} not found in {path}')


class LaunchArguments(unittest.TestCase):
    def test_solo_arguments_are_declared_by_sim_launch(self):
        declared = set(re.findall(r"DeclareLaunchArgument\(\s*'(\w+)'", _text(SIM_LAUNCH)))
        for path in SCENARIOS:
            loaded = scenario.load(path)
            if gazebo.combined(loaded):
                continue
            for arg in gazebo.launch_args(loaded):
                with self.subTest(path=os.path.basename(path), arg=arg):
                    self.assertIn(arg.split(':=')[0], declared)

    def test_combined_arguments_are_declared_by_the_autoaim_launch(self):
        declared = set(_assigned(AUTOAIM_LAUNCH, 'ARGUMENTS'))
        declared |= set(_assigned(AUTOAIM_LAUNCH, 'SIM_PASSTHROUGH'))
        declared |= set(_assigned(COMBINED_LAUNCH, 'COMBINED_DEFAULTS'))
        for path in SCENARIOS:
            loaded = scenario.load(path)
            if not gazebo.combined(loaded):
                continue
            for arg in gazebo.launch(loaded, run_name='R')[2]:
                with self.subTest(path=os.path.basename(path), arg=arg):
                    self.assertIn(arg.split(':=')[0], declared)

    def test_every_motion_field_maps_to_a_launch_argument(self):
        declared = set(_assigned(AUTOAIM_LAUNCH, 'ARGUMENTS'))
        for name in gazebo.MOTION_ARGS.values():
            self.assertIn(name, declared)


class Spawns(unittest.TestCase):
    def test_wheel_diagnostic_follows_autonomy_runtime(self):
        from types import SimpleNamespace
        with open(SIM_LAUNCH) as handle:
            tree = ast.parse(handle.read())
        block = next(n for n in ast.walk(tree) if isinstance(n, ast.If)
                     and 'wheel_odometry.py' in ast.unparse(n))
        code = compile(ast.Module(body=[block], type_ignores=[]), SIM_LAUNCH, 'exec')
        cases = [
            (False, 'validation', False, True),
            (True, 'validation', False, True),
            (True, 'practice', False, False),
            (True, 'validation', True, False),
        ]
        for autonomy, profile, behavior, expected in cases:
            nodes = []
            exec(code, dict(autonomy=autonomy,
                 lc={'autonomy_profile': profile, 'behavior': str(behavior).lower()},
                 _as_bool=lambda value: value == 'true', actions=nodes, Node=lambda **kw: kw,
                 WHEEL_ODOM_PARAMS={}, WHEEL_ODOM_TOPICS=[], drive='swerve', ns='', in_ns={},
                 namespacing=SimpleNamespace(remappings=lambda *args: [])))
            self.assertEqual(bool(nodes), expected)

    def setUp(self):
        self.spawns = scenario.worlds()['arc_2026_3v3']['spawns']

    def test_capture_point(self):
        self.assertEqual(_assigned(AUTOAIM_LAUNCH, 'CAPTURE_POINT'), gazebo.CAPTURE_POINT)
        point = self.spawns['capture_point']
        self.assertEqual((point['x'], point['y']), gazebo.CAPTURE_POINT)

    def test_aim_layouts_are_the_launch_files_own(self):
        spec = importlib.util.spec_from_file_location('layout', LAYOUT)
        layout = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(layout)
        mount_x = _assigned(AUTOAIM_LAUNCH, 'CAMERA_MOUNT')[0]
        standoff = float(_assigned(AUTOAIM_LAUNCH, 'ARGUMENTS')['camera_standoff'])
        for team in ('red', 'blue'):
            with self.subTest(team):
                expected = layout.sentry_pose('auto', '', '', '', team, standoff, mount_x, {})
                spawn = self.spawns[f'{team}_aim_layout']
                self.assertEqual(spawn['launch_start'], 'auto')
                for got, want in zip((spawn['x'], spawn['y'], spawn['yaw']), expected):
                    self.assertAlmostEqual(got, want, places=9)


if __name__ == '__main__':
    unittest.main()
