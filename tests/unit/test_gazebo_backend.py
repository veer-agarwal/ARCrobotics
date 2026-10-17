"""Scenario -> run-sim.sh translation, gates and checks for the Gazebo backend."""
import copy
import os
import tempfile
import unittest

import yaml

from arc_sim import paths, scenario
from arc_sim.backends import gazebo

from ._deps import needs

SOLO = os.path.join(paths.SCENARIOS_DIR, 'sentry_solo.yaml')


def _variant(**changes):
    with open(SOLO, encoding='utf-8') as handle:
        data = yaml.safe_load(handle)
    robot = data['robots'][0]
    for key, value in changes.items():
        target = robot if key in ('spawn', 'control') else data
        if key in ('sensors', 'stack'):
            robot[key].update(value)
        else:
            target[key] = value
    handle = tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False)
    yaml.safe_dump(data, handle)
    handle.close()
    try:
        return scenario.load(handle.name)
    finally:
        os.unlink(handle.name)


class Capabilities(unittest.TestCase):
    def test_shipped_scenarios_run(self):
        for name in ('sentry_solo.yaml', 'sentry_solo_headless.yaml'):
            self.assertEqual(gazebo.capability_errors(
                scenario.load(os.path.join(paths.SCENARIOS_DIR, name))), [])

    def test_refuses_what_it_cannot_do_yet(self):
        cases = {
            'mode': ({'mode': 'battle'}, 'not implemented'),
            'aim camera': ({'sensors': {'aim_camera': True}}, 'aim_camera'),
            'half an Odin1': ({'sensors': {'imu': False}}, 'one device'),
            'nav': ({'stack': {'nav': True}}, 'stack.nav'),
            'real detector': ({'stack': {'detector': 'real'}}, 'ROS image'),
        }
        for label, (change, words) in cases.items():
            with self.subTest(label):
                errors = gazebo.capability_errors(_variant(**change))
                self.assertTrue(any(words in e for e in errors), errors)


class LaunchArgs(unittest.TestCase):
    def test_default_scenario_is_a_plain_red_start(self):
        args = gazebo.launch_args(scenario.load(SOLO))
        self.assertEqual(args[:2], ['world:=arc_arena', 'start:=red'])
        self.assertIn('headless:=false', args)
        self.assertIn('enable_lidar:=true', args)
        # 1.0 is the world's own value; passing it would add a set_physics call.
        self.assertFalse(any(a.startswith('real_time_factor') for a in args))

    def test_custom_pose(self):
        args = gazebo.launch_args(_variant(spawn={'x': -4.0, 'y': 1.5, 'yaw': -1.5708}))
        self.assertEqual(args[1:5], ['start:=custom', 'x:=-4', 'y:=1.5', 'yaw:=-1.5708'])

    def test_headless_forces_rviz_off(self):
        args = gazebo.launch_args(_variant(display='headless'))
        self.assertIn('headless:=true', args)
        self.assertIn('rviz:=false', args)

    def test_time_settings(self):
        args = gazebo.launch_args(_variant(time={'real_time_factor': 0.5, 'physics_hz': 500}))
        self.assertIn('real_time_factor:=0.5', args)
        self.assertIn('physics_step:=0.002', args)

    def test_every_argument_passes_run_sim_sh_validation(self):
        import re
        for s in (scenario.load(SOLO), _variant(spawn={'x': -4.0, 'y': 1.5, 'yaw': -1.5708}),
                  _variant(time={'real_time_factor': 0.5, 'physics_hz': 333})):
            for arg in gazebo.launch_args(s):
                self.assertRegex(arg, r'^[A-Za-z_]+:=[A-Za-z0-9_.+-]+$')

    def test_domain_goes_through_run_sim_sh_env(self):
        self.assertEqual(gazebo.env(scenario.load(SOLO)), {'ODIN1_SIM_ROS_DOMAIN_ID': '42'})


class Gates(unittest.TestCase):
    def test_gate_order_and_topics(self):
        names = [g[0] for g in gazebo.gates(scenario.load(SOLO))]
        self.assertEqual(names, ['clock', 'topics', 'odometry', 'lidar'])
        self.assertIn('/odin1/cloud_raw', gazebo.required_topics(scenario.load(SOLO)))

    def test_no_lidar_gate_without_the_odin1(self):
        s = _variant(sensors={'odin1_lidar': False, 'imu': False})
        self.assertNotIn('lidar', [g[0] for g in gazebo.gates(s)])
        self.assertNotIn('/odin1/cloud_raw', gazebo.required_topics(s))


@needs('controls_odin1_nav')
class Checks(unittest.TestCase):
    def test_existing_checkers_are_used_unchanged(self):
        checks = dict(gazebo.check_commands(scenario.load(SOLO)))
        self.assertEqual(set(checks), {'smoke', 'odin1_cloud', 'interfaces_stopped'})
        self.assertTrue(checks['smoke'][0].endswith('scripts/smoke_test.sh'))
        self.assertEqual(checks['smoke'][1:3], ['--container', gazebo.CONTAINER])
        self.assertEqual(checks['odin1_cloud'][1:], ['check'])

    def test_without_odin1_the_smoke_check_gets_a_reduced_set(self):
        s = _variant(sensors={'odin1_lidar': False, 'imu': False})
        smoke = dict(gazebo.check_commands(s, min_rtf=0.5))['smoke']
        tail = smoke[smoke.index('--') + 1:]
        self.assertIn('/robot/odometry=50', tail)
        self.assertFalse(any(a.startswith('/odin1/') for a in tail))
        self.assertIn('odom:base_footprint', tail)
        self.assertFalse(any('odin1' in a or a.endswith(':lidar') for a in tail))
        self.assertEqual(tail[:2], ['--min-rtf', '0.5'])

    def test_run_sim_sh_is_the_pinned_one(self):
        self.assertEqual(gazebo.run_sim(), os.path.join(
            paths.dep('controls_odin1_nav'), 'scripts', 'run-sim.sh'))


if __name__ == '__main__':
    unittest.main()
