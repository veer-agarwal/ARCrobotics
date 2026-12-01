"""Scenario validation: structure, meaning, defaults, namespaces."""
import copy
import json
import os
import tempfile
import unittest


class ControlModes(unittest.TestCase):
    def test_reference_nav_is_unchanged(self):
        from arc_sim import scenario, paths
        import os
        path = os.path.join(paths.SCENARIOS_DIR, 'jetson_autonomy.yaml')
        original = scenario.load(path)
        selected = scenario.load(path, 'nav')
        selected.pop('control_mode')
        self.assertEqual(selected, original)

    def test_manual_keeps_sensors_and_production_chassis(self):
        from arc_sim import scenario, paths
        import os
        path = os.path.join(paths.SCENARIOS_DIR, 'jetson_autonomy.yaml')
        original = scenario.load(path)
        selected = scenario.load(path, 'manual')
        robot = selected['robots'][0]
        self.assertEqual(robot['sensors'], original['robots'][0]['sensors'])
        self.assertEqual(robot['spawn'], original['robots'][0]['spawn'])
        self.assertEqual(robot['chassis'], 'mcu')
        self.assertFalse(robot['stack']['nav'])

    def test_unqualified_navigation_and_gamepad_are_rejected(self):
        from arc_sim import scenario, paths
        import os
        for file, mode in [('sentry_solo.yaml', 'nav'), ('opponent_spin.yaml', 'nav'),
                           ('jetson_autonomy.yaml', 'gamepad')]:
            with self.subTest(file=file, mode=mode), self.assertRaises(scenario.ScenarioError):
                scenario.load(os.path.join(paths.SCENARIOS_DIR, file), mode)

    def test_behavior_mode_keeps_production_navigation(self):
        from arc_sim import scenario, paths
        import os
        selected = scenario.load(os.path.join(paths.SCENARIOS_DIR, 'jetson_autonomy.yaml'), 'full')
        robot = selected['robots'][0]
        self.assertEqual(selected['control_mode'], 'full')
        self.assertTrue(robot['stack']['nav'])
        self.assertTrue(selected['referee']['enabled'])
        self.assertEqual(robot['stack']['localization'], 'odin_emulated')
        self.assertEqual((robot['input'], robot['chassis']), ('nav', 'mcu'))

import yaml

from arc_sim import minischema, paths, scenario

SOLO = os.path.join(paths.SCENARIOS_DIR, 'sentry_solo.yaml')


def _write(data):
    handle = tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False)
    yaml.safe_dump(data, handle)
    handle.close()
    return handle.name


class Validation(unittest.TestCase):
    def setUp(self):
        with open(SOLO, encoding='utf-8') as handle:
            self.base = yaml.safe_load(handle)

    def problems(self, data):
        path = _write(data)
        try:
            scenario.load(path)
            return []
        except scenario.ScenarioError as error:
            return error.problems
        finally:
            os.unlink(path)

    def test_shipped_scenarios_are_valid(self):
        for name in os.listdir(paths.SCENARIOS_DIR):
            if name.endswith('.yaml') and name != 'worlds.yaml':
                with self.subTest(name):
                    scenario.load(os.path.join(paths.SCENARIOS_DIR, name))

    def test_unknown_keys_are_errors(self):
        data = copy.deepcopy(self.base)
        data['robots'][0]['sensors']['lidar'] = True
        self.assertTrue(any('lidar' in p for p in self.problems(data)))

    def test_bad_enum_and_range(self):
        data = copy.deepcopy(self.base)
        data['mode'] = 'deathmatch'
        data['time']['real_time_factor'] = 0
        self.assertEqual(len(self.problems(data)), 2)

    def test_explicit_spawn_needs_yaw(self):
        data = copy.deepcopy(self.base)
        data['robots'][0]['spawn'] = {'x': 1.0, 'y': 2.0}
        self.assertTrue(any('yaw' in p for p in self.problems(data)))

    def test_unknown_named_spawn(self):
        data = copy.deepcopy(self.base)
        data['robots'][0]['spawn'] = 'centre_court'
        self.assertTrue(any('centre_court' in p for p in self.problems(data)))

    def test_id_must_match_team(self):
        data = copy.deepcopy(self.base)
        data['robots'][0]['team'] = 'blue'
        self.assertTrue(any('must start with its team' in p for p in self.problems(data)))

    def test_duplicate_ids(self):
        data = copy.deepcopy(self.base)
        data['robots'].append(copy.deepcopy(data['robots'][0]))
        self.assertTrue(any('more than once' in p for p in self.problems(data)))

    def test_scripted_robots_are_sensor_free(self):
        data = copy.deepcopy(self.base)
        data['robots'][0]['control'] = 'scripted'
        self.assertTrue(any('sensor-free' in p for p in self.problems(data)))

    def test_fallback_validator_agrees_with_jsonschema(self):
        with open(scenario.SCHEMA_FILE, encoding='utf-8') as handle:
            schema = json.load(handle)
        data = copy.deepcopy(self.base)
        data['robots'][0]['sensors']['lidar'] = True
        data['mode'] = 'deathmatch'
        data['robots'][0]['spawn'] = {'x': 1.0, 'y': 2.0}
        self.assertEqual(len(minischema.validate(data, schema)),
                         len(scenario.structural_errors(data, schema)))
        self.assertEqual(minischema.validate(self.base, schema), [])


class Resolution(unittest.TestCase):
    def test_single_robot_has_no_namespace(self):
        loaded = scenario.load(SOLO)
        self.assertEqual(loaded['robots'][0]['namespace'], '')

    def test_several_robots_are_namespaced_by_id(self):
        with open(SOLO, encoding='utf-8') as handle:
            data = yaml.safe_load(handle)
        blue = copy.deepcopy(data['robots'][0])
        blue.update(id='blue_sentry', team='blue', spawn='blue_start')
        data['robots'].append(blue)
        path = _write(data)
        try:
            loaded = scenario.load(path)
        finally:
            os.unlink(path)
        self.assertEqual([r['namespace'] for r in loaded['robots']],
                         ['red_sentry', 'blue_sentry'])

    def test_named_spawn_resolves_to_the_launch_file_pose(self):
        pose = scenario.load(SOLO)['robots'][0]['spawn']
        self.assertEqual((pose['x'], pose['y'], pose['yaw'], pose['name']),
                         (-5.25, 0.0, 0.0, 'red_start'))

    def test_defaults_filled(self):
        loaded = scenario.load(SOLO)
        self.assertEqual(loaded['ros']['domain_id'], 42)
        self.assertIn('detector', loaded['robots'][0]['stack'])


class MachineDomain(unittest.TestCase):
    """ARC_ROS_DOMAIN_ID moves every run on one PC to another ROS domain, so two PCs on one
    network do not see each other's topics."""

    def setUp(self):
        self.addCleanup(os.environ.pop, scenario.DOMAIN_VARIABLE, None)

    def test_unset_or_empty_keeps_the_scenario_file_domain(self):
        self.assertEqual(scenario.load(SOLO)['ros']['domain_id'], 42)
        os.environ[scenario.DOMAIN_VARIABLE] = ' '
        self.assertEqual(scenario.load(SOLO)['ros']['domain_id'], 42)

    def test_it_replaces_the_domain_in_the_file_and_the_gazebo_partition_follows(self):
        from arc_sim.backends import gazebo
        os.environ[scenario.DOMAIN_VARIABLE] = '43'
        loaded = scenario.load(SOLO)
        self.assertEqual(loaded['ros']['domain_id'], 43)
        env = gazebo.compose_env(loaded)
        self.assertEqual((env['ARC_ROS_DOMAIN_ID'], env['ARC_GZ_PARTITION']), ('43', 'arc_43'))
        self.assertIn('ROS domain 43', scenario.describe(loaded))

    def test_a_value_that_is_not_a_safe_domain_is_refused_by_name(self):
        for bad in ('abc', '-1', '4.5', '102', '232'):
            os.environ[scenario.DOMAIN_VARIABLE] = bad
            with self.assertRaises(scenario.ScenarioError) as raised:
                scenario.load(SOLO)
            self.assertIn('ARC_ROS_DOMAIN_ID', str(raised.exception))
            self.assertIn('0 to 101', str(raised.exception))


if __name__ == '__main__':
    unittest.main()
