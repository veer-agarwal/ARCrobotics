"""Scenario validation: structure, meaning, defaults, namespaces."""
import copy
import json
import os
import tempfile
import unittest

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


if __name__ == '__main__':
    unittest.main()
