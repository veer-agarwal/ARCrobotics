"""The placeholder game state (arc_sim/match.py) and the one rules file."""
import os
import shutil
import tempfile
import unittest

import yaml

from arc_sim import match, paths, scenario

VS = os.path.join(paths.SCENARIOS_DIR, 'sentry_vs_opponent.yaml')


class Rules(unittest.TestCase):
    def test_no_official_value_is_invented(self):
        rules = match.rules()
        self.assertIsNone(rules['source'])
        self.assertIsNone(rules['match']['duration_s'])
        for robot, values in rules['robots'].items():
            for key, value in values.items():
                self.assertIsNone(value, f'{robot}.{key}: fill it from the rulebook, with its source')

    def test_every_scenario_robot_type_has_a_rules_entry(self):
        types = {r['type'] for name in os.listdir(paths.SCENARIOS_DIR)
                 if name.endswith('.yaml') and name != 'worlds.yaml'
                 for r in scenario.load(os.path.join(paths.SCENARIOS_DIR, name))['robots']}
        self.assertLessEqual(types, set(match.rules()['robots']))

    def test_the_dashboard_holds_no_rule_values(self):
        with open(os.path.join(paths.REPO_ROOT, 'arc_sim', 'launcher.html'), encoding='utf-8') as handle:
            page = handle.read()
        import re
        # The rule keys, as whole names (sim_duration_s is a run statistic, not a rule).
        for key in ('max_hp', 'initial_ammo', 'heat_limit', 'cooling_per_s', 'duration_s',
                    'countdown_s'):
            self.assertIsNone(re.search(rf'(?<![A-Za-z_]){key}', page), key)


class StateMachine(unittest.TestCase):
    def setUp(self):
        self.run = tempfile.mkdtemp()
        self.loaded = scenario.load(VS)

    def tearDown(self):
        shutil.rmtree(self.run)

    def test_start_pause_resume_reset(self):
        s = match.status(self.run, self.loaded, now=100.0)
        self.assertEqual((s['state'], s['elapsed_s'], s['remaining_s']), ('idle', 0.0, None))
        self.assertTrue(s['placeholder'])
        match.act(self.run, 'start', now=100.0)
        self.assertEqual(match.status(self.run, self.loaded, now=130.0)['elapsed_s'], 30.0)
        match.act(self.run, 'pause', now=130.0)
        self.assertEqual(match.status(self.run, self.loaded, now=500.0)['elapsed_s'], 30.0)
        match.act(self.run, 'start', now=500.0)
        self.assertEqual(match.status(self.run, self.loaded, now=510.0)['elapsed_s'], 40.0)
        match.act(self.run, 'reset', now=520.0)
        s = match.status(self.run, self.loaded, now=600.0)
        self.assertEqual((s['state'], s['elapsed_s']), ('idle', 0.0))
        self.assertEqual([e['action'] for e in s['events']], ['start', 'pause', 'start', 'reset'])

    def test_refused_transitions(self):
        with self.assertRaises(match.MatchError):
            match.act(self.run, 'pause')
        match.act(self.run, 'start')
        with self.assertRaises(match.MatchError):
            match.act(self.run, 'start')
        with self.assertRaises(match.MatchError):
            match.act(self.run, 'explode')

    def test_robots_values_are_unknown_until_set_by_hand(self):
        robots = {r['id']: r for r in match.status(self.run, self.loaded)['robots']}
        self.assertEqual(set(robots), {'red_sentry', 'blue_opponent'})
        self.assertEqual(robots['red_sentry']['team'], 'red')
        for field in ('hp', 'ammo', 'heat'):
            self.assertEqual(robots['red_sentry'][field], {'value': None, 'source': 'unknown'})
        self.assertEqual(robots['red_sentry']['alive']['source'], 'placeholder')
        match.set_value(self.run, 'blue_opponent', 'hp', '0')
        match.set_value(self.run, 'red_sentry', 'ammo', 40)
        robots = {r['id']: r for r in match.status(self.run, self.loaded)['robots']}
        self.assertEqual(robots['blue_opponent']['hp'], {'value': 0, 'source': 'manual'})
        self.assertEqual(robots['blue_opponent']['alive'], {'value': False, 'source': 'manual'})
        self.assertEqual(robots['red_sentry']['ammo'], {'value': 40, 'source': 'manual'})
        match.act(self.run, 'reset')
        robots = {r['id']: r for r in match.status(self.run, self.loaded)['robots']}
        self.assertEqual(robots['blue_opponent']['hp']['source'], 'unknown')       # reset clears it
        for bad in (('red_sentry', 'hp', '-1'), ('red_sentry', 'hp', 'lots'), ('red_sentry', 'mana', 1)):
            with self.assertRaises(match.MatchError):
                match.set_value(self.run, *bad)

    def test_real_hp_range_is_enforced_without_changing_ammo_or_heat(self):
        self.assertEqual(match.HP_MAX, 400)
        for value in (0, 100, 251, 252, 400):
            match.set_value(self.run, 'red_sentry', 'hp', value)
            self.assertEqual(match.load(self.run)['manual']['red_sentry']['hp'], value)
        for value in (-1, 401, 1000, True, 100.5):
            with self.assertRaises(match.MatchError):
                match.set_value(self.run, 'red_sentry', 'hp', value)
        match.set_value(self.run, 'red_sentry', 'heat', 350)
        match.set_value(self.run, 'red_sentry', 'ammo', 65535)

    def test_hp_messages_and_the_page_use_the_real_scale(self):
        with self.assertRaises(match.MatchError) as caught:
            match.set_value(self.run, 'red_sentry', 'hp', 401)
        self.assertEqual(str(caught.exception), 'HP must be a whole number from 0 to 400')
        self.assertEqual(match.status(self.run, None)['hp_max'], 400)

    def test_values_come_from_the_rules_file_when_it_has_them(self):
        rules = match.rules()
        rules['match']['duration_s'] = 60
        rules['robots']['sentry']['max_hp'] = 123          # a test value, not a rule
        path = os.path.join(self.run, 'rules.yaml')
        with open(path, 'w') as handle:
            yaml.safe_dump(rules, handle)
        original, match.RULES_FILE = match.RULES_FILE, path
        try:
            match.act(self.run, 'start', now=0.0)
            s = match.status(self.run, self.loaded, now=45.0)
            self.assertEqual((s['remaining_s'], s['state']), (15.0, 'running'))
            sentry = s['robots'][0]
            self.assertEqual(sentry['hp'], {'value': 123, 'source': 'rules'})
            self.assertEqual(sentry['alive'], {'value': True, 'source': 'rules'})
            s = match.status(self.run, self.loaded, now=75.0)
            self.assertEqual((s['state'], s['remaining_s']), ('ended', 0.0))
        finally:
            match.RULES_FILE = original


if __name__ == '__main__':
    unittest.main()
