"""The Sentry's health scale: real competition HP, 0 to 400, written once per language.

Python: SENTRY_MAX_HP in simulation/sentry_sim/sentry_sim/health.py (arc_sim reads it through
arc_sim.sources.sentry_health). C++: kSentryMaxHp in simulation/sentry_sim/include/sentry_sim/
strategy.hpp. These tests hold the two together and check every reader uses them.
"""
import math
import os
import re
import unittest
import xml.etree.ElementTree as ET

from arc_sim import behavior_rules, match, paths
from arc_sim.sources import sentry_health

STRATEGY_HPP = os.path.join(paths.SIMULATION_DIR, 'sentry_sim', 'include', 'sentry_sim', 'strategy.hpp')
RULES_XML = os.path.join(paths.SIMULATION_DIR, 'sentry_sim', 'behavior_trees', 'sentry_rules.xml')
AUTONOMY = os.path.join(paths.SIMULATION_DIR, 'sentry_sim', 'sentry_sim', 'autonomy.py')
PAGE = os.path.join(paths.REPO_ROOT, 'arc_sim', 'launcher.html')


def read(path):
    with open(path, encoding='utf-8') as handle:
        return handle.read()


class Scale(unittest.TestCase):
    def test_the_sentry_has_400_hp(self):
        self.assertEqual(sentry_health.MAX_HP, 400)

    def test_python_and_cpp_agree(self):
        cpp = re.search(r'constexpr int kSentryMaxHp = (\d+);', read(STRATEGY_HPP))
        self.assertIsNotNone(cpp, 'kSentryMaxHp is not in strategy.hpp')
        self.assertEqual(int(cpp.group(1)), sentry_health.MAX_HP)

    def test_the_cpp_range_check_uses_the_constant(self):
        source = read(STRATEGY_HPP)
        self.assertIn('maximum = kSentryMaxHp;', source)
        self.assertNotRegex(source, r'stat_ = Stat::Hp; maximum = \d')

    def test_python_and_cpp_recognize_the_same_old_header(self):
        cpp = re.search(r'text\.find\("([^"]+)"\)', read(STRATEGY_HPP))
        self.assertEqual(cpp.group(1), behavior_rules.OLD_HP_SCALE_MARK)

    def test_every_python_reader_uses_the_constant(self):
        self.assertEqual(match.HP_MAX, sentry_health.MAX_HP)
        self.assertEqual(behavior_rules.STAT_MAX['hp'], sentry_health.MAX_HP)
        health, = [o for o in behavior_rules.OPTIONS['stats'] if o['value'] == 'hp']
        self.assertEqual(health['max'], sentry_health.MAX_HP)
        self.assertEqual(health['label'], 'health (0–400)')
        autonomy = read(AUTONOMY)
        self.assertIn("'current_hp': SENTRY_MAX_HP", autonomy)
        self.assertIn("'minimum_hp': VALIDATION_MINIMUM_HP", autonomy)

    def test_the_page_writes_no_hp_range_of_its_own(self):
        page = read(PAGE)
        for stale in ('0–100', '0-100', 'max="100"', '"hp" ? 100'):
            self.assertNotIn(stale, page)
        self.assertIn('m.hp_max', page)


class DefaultRules(unittest.TestCase):
    def test_the_retreat_boundary_is_63_percent_of_full_health(self):
        self.assertEqual(sentry_health.VALIDATION_MINIMUM_HP, 252)
        self.assertEqual(sentry_health.VALIDATION_MINIMUM_HP, round(0.63 * sentry_health.MAX_HP))

    def test_the_shipped_rules_use_it(self):
        hp, = [c for c in ET.parse(RULES_XML).getroot().iter('CompareStat') if c.get('stat') == 'hp']
        self.assertEqual((hp.get('op'), int(hp.get('value'))), ('lt', sentry_health.VALIDATION_MINIMUM_HP))
        # 63 of 100 and 252 of 400 split health at the same fraction.
        self.assertTrue(math.isclose(63 / 100, 252 / sentry_health.MAX_HP))

    def test_the_shipped_note_stays_true(self):
        text = read(RULES_XML)
        self.assertIn('stat hp (0-400, real HP)', text)
        self.assertIn("252 is 63 % of the Sentry's 400.", text)
        self.assertIsNone(behavior_rules.scale_warning(text))


if __name__ == '__main__':
    unittest.main()
