"""arc_sim.behavior_rules: the boxes, their XML, and what the dashboard warns about.

The accept/refuse corpus is shared with test_strategy_ros.py, which sends the same
documents to a real sentry_tree.
"""
import pathlib
import re
import sys
import unittest
from unittest import mock

from arc_sim import behavior_rules as rules

REPO = pathlib.Path(__file__).resolve().parents[2]
TREES = REPO / 'simulation/sentry_sim/behavior_trees'
sys.path.insert(0, str(REPO / 'simulation/sentry_sim/test'))
import rules_corpus  # noqa: E402


def cond(stat='hp', op='lt', value=50, subject='self'):
    return {'subject': subject, 'stat': stat, 'op': op, 'value': value}


def box(name, *conditions, action='retreat_home'):
    return {'name': name, 'conditions': list(conditions), 'action': action}


def ruleset(*boxes, default='patrol', default_name='Default'):
    return {'boxes': list(boxes), 'default': default, 'default_name': default_name}


def verdict(text):
    """(accepted, first reason) as the robot's loader would decide."""
    try:
        parsed = rules.parse(text)
    except rules.RulesError as error:
        return False, str(error)
    errors = rules.loader_errors(parsed)
    return not errors, errors[0]['message'] if errors else ''


def kinds(items):
    return [item['kind'] for item in items]


class RoundTrip(unittest.TestCase):
    def test_the_shipped_file_comes_back_byte_for_byte(self):
        text = (TREES / 'sentry_rules.xml').read_text()
        self.assertEqual(rules.to_xml(rules.parse(text)), text)

    def assert_round_trip(self, data):
        self.assertEqual(rules.parse(rules.to_xml(data)), data)

    def test_default_only(self):
        self.assert_round_trip(ruleset(default='hold_position', default_name='Stay'))

    def test_one_and_several_conditions(self):
        self.assert_round_trip(ruleset(box('A', cond()), box('B', cond('heat', 'gt', 10), cond('ammo', 'ge', 0))))

    def test_one_condition_is_a_bare_compare_and_several_a_sequence(self):
        one = rules.to_xml(ruleset(box('A', cond())))
        two = rules.to_xml(ruleset(box('A', cond(), cond('heat'))))
        self.assertNotIn('<Sequence>', one)
        self.assertIn('<Sequence>', two)

    def test_names_that_need_escaping(self):
        self.assert_round_trip(ruleset(box('Low & "bad" <hp> \'x\'', cond())))

    def test_the_most_boxes_the_loader_takes(self):
        self.assert_round_trip(ruleset(*[box(f'B{i}', cond(value=i % 100)) for i in range(rules.MAX_BOXES)]))

    def test_edited_rules_do_not_claim_to_be_the_old_policy(self):
        shipped = rules.parse((TREES / 'sentry_rules.xml').read_text())
        self.assertIn('RobotHealthy', rules.to_xml(shipped))
        shipped['boxes'][0]['conditions'][0]['value'] = 40
        self.assertNotIn('RobotHealthy', rules.to_xml(shipped))
        self.assertEqual(rules.parse(rules.to_xml(shipped)), shipped)

    def test_the_limit_is_the_bridges(self):
        source = (REPO / 'simulation/arc_dashboard/dashboard_bridge.py').read_text()
        self.assertEqual(rules.MAX_XML_BYTES, 64 * 1024)
        self.assertIn('RULES_POST_LIMIT = 64 * 1024', source)

    def test_generated_text_is_accepted(self):
        self.assertEqual(verdict(rules.to_xml(ruleset(box('A', cond(), cond('heat'))))), (True, ''))


class LoaderParity(unittest.TestCase):
    def test_the_corpus_gets_the_loaders_verdict(self):
        for name, text, valid in rules_corpus.CASES:
            with self.subTest(name):
                self.assertEqual(verdict(text)[0], valid, verdict(text)[1])

    def test_what_only_the_editor_refuses(self):
        for name, text in rules_corpus.EDITOR_STRICTER:
            with self.subTest(name):
                self.assertFalse(verdict(text)[0])

    def test_reasons_use_the_loaders_words(self):
        expected = {
            'non-self subject': 'has no simulation source', 'points': 'not wired', 'being hit': 'not wired',
            'time left': 'not wired', 'unknown stat': 'unknown stat', 'unknown op': 'op must be',
            'fraction': 'whole number', 'negative': 'whole number', 'hp above its limit': 'from 0 to 400',
            'heat range': 'from 0 to 65535', 'blackboard value': 'literal', 'missing value': 'missing value',
            'unknown action': 'unknown action', 'missing action': 'missing action',
            'self recursion': 'SubTree is not allowed', 'other control': 'must be a WhileDoElse box',
            'no Decide in box': 'must end in Decide', 'no default': 'must be a WhileDoElse box',
            'Decide in condition': 'may AND only', 'two trees': 'exactly one', 'wrong ID': 'exactly one',
            'include': 'include is not allowed', '64 boxes': 'more than 64 boxes',
        }
        corpus = {name: text for name, text, _ in rules_corpus.CASES}
        for name, words in expected.items():
            with self.subTest(name):
                self.assertIn(words, verdict(corpus[name])[1])

    def test_deep_nesting_is_an_error_not_a_crash(self):
        text = '<root><BehaviorTree ID="Rules">' + '<a>' * 20000 + '</a>' * 20000 + '</BehaviorTree></root>'
        self.assertFalse(verdict(text)[0])

    def test_actions_are_the_branches_of_the_match_tree(self):
        match = (TREES / 'sentry_match.xml').read_text()
        self.assertEqual(set(re.findall(r'<ActionIs[^>]*action="(\w+)"', match)), set(rules.ACTIONS))


class Options(unittest.TestCase):
    def test_wired_entries_are_what_the_loader_takes(self):
        self.assertEqual({o['value'] for o in rules.OPTIONS['stats'] if o['wired']}, set(rules.STAT_MAX))
        self.assertEqual([o['value'] for o in rules.OPTIONS['subjects'] if o['wired']], ['self'])
        self.assertEqual([o['value'] for o in rules.OPTIONS['ops']], list(rules.OPS))
        self.assertEqual([o['value'] for o in rules.OPTIONS['actions']], list(rules.ACTIONS))

    def test_unwired_entries_are_refused_until_they_are_wired(self):
        for stat in (o['value'] for o in rules.OPTIONS['stats'] if not o['wired']):
            self.assertIn('not wired', rules.condition_error(cond(stat)))
        for subject in (o['value'] for o in rules.OPTIONS['subjects'] if not o['wired']):
            self.assertIn('no simulation source', rules.condition_error(cond(subject=subject)))

    def test_the_stat_limits_are_shown(self):
        for option in rules.OPTIONS['stats']:
            if option['wired']:
                self.assertEqual(option['max'], rules.STAT_MAX[option['value']])


class Check(unittest.TestCase):
    def test_valid_rules_give_xml(self):
        result = rules.check(ruleset(box('A', cond())))
        self.assertTrue(result['ok'])
        self.assertEqual(result['errors'], [])
        self.assertEqual(verdict(result['xml']), (True, ''))

    def test_a_bad_condition_is_placed_on_its_box_and_row(self):
        result = rules.check(ruleset(box('A', cond()), box('B', cond(), cond(value=401))))
        self.assertFalse(result['ok'])
        self.assertIsNone(result['xml'])
        self.assertEqual(result['errors'], [{'box': 1, 'condition': 1, 'message': 'hp value must be from 0 to 400'}])

    def test_a_box_needs_a_condition(self):
        self.assertEqual(rules.check(ruleset(box('A')))['errors'][0]['box'], 0)

    def test_a_bad_action_and_a_bad_default(self):
        result = rules.check(ruleset(box('A', cond(), action='attack'), default='dance'))
        self.assertEqual([e['box'] for e in result['errors']], [0, None])

    def test_more_boxes_than_the_loader_takes(self):
        many = ruleset(*[box(f'B{i}', cond(value=i % 100)) for i in range(rules.MAX_BOXES + 1)])
        self.assertIn('more than 64 boxes', rules.check(many)['errors'][0]['message'])

    def test_duplicate_names_block_apply(self):
        result = rules.check(ruleset(box('A', cond()), box('A', cond(value=60))))
        self.assertFalse(result['ok'])
        self.assertEqual(result['errors'][0]['box'], 1)
        self.assertIn('already named A', result['errors'][0]['message'])

    def test_a_box_cannot_share_the_defaults_name(self):
        self.assertFalse(rules.check(ruleset(box('Default', cond())))['ok'])

    def test_names_must_be_usable(self):
        for name in ('', '   ', 'x' * (rules.MAX_NAME + 1), 'two\nlines', '\ud800'):
            with self.subTest(name):
                self.assertFalse(rules.check(ruleset(box(name, cond())))['ok'])
        self.assertTrue(rules.check(ruleset(box('x' * rules.MAX_NAME, cond())))['ok'])

    def test_the_default_needs_a_usable_name_too(self):
        self.assertFalse(rules.check(ruleset(default_name=' '))['ok'])

    def test_an_oversized_document_is_an_error(self):
        result = rules.check(ruleset(box('A', *[cond() for _ in range(2000)])))
        self.assertFalse(result['ok'])
        self.assertIsNone(result['xml'])
        self.assertIn('larger than 64 KB', result['errors'][0]['message'])

    def test_oversized_text_is_refused(self):
        self.assertIn('larger than', verdict(' ' * (rules.MAX_XML_BYTES + 1))[1])


class RealHp(unittest.TestCase):
    def test_health_takes_0_to_400(self):
        self.assertTrue(rules.check(ruleset(box('A', cond(value=400))))['ok'])
        self.assertTrue(rules.check(ruleset(box('A', cond(op='ge', value=0))))['ok'])
        for value in (401, 1000, 65535):
            with self.subTest(value):
                result = rules.check(ruleset(box('A', cond(value=value))))
                self.assertEqual(result['errors'][0]['message'], 'hp value must be from 0 to 400')

    def test_heat_and_ammo_keep_their_ranges(self):
        for stat in ('heat', 'ammo'):
            with self.subTest(stat):
                self.assertTrue(rules.check(ruleset(box('A', cond(stat, 'lt', 65535))))['ok'])
                self.assertFalse(rules.check(ruleset(box('A', cond(stat, 'lt', 65536))))['ok'])

    def test_the_shipped_defaults_converted_to_252(self):
        shipped = rules.parse((TREES / 'sentry_rules.xml').read_text())
        self.assertEqual(shipped['boxes'][0]['conditions'][0], cond('hp', 'lt', 252))
        self.assertEqual(shipped, rules._SHIPPED)

    def test_a_file_from_the_old_scale_is_named_not_reinterpreted_silently(self):
        old = (TREES / 'sentry_rules.xml').read_text().replace(
            'stat hp (0-400, real HP), heat, or ammo (the\n     dashboard',
            'stat hp (0-100), heat, or ammo (the dashboard').replace('value="252"', 'value="63"')
        self.assertIn('stat hp (0-100)', old)
        warning = rules.scale_warning(old)
        self.assertIn('0-400', warning)
        self.assertIn('hp lt 63 becomes hp lt 252', warning)
        # The values themselves are read as written.
        self.assertEqual(rules.parse(old)['boxes'][0]['conditions'][0]['value'], 63)
        self.assertIsNone(rules.scale_warning(rules.to_xml(rules.parse(old))))


class Normalize(unittest.TestCase):
    def test_numbers_may_arrive_as_text(self):
        data = rules.normalize(ruleset(box('A', cond(value='50'))))
        self.assertEqual(data['boxes'][0]['conditions'][0]['value'], 50)

    def test_text_that_is_not_a_number_stays_for_the_validator(self):
        data = rules.normalize(ruleset(box('A', cond(value='6.5'))))
        self.assertEqual(rules.check(data)['errors'][0]['message'], 'value must be a whole number')

    def test_wrong_shapes(self):
        good = box('A', cond())
        for bad in ([], {}, {'boxes': 1}, {'boxes': [1], 'default': 'patrol'}, {'boxes': [], 'default': 3},
                    ruleset(box('A', 1)), ruleset(box('A', cond(value=True))), ruleset(box('A', cond(value=None))),
                    ruleset(box('A', cond(stat=3))), ruleset(dict(good, name=4)), ruleset(dict(good, action=None)),
                    ruleset(dict(good, conditions={}))):
            with self.subTest(bad):
                with self.assertRaises(rules.RulesError):
                    rules.normalize(bad)

    def test_the_default_name_is_optional(self):
        data = rules.normalize({'boxes': [], 'default': 'patrol'})
        self.assertEqual(data['default_name'], 'Default')


class Warnings(unittest.TestCase):
    def analyze(self, *boxes):
        return rules.analyze(ruleset(*boxes))

    def test_the_shipped_rules_warn_about_nothing(self):
        warnings, notes = rules.analyze(rules.parse((TREES / 'sentry_rules.xml').read_text()))
        self.assertEqual(warnings, [])
        self.assertEqual([n['message'] for n in notes],
                         ['Health at or above 252 with heat at or below 350 falls through to Otherwise.'])

    def test_an_earlier_box_always_catches_a_later_one(self):
        warnings, _ = self.analyze(box('Wide', cond(value=60)), box('Narrow', cond(value=30)))
        self.assertEqual(kinds(warnings), ['shadowed'])
        self.assertEqual(warnings[0]['box'], 1)
        self.assertEqual(warnings[0]['message'], 'Narrow can never fire: "Wide" always catches it first.')

    def test_several_earlier_boxes_together_can_shadow(self):
        warnings, _ = self.analyze(box('Low', cond(value=30)), box('High', cond(op='ge', value=30)), box('Any', cond('hp', 'le', 80)))
        self.assertEqual(kinds(warnings), ['shadowed'])
        self.assertEqual(warnings[0]['box'], 2)
        self.assertIn('the boxes above', warnings[0]['message'])

    def test_a_box_that_can_still_fire_is_not_shadowed(self):
        warnings, _ = self.analyze(box('Low', cond(value=30)), box('Wider', cond(value=60)))
        self.assertEqual(warnings, [])

    def test_a_contradiction_inside_one_box(self):
        warnings, _ = self.analyze(box('Odd', cond(value=50), cond(op='gt', value=80)))
        self.assertEqual(kinds(warnings), ['contradiction'])
        self.assertEqual(warnings[0]['message'],
                         'Odd: these conditions can never all hold (health is below 50, health is above 80).')

    def test_equal_to_two_values_is_a_contradiction(self):
        warnings, _ = self.analyze(box('Odd', cond(op='eq', value=5), cond(op='eq', value=6)))
        self.assertEqual(kinds(warnings), ['contradiction'])

    def test_below_zero_is_a_contradiction(self):
        warnings, _ = self.analyze(box('Never', cond(value=0)))
        self.assertEqual(kinds(warnings), ['contradiction'])

    def test_a_contradictory_box_shadows_nothing(self):
        warnings, _ = self.analyze(box('Odd', cond(value=50), cond(op='gt', value=80)), box('Next', cond(value=60)))
        self.assertEqual(kinds(warnings), ['contradiction'])

    def test_unknown_ammo_gets_past_an_ammo_box(self):
        """No ammo condition matches an unknown value, so the box below can still fire."""
        warnings, _ = self.analyze(box('Any ammo', cond('ammo', 'ge', 0)), box('Next', cond('hp', 'ge', 0)))
        self.assertEqual(warnings, [])

    def test_a_box_that_has_errors_is_left_out(self):
        warnings, _ = self.analyze(box('Bad', cond(value=401)), box('Wide', cond(value=60)), box('Narrow', cond(value=30)))
        self.assertEqual([w['box'] for w in warnings], [2])

    def test_fall_through_is_a_note_in_the_words_on_the_screen(self):
        warnings, notes = self.analyze(box('Low', cond('hp', 'le', 50)), box('Full', cond('ammo', 'gt', 50)))
        self.assertEqual(warnings, [])
        self.assertEqual([n['message'] for n in notes],
                         ['Health above 50 with ammo at or below 50 falls through to Otherwise.'])
        self.assertEqual(kinds(notes), ['fallthrough'])

    def test_nothing_falls_through_when_every_value_is_covered(self):
        _, notes = self.analyze(box('Low', cond(value=50)), box('High', cond(op='ge', value=50)))
        self.assertEqual(notes, [])

    def test_no_boxes_at_all(self):
        _, notes = rules.analyze(ruleset())
        self.assertEqual([n['message'] for n in notes], ['Every value falls through to Otherwise.'])

    def test_a_single_value_falls_through(self):
        _, notes = self.analyze(box('Low', cond(value=50)), box('High', cond(op='gt', value=50)))
        self.assertEqual([n['message'] for n in notes], ['Health at 50 falls through to Otherwise.'])

    def test_many_ranges_are_summarized(self):
        boxes = [box(f'B{value}', cond(op='eq', value=value)) for value in range(10, 90, 10)]
        _, notes = self.analyze(*boxes)
        self.assertEqual(len(notes), 4)
        self.assertRegex(notes[-1]['message'], r'^\d+ more ranges fall through to Otherwise\.$')

    def test_the_most_boxes_can_be_analyzed(self):
        boxes = [box(f'B{i}', cond(op='eq', value=i % 100), cond('heat', 'gt', i), cond('ammo', 'lt', i + 1))
                 for i in range(rules.MAX_BOXES)]
        warnings, notes = self.analyze(*boxes)
        self.assertEqual(warnings, [])
        self.assertTrue(notes)

    def test_too_many_combinations_is_said_plainly(self):
        with mock.patch.object(rules, '_MAX_REGIONS', 1):
            warnings, notes = self.analyze(box('Low', cond(value=50), cond('heat', 'lt', 9)), box('Other', cond('ammo', 'lt', 3)))
        self.assertEqual(warnings, [])
        self.assertEqual(kinds(notes), ['too_complex'])


if __name__ == '__main__':
    unittest.main()
