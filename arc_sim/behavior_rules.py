"""The Sentry's rule boxes: sentry_rules.xml text and back, and the checks the dashboard shows.

No ROS. The dashboard's browser code calls these through the launcher, so there
is one validator. A rule set is plain data:

    {'boxes': [{'name': 'Low health retreat', 'action': 'retreat_home',
                'conditions': [{'subject': 'self', 'stat': 'hp', 'op': 'lt', 'value': 252}]}],
     'default': 'patrol', 'default_name': 'Default'}

Conditions in one box are ANDed. Boxes are checked top to bottom, the first
whose conditions hold decides, and the default decides when none does.

parse() and loader_errors() accept and reject what the C++ loader does
(load_rules and CompareStatNode in simulation/sentry_sim/include/sentry_sim/
strategy.hpp); simulation/sentry_sim/test/rules_corpus.py holds the cases that
both the host tests and the real sentry_tree are run against. editor_errors()
adds what the dashboard needs on top: unique names, because the firing box is
found by name.
"""
import json
import re
from xml.etree import ElementTree
from xml.sax.saxutils import quoteattr

from .sources.sentry_health import MAX_HP, VALIDATION_MINIMUM_HP

ACTIONS = ('patrol', 'retreat_home', 'hold_position')     # the ActionIs branches of sentry_match.xml
OPS = ('lt', 'le', 'eq', 'ge', 'gt')
STAT_MAX = {'hp': MAX_HP, 'heat': 65535, 'ammo': 65535}     # hp: real HP (sentry_sim/health.py)
NOT_WIRED_STATS = ('points', 'attacked', 'time_left')
# loader: `box > 64` is checked before the final Decide, which counts as a box.
MAX_BOXES = 63
MAX_NAME = 80
MAX_XML_BYTES = 64 * 1024             # RULES_POST_LIMIT in dashboard_bridge.py

# What the dashboard's dropdowns offer. Entries with wired False are shown greyed.
OPTIONS = {
    'subjects': [{'value': 'self', 'label': 'self', 'wired': True},
                 {'value': 'ally', 'label': 'ally', 'wired': False},
                 {'value': 'enemy', 'label': 'enemy', 'wired': False},
                 {'value': 'outpost', 'label': 'outpost', 'wired': False},
                 {'value': 'base', 'label': 'base', 'wired': False}],
    'ops': [{'value': 'lt', 'label': 'is below'}, {'value': 'le', 'label': 'at or below'},
            {'value': 'eq', 'label': 'is at'}, {'value': 'ge', 'label': 'at or above'},
            {'value': 'gt', 'label': 'is above'}],
    'stats': [{'value': 'hp', 'label': f'health (0\u2013{MAX_HP})', 'wired': True, 'max': MAX_HP},
              {'value': 'heat', 'label': 'heat', 'wired': True, 'max': 65535},
              {'value': 'ammo', 'label': 'ammo', 'wired': True, 'max': 65535},
              {'value': 'time_left', 'label': 'time left in stage', 'wired': False},
              {'value': 'points', 'label': 'points', 'wired': False},
              {'value': 'attacked', 'label': 'being hit', 'wired': False}],
    'actions': [{'value': 'patrol', 'label': 'go to objective (patrol)'},
                {'value': 'retreat_home', 'label': 'retreat to home'},
                {'value': 'hold_position', 'label': 'hold position'}],
}

# Kept word for word in the file, so unchanged rules write back unchanged.
_HEADER = f'''<?xml version="1.0"?>
<!-- Sentry rule boxes, BehaviorTree.CPP v3 format. sentry_match.xml ticks
     this tree only while the referee, clock, match and action guards pass.
     Boxes are checked top to bottom and the first match decides. Each box is
     WhileDoElse(condition, Decide, next box); a Sequence of CompareStat nodes
     ANDs several conditions. The final Decide is the default.
     CompareStat: subject self; stat hp (0-{MAX_HP}, real HP), heat, or ammo (the
     dashboard's manual simulation value; an unknown ammo value never matches);
     op lt, le, eq, ge or gt; value a whole number.
     Decide actions: patrol, retreat_home, hold_position (see RuleAction).'''
# True only of the rules that shipped, so it is not written over edited ones.
_SHIPPED_NOTE = (f'\n     These defaults keep the earlier RobotHealthy(63, 350) policy on real HP:'
                 f'\n     {VALIDATION_MINIMUM_HP} is 63 % of the Sentry\'s {MAX_HP}.')
_SHIPPED = {'boxes': [{'name': 'Low health retreat', 'action': 'retreat_home',
                       'conditions': [{'subject': 'self', 'stat': 'hp', 'op': 'lt', 'value': VALIDATION_MINIMUM_HP}]},
                      {'name': 'Overheat retreat', 'action': 'retreat_home',
                       'conditions': [{'subject': 'self', 'stat': 'heat', 'op': 'gt', 'value': 350}]}],
            'default': 'patrol', 'default_name': 'Default'}

_EXPLICIT_TAGS = ('Action', 'Condition', 'Control', 'Decorator')    # <Action ID="Decide"/> form
_DIGITS = re.compile(r'[0-9]+\Z')
_MAX_REGIONS = 5000


class RulesError(ValueError):
    """Rules text or data that cannot be read as rule boxes at all."""


# The header line ArcSim wrote into rules files while HP was 0-100 (says_old_hp_scale in strategy.hpp).
OLD_HP_SCALE_MARK = 'stat hp (0-100)'


def scale_warning(text):
    """A warning for rules text whose header says hp is 0-100, or None. Its hp values are
    read as real HP, 0 to MAX_HP, unconverted: hp lt 63 now means below 63 of 400."""
    if OLD_HP_SCALE_MARK not in text:
        return None
    return (f'This file says hp is 0-100. HP is now real HP, 0-{MAX_HP}, and its hp values were not '
            f'converted: multiply them by {MAX_HP // 100} to keep their meaning '
            f'(hp lt 63 becomes hp lt {63 * MAX_HP // 100}).')


# ---------------------------------------------------------------- XML to boxes

def _node_id(element):
    return element.get('ID', '') if element.tag in _EXPLICIT_TAGS else element.tag


def _node_name(element):
    return element.get('name', _node_id(element))


def _check_attributes(element, ports):
    """BT.CPP refuses an attribute that is not a declared port of the node."""
    allowed = set(ports) | {'name', 'ID'}
    for key in element.attrib:
        if key not in allowed:
            raise RulesError(f'rules: node {_node_name(element)} has no port {key}')


def _children(element):
    return list(element)


def _check_tags(tree):
    """What BT.CPP's verifyXML requires of the explicit tags, whatever their ID names."""
    for element in tree.iter():     # iterative, so absurdly deep nesting is not a crash
        count = len(element)
        if element.tag in _EXPLICIT_TAGS and not element.get('ID'):
            raise RulesError(f'rules: <{element.tag}> must have an ID')
        if element.tag in ('Action', 'Condition') and count:
            raise RulesError(f'rules: <{element.tag}> must not have children')
        if element.tag == 'Control' and not count:
            raise RulesError('rules: <Control> must have at least one child')
        if element.tag == 'Decorator' and count != 1:
            raise RulesError('rules: <Decorator> must have exactly one child')


def _read_condition(element):
    name = _node_name(element)
    if _node_id(element) != 'CompareStat':
        raise RulesError(f'rules: box {name} may AND only CompareStat conditions')
    _check_attributes(element, ('subject', 'stat', 'op', 'value'))
    if _children(element):
        raise RulesError(f'rules: {name} must not have children')
    value = element.get('value', '')
    return {'subject': element.get('subject', 'self'), 'stat': element.get('stat', ''),
            'op': element.get('op', ''),
            'value': int(value) if _DIGITS.match(value) and len(value) <= 5 else value}


def _read_decide(element):
    """(name, action) of a Decide leaf."""
    name = _node_name(element)
    if _node_id(element) != 'Decide':
        raise RulesError(f'rules: box {name} must end in Decide')
    _check_attributes(element, ('action',))
    if _children(element):
        raise RulesError(f'rules: {name} must not have children')
    return name, element.get('action', '')


def parse(text):
    """Rule boxes from rules text. RulesError when the loader would refuse its shape;
    a wrong stat, op, value or action is left for loader_errors() to report per box."""
    if len(text.encode('utf-8', 'replace')) > MAX_XML_BYTES:
        raise RulesError(f'rules: larger than {MAX_XML_BYTES // 1024} KB')
    # Same plain search as the loader: BT.CPP v3 has no recursion check.
    for tag in ('<SubTree', '<include'):
        if tag in text:
            raise RulesError(f'rules: {tag[1:]} is not allowed in a rules file')
    if '<!DOCTYPE' in text or '<!ENTITY' in text:
        raise RulesError('rules: a document type is not allowed in a rules file')
    try:
        root = ElementTree.fromstring(text)
    except (ElementTree.ParseError, ValueError) as error:
        raise RulesError(f'rules: not valid XML: {error}') from None
    if root.tag != 'root':
        raise RulesError('rules: the document element must be root')
    trees = root.findall('BehaviorTree')
    if len(trees) != 1 or trees[0].get('ID') != 'Rules':
        raise RulesError('rules: the file must define exactly one BehaviorTree, ID Rules')
    if len(trees[0]) != 1:
        raise RulesError('rules: BehaviorTree Rules must have exactly one child')
    _check_tags(trees[0])
    node, boxes, box = trees[0][0], [], 1
    while True:
        if box > 64:
            raise RulesError('rules: more than 64 boxes')
        if _node_id(node) == 'Decide':
            default_name, default = _read_decide(node)
            return {'boxes': boxes, 'default': default, 'default_name': default_name}
        if _node_id(node) != 'WhileDoElse' or len(node) != 3:
            raise RulesError(f'rules: {_node_name(node)} must be a WhileDoElse box or the final Decide')
        _check_attributes(node, ())
        condition, decide, node = list(node)
        if _node_id(condition) == 'Sequence':
            _check_attributes(condition, ())
            if not _children(condition):
                raise RulesError(f'rules: box {_node_name(condition)} has no condition')
            conditions = [_read_condition(term) for term in condition]
        elif _node_id(condition) == 'CompareStat':
            conditions = [_read_condition(condition)]
        else:
            raise RulesError(f'rules: box {_node_name(condition)} condition must be CompareStat or Sequence')
        name, action = _read_decide(decide)
        boxes.append({'name': name, 'conditions': conditions, 'action': action})
        box += 1


# ---------------------------------------------------------------- boxes to XML

def _compare(condition, indent):
    return (f'{indent}<CompareStat subject={quoteattr(str(condition["subject"]))} '
            f'stat={quoteattr(str(condition["stat"]))} op={quoteattr(str(condition["op"]))} '
            f'value={quoteattr(str(condition["value"]))}/>\n')


def _decide(name, action, indent):
    return f'{indent}<Decide name={quoteattr(name)} action={quoteattr(str(action))}/>\n'


def to_xml(rules):
    """The rules file text for valid rules."""
    boxes = rules['boxes']
    indent = '    ' + '  ' * len(boxes)
    body = _decide(rules.get('default_name', 'Default'), rules['default'], indent)
    for depth, box in reversed(list(enumerate(boxes))):
        outer = '    ' + '  ' * depth
        inner = outer + '  '
        if len(box['conditions']) == 1:
            condition = _compare(box['conditions'][0], inner)
        else:
            condition = (f'{inner}<Sequence>\n'
                         + ''.join(_compare(c, inner + '  ') for c in box['conditions'])
                         + f'{inner}</Sequence>\n')
        body = (f'{outer}<WhileDoElse name={quoteattr(box["name"])}>\n{condition}'
                f'{_decide(box["name"], box["action"], inner)}{body}{outer}</WhileDoElse>\n')
    shipped = (dict(rules, default_name=rules.get('default_name', 'Default')) == _SHIPPED)
    header = f'{_HEADER}{_SHIPPED_NOTE if shipped else ""} -->\n'
    return (f'{header}<root main_tree_to_execute="Rules">\n  <BehaviorTree ID="Rules">\n'
            f'{body}  </BehaviorTree>\n</root>\n')


# ---------------------------------------------------------------- validation

def normalize(data):
    """Rule boxes from the dashboard's JSON. RulesError when its shape is wrong."""
    if not isinstance(data, dict) or not isinstance(data.get('boxes'), list):
        raise RulesError('rules must be an object with a list of boxes')
    boxes = []
    for box in data['boxes']:
        if (not isinstance(box, dict) or not isinstance(box.get('name'), str)
                or not isinstance(box.get('action'), str) or not isinstance(box.get('conditions'), list)):
            raise RulesError('every box needs a name, an action and a list of conditions')
        conditions = []
        for condition in box['conditions']:
            if not isinstance(condition, dict):
                raise RulesError('every condition must be an object')
            fields = [condition.get(key) for key in ('subject', 'stat', 'op')]
            value = condition.get('value')
            if not all(isinstance(field, str) for field in fields) or isinstance(value, bool) \
                    or not isinstance(value, (int, str)):
                raise RulesError('every condition needs a subject, stat, op and value')
            if isinstance(value, str) and _DIGITS.match(value) and len(value) <= 5:
                value = int(value)
            conditions.append(dict(zip(('subject', 'stat', 'op'), fields), value=value))
        boxes.append({'name': box['name'], 'conditions': conditions, 'action': box['action']})
    default_name = data.get('default_name', 'Default')
    if not isinstance(data.get('default'), str) or not isinstance(default_name, str):
        raise RulesError('rules need a default action')
    return {'boxes': boxes, 'default': data['default'], 'default_name': default_name}


def _is_blackboard_pointer(text):
    return len(text) >= 3 and text.endswith('}') and (text.startswith('{')
                                                      or (len(text) >= 4 and text.startswith('${')))


def _literal_error(key, text):
    if not text:
        return f'missing {key}'
    if _is_blackboard_pointer(text):
        return f'{key} must be a literal value'
    return None


def condition_error(condition):
    """Why the loader refuses a condition, or None. The checks run in CompareStatNode's order."""
    subject = str(condition['subject'])
    error = _literal_error('subject', subject)
    if error:
        return error
    if subject != 'self':
        return f'subject {subject} has no simulation source; use self'
    stat = str(condition['stat'])
    error = _literal_error('stat', stat)
    if error:
        return error
    if stat in NOT_WIRED_STATS:
        return f'stat {stat} is not wired in the simulation'
    if stat not in STAT_MAX:
        return f'unknown stat {stat}'
    op = str(condition['op'])
    error = _literal_error('op', op)
    if error:
        return error
    if op not in OPS:
        return 'op must be lt, le, eq, ge or gt'
    text = str(condition['value'])
    error = _literal_error('value', text)
    if error:
        return error
    if len(text) > 5 or not _DIGITS.match(text):
        return 'value must be a whole number'
    if int(text) > STAT_MAX[stat]:
        return f'{stat} value must be from 0 to {STAT_MAX[stat]}'
    return None


def _action_error(name, action):
    error = _literal_error('action', action)
    if error:
        return error
    if action not in ACTIONS:
        return f'box {name} chooses unknown action {action}'
    return None


def loader_errors(rules):
    """What the C++ loader refuses in well-shaped rules, as
    [{'box': index or None for the default, 'condition': index or None, 'message': text}]."""
    errors = []
    if len(rules['boxes']) > MAX_BOXES:
        errors.append({'box': None, 'condition': None, 'message': 'rules: more than 64 boxes'})
    for index, box in enumerate(rules['boxes']):
        if not box['conditions']:
            errors.append({'box': index, 'condition': None, 'message': f'box {box["name"]} has no condition'})
        for number, condition in enumerate(box['conditions']):
            message = condition_error(condition)
            if message:
                errors.append({'box': index, 'condition': number, 'message': message})
        message = _action_error(box['name'], box['action'])
        if message:
            errors.append({'box': index, 'condition': None, 'message': message})
    message = _action_error(rules.get('default_name', 'Default'), rules['default'])
    if message:
        errors.append({'box': None, 'condition': None, 'message': message})
    return errors


def _name_error(name):
    if not name.strip():
        return 'every box needs a name'
    if len(name) > MAX_NAME:
        return f'a box name can be at most {MAX_NAME} characters'
    if any(ord(c) < 32 or 0xD800 <= ord(c) <= 0xDFFF or ord(c) >= 0xFFFE for c in name):
        return 'a box name cannot contain control characters'
    return None


def editor_errors(rules):
    """What the dashboard requires beyond the loader. The firing box is found by name,
    so names must be present and unique, including the default's."""
    default_name = rules.get('default_name', 'Default')
    errors, seen = [], {default_name}
    message = _name_error(default_name)
    if message:
        errors.append({'box': None, 'condition': None, 'message': message})
    for index, box in enumerate(rules['boxes']):
        name = box['name']
        message = _name_error(name) or (f'another box is already named {name}' if name in seen else None)
        if message:
            errors.append({'box': index, 'condition': None, 'message': message})
        seen.add(name)
    return errors


# ---------------------------------------------------------------- warnings

# Unknown ammo is -1 here: it is a state a box can see, and no ammo condition matches it.
_UNKNOWN_AMMO = -1
_DOMAIN = {'hp': (0, MAX_HP), 'heat': (0, 65535), 'ammo': (_UNKNOWN_AMMO, 65535)}
_LABEL = {'hp': 'health', 'heat': 'heat', 'ammo': 'ammo'}


class _TooComplex(Exception):
    pass


def _region(box):
    """The stat values a box matches, {stat: (low, high)}; None if no value can match."""
    region = dict(_DOMAIN)
    for condition in box['conditions']:
        stat, op, value = condition['stat'], condition['op'], int(condition['value'])
        low, high = region[stat]
        if stat == 'ammo':
            low = max(low, 0)
        if op in ('lt', 'le'):
            high = min(high, value - 1 if op == 'lt' else value)
        elif op in ('gt', 'ge'):
            low = max(low, value + 1 if op == 'gt' else value)
        else:
            low, high = max(low, value), min(high, value)
        if low > high:
            return None
        region[stat] = (low, high)
    return region


def _subtract(region, other):
    """The parts of region outside other, as a list of disjoint regions."""
    if any(region[s][1] < other[s][0] or other[s][1] < region[s][0] for s in region):
        return [region]
    pieces, rest = [], dict(region)
    for stat in region:
        low, high = rest[stat]
        if low < other[stat][0]:
            pieces.append(dict(rest, **{stat: (low, other[stat][0] - 1)}))
            low = other[stat][0]
        if high > other[stat][1]:
            pieces.append(dict(rest, **{stat: (other[stat][1] + 1, high)}))
            high = other[stat][1]
        rest[stat] = (low, high)
    return pieces


def _remove(regions, other):
    result = [piece for region in regions for piece in _subtract(region, other)]
    if len(result) > _MAX_REGIONS:
        raise _TooComplex
    return result


def _merge(regions):
    """Join regions that differ in one stat and touch, so a range is reported once."""
    regions = list(regions)
    merged = True
    while merged and len(regions) <= 200:
        merged = False
        for i, first in enumerate(regions):
            for second in regions[i + 1:]:
                different = [s for s in first if first[s] != second[s]]
                if len(different) == 1:
                    stat = different[0]
                    (a, b), (c, d) = sorted((first[stat], second[stat]))
                    if c <= b + 1:
                        regions.remove(first)
                        regions.remove(second)
                        regions.append(dict(first, **{stat: (a, max(b, d))}))
                        merged = True
                        break
            if merged:
                break
    return regions


def _phrase(stat, low, high, literals):
    bottom, top = 0, _DOMAIN[stat][1]
    if low == high:
        return f'at {low}'
    if low <= bottom:
        return (f'below {high + 1}' if high + 1 in literals and high not in literals
                else f'at or below {high}')
    if high >= top:
        return (f'above {low - 1}' if low - 1 in literals and low not in literals
                else f'at or above {low}')
    return f'from {low} to {high}'


def _describe(region, literals):
    """'Health above 50 with ammo at or below 50', leaving out stats no box limits."""
    parts = []
    for stat in ('hp', 'heat', 'ammo'):
        low, high = region[stat]
        if (max(low, 0), high) != (0, _DOMAIN[stat][1]):
            parts.append(f'{_LABEL[stat]} {_phrase(stat, low, high, literals[stat])}')
    if not parts:
        return None
    text = ' with '.join(parts)
    return text[0].upper() + text[1:]


def _condition_text(condition):
    words = {o['value']: o['label'] for o in OPTIONS['ops']}
    return f'{_LABEL[condition["stat"]]} {words[condition["op"]]} {condition["value"]}'


def analyze(rules):
    """(warnings, notes). Warnings are boxes that can never fire; notes are the ranges no
    box covers. Boxes with errors are left out, so one bad box hides no other warning."""
    warnings, notes, earlier = [], [], []
    literals = {stat: set() for stat in _DOMAIN}
    try:
        for index, box in enumerate(rules['boxes']):
            if not box['conditions'] or any(condition_error(c) for c in box['conditions']):
                continue
            for condition in box['conditions']:
                literals[condition['stat']].add(int(condition['value']))
            region = _region(box)
            if region is None:
                listed = ', '.join(_condition_text(c) for c in box['conditions'])
                warnings.append({'kind': 'contradiction', 'box': index,
                                 'message': f'{box["name"]}: these conditions can never all hold ({listed}).'})
                continue
            catcher = next((name for name, other in earlier
                            if all(other[s][0] <= region[s][0] and region[s][1] <= other[s][1] for s in region)),
                           None)
            remaining = [region]
            for _, other in earlier:
                remaining = _remove(remaining, other)
            if not remaining:
                reason = f'"{catcher}" always catches it first' if catcher else 'the boxes above always catch it first'
                warnings.append({'kind': 'shadowed', 'box': index,
                                 'message': f'{box["name"]} can never fire: {reason}.'})
            earlier.append((box['name'], region))
        uncovered = [dict(_DOMAIN, ammo=(0, _DOMAIN['ammo'][1]))]
        for _, other in earlier:
            uncovered = _remove(uncovered, other)
    except _TooComplex:
        return warnings, [{'kind': 'too_complex', 'message': 'Too many combinations to work out what falls through.'}]
    if uncovered:
        described = sorted(filter(None, (_describe(r, literals) for r in _merge(uncovered))))
        if not described:
            notes.append({'kind': 'fallthrough', 'message': 'Every value falls through to Otherwise.'})
        for text in described[:3]:
            notes.append({'kind': 'fallthrough', 'message': f'{text} falls through to Otherwise.'})
        if len(described) > 3:
            notes.append({'kind': 'fallthrough', 'message': f'{len(described) - 3} more ranges fall through to Otherwise.'})
    return warnings, notes


def check(rules):
    """Everything the dashboard shows for one draft. xml is None while there are errors."""
    errors = loader_errors(rules) + editor_errors(rules)
    warnings, notes = analyze(rules)
    xml = None
    if not errors:
        xml = to_xml(rules)
        # Measured as the bridge will receive it: the whole document in a JSON body.
        if len(json.dumps({'xml': xml, 'base_revision': 2 ** 31}).encode()) > MAX_XML_BYTES:
            errors.append({'box': None, 'condition': None,
                           'message': f'the rules are larger than {MAX_XML_BYTES // 1024} KB'})
            xml = None
    return {'ok': not errors, 'errors': errors, 'warnings': warnings, 'notes': notes, 'xml': xml}
