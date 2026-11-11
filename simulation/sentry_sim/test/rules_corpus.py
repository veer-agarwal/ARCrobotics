"""Rules documents with the verdict the loader must give, (name, text, valid).

One list, two readers, so the dashboard's validator cannot drift from the robot's:
tests/unit/test_behavior_rules.py checks arc_sim.behavior_rules, and
test_strategy_ros.py sends each document to a real sentry_tree. No imports, so
both can load it.
"""
DEFAULT = '<Decide name="Default" action="patrol"/>'


def compare(stat='hp', op='lt', value='63', subject='self'):
    return f'<CompareStat subject="{subject}" stat="{stat}" op="{op}" value="{value}"/>'


def box(name, condition, action, rest=DEFAULT):
    return (f'<WhileDoElse name="{name}">{condition}<Decide name="{name}" action="{action}"/>'
            f'{rest}</WhileDoElse>')


def doc(tree):
    return f'<root main_tree_to_execute="Rules"><BehaviorTree ID="Rules">{tree}</BehaviorTree></root>'


def boxes(count):
    chain = DEFAULT
    for number in range(count, 0, -1):
        chain = box(f'B{number}', compare(value=str(number % 100)), 'patrol', chain)
    return doc(chain)


def one(condition):
    return doc(box('B', condition, 'retreat_home'))


CASES = [
    # Accepted.
    ('default only', doc(DEFAULT), True),
    ('one box', one(compare()), True),
    ('hold position', doc('<Decide name="D" action="hold_position"/>'), True),
    ('retreat default', doc('<Decide name="D" action="retreat_home"/>'), True),
    ('all conditions ANDed', one('<Sequence>' + compare('hp', 'lt', '50') + compare('heat', 'gt', '10')
                                 + compare('ammo', 'ge', '5') + '</Sequence>'), True),
    ('sequence of one', one('<Sequence>' + compare() + '</Sequence>'), True),
    ('sequence with a name', one('<Sequence name="All">' + compare() + '</Sequence>'), True),
    ('every op', doc(box('A', compare(op='lt'), 'patrol', box('B', compare(op='le'), 'patrol',
                     box('C', compare(op='eq'), 'patrol', box('D', compare(op='ge'), 'patrol',
                     box('E', compare(op='gt'), 'patrol'))))), ), True),
    ('hp at its limit', one(compare('hp', 'le', '400')), True),
    ('hp at the default threshold', one(compare('hp', 'lt', '252')), True),
    ('hp zero', one(compare('hp', 'ge', '0')), True),
    ('heat at its limit', one(compare('heat', 'le', '65535')), True),
    ('ammo at its limit', one(compare('ammo', 'le', '65535')), True),
    ('leading zeros', one(compare('hp', 'lt', '00050')), True),
    ('subject left out', one('<CompareStat stat="hp" op="lt" value="5"/>'), True),
    ('box names left out', doc('<WhileDoElse>' + compare() + '<Decide action="patrol"/><Decide action="patrol"/>'
                               '</WhileDoElse>'), True),
    ('same names twice', doc(box('B', compare(), 'patrol', box('B', compare(value='9'), 'patrol'))), True),
    ('explicit Action form', doc('<Action ID="Decide" name="D" action="patrol"/>'), True),
    ('explicit Condition form', one('<Condition ID="CompareStat" stat="hp" op="lt" value="5"/>'), True),
    ('explicit Control form', doc('<Control ID="WhileDoElse" name="B">' + compare()
                                  + '<Decide name="B" action="patrol"/>' + DEFAULT + '</Control>'), True),
    ('comments and space', '<?xml version="1.0"?>\n<!-- note -->\n<root main_tree_to_execute="Rules">\n'
                           '  <BehaviorTree ID="Rules">\n    <!-- inner -->\n    ' + DEFAULT
                           + '\n  </BehaviorTree>\n</root>\n', True),
    ('main tree left out', f'<root><BehaviorTree ID="Rules">{DEFAULT}</BehaviorTree></root>', True),
    ('63 boxes', boxes(63), True),

    # Refused: what test_strategy.cpp's rule_rejections covers.
    ('non-self subject', one(compare(subject='ally')), False),
    ('points', one(compare('points', 'lt', '5')), False),
    ('being hit', one(compare('attacked', 'eq', '1')), False),
    ('time left', one(compare('time_left', 'lt', '60')), False),
    ('unknown stat', one(compare('speed', 'lt', '5')), False),
    ('unknown op', one(compare('hp', 'lte', '5')), False),
    ('fraction', one(compare('hp', 'lt', '62.5')), False),
    ('negative', one(compare('hp', 'lt', '-1')), False),
    ('hp above its limit', one(compare('hp', 'lt', '401')), False),
    ('heat range', one(compare('heat', 'lt', '65536')), False),
    ('ammo range', one(compare('ammo', 'lt', '65536')), False),
    ('blackboard value', one(compare('hp', 'lt', '{x}')), False),
    ('missing value', one('<CompareStat stat="hp" op="lt"/>'), False),
    ('missing stat', one('<CompareStat op="lt" value="5"/>'), False),
    ('missing op', one('<CompareStat stat="hp" value="5"/>'), False),
    ('empty value', one(compare('hp', 'lt', '')), False),
    ('unknown action', doc(box('B', compare(), 'attack')), False),
    ('missing action', doc('<Decide name="D"/>'), False),
    ('blackboard action', doc('<Decide name="D" action="{x}"/>'), False),
    ('self recursion', doc(box('B', compare(), 'patrol', '<SubTree ID="Rules"/>')), False),
    ('motion in rules', doc('<Navigate goal="x"/>'), False),
    ('stop in rules', doc('<Stop mission="STANDBY"/>'), False),
    ('other control', doc('<Fallback>' + DEFAULT + '</Fallback>'), False),
    ('no Decide in box', doc('<WhileDoElse name="B">' + compare() + compare(value='6') + DEFAULT
                             + '</WhileDoElse>'), False),
    ('no default', doc(box('B', compare(), 'patrol', compare(value='6'))), False),
    ('Decide in condition', one('<Sequence>' + compare() + DEFAULT + '</Sequence>'), False),
    ('two trees', '<root main_tree_to_execute="Rules"><BehaviorTree ID="Rules">' + DEFAULT
                  + '</BehaviorTree><BehaviorTree ID="Extra">' + DEFAULT + '</BehaviorTree></root>', False),
    ('wrong ID', f'<root><BehaviorTree ID="Policy">{DEFAULT}</BehaviorTree></root>', False),
    ('include', f'<root><include path="other.xml"/><BehaviorTree ID="Rules">{DEFAULT}</BehaviorTree></root>', False),

    # Refused: more shapes.
    ('64 boxes', boxes(64), False),
    ('six digits', one(compare('heat', 'lt', '000005')), False),
    ('plus sign', one(compare('hp', 'lt', '+5')), False),
    ('spaced number', one(compare('hp', 'lt', ' 5')), False),
    ('arabic digits', one(compare('hp', 'lt', '٣')), False),
    ('empty sequence', one('<Sequence/>'), False),
    ('nested sequence', one('<Sequence><Sequence>' + compare() + '</Sequence></Sequence>'), False),
    ('box with two children', doc('<WhileDoElse name="B">' + compare() + DEFAULT + '</WhileDoElse>'), False),
    ('box with four children', doc('<WhileDoElse name="B">' + compare() + DEFAULT + DEFAULT + DEFAULT
                                   + '</WhileDoElse>'), False),
    ('malformed', '<root><BehaviorTree ID="Rules">', False),
    ('not root', f'<rules><BehaviorTree ID="Rules">{DEFAULT}</BehaviorTree></rules>', False),
    ('no tree id', f'<root><BehaviorTree>{DEFAULT}</BehaviorTree></root>', False),
    ('empty tree', '<root><BehaviorTree ID="Rules"></BehaviorTree></root>', False),
    ('tree with two children', doc(DEFAULT + DEFAULT), False),
    ('unknown attribute on a stat', one('<CompareStat subject="self" stat="hp" op="lt" value="5" extra="1"/>'), False),
    ('unknown attribute on Decide', doc('<Decide name="D" action="patrol" speed="1"/>'), False),
    ('explicit unknown node', doc('<Action ID="Nope" name="D"/>'), False),
    ('explicit Decide with a child', doc('<Action ID="Decide" name="D" action="patrol">' + compare() + '</Action>'), False),
    ('Action tag on a box', doc('<Action ID="WhileDoElse" name="B">' + compare() + DEFAULT + DEFAULT + '</Action>'), False),
    ('Control tag on Decide', doc('<Control ID="Decide" name="D" action="patrol"/>'), False),
    ('Decorator tag on Decide', doc('<Decorator ID="Decide" name="D" action="patrol"/>'), False),
    ('Condition tag on Decide', doc('<Condition ID="Decide" name="D" action="patrol"/>'), True),
    ('Action tag on a stat', one('<Action ID="CompareStat" stat="hp" op="lt" value="5"/>'), True),
    ('Action without ID', doc('<Action name="D" action="patrol"/>'), False),
    ('ID on a plain tag', doc('<Decide ID="Other" name="D" action="patrol"/>'), True),
    ('unknown attribute on a box', doc('<WhileDoElse name="B" extra="1">' + compare() + DEFAULT + DEFAULT + '</WhileDoElse>'), False),
    ('unknown attribute on a sequence', one('<Sequence extra="1">' + compare() + '</Sequence>'), False),
    ('other element under root', f'<root main_tree_to_execute="Rules"><Foo/><BehaviorTree ID="Rules">{DEFAULT}</BehaviorTree></root>', True),
    ('node model under root', f'<root main_tree_to_execute="Rules"><BehaviorTree ID="Rules">{DEFAULT}</BehaviorTree><TreeNodesModel><Action ID="Foo"/></TreeNodesModel></root>', True),
    ('main tree names another', f'<root main_tree_to_execute="Other"><BehaviorTree ID="Rules">{DEFAULT}</BehaviorTree></root>', True),
    ('extra attribute on the tree', f'<root><BehaviorTree ID="Rules" extra="1">{DEFAULT}</BehaviorTree></root>', True),
    ('text inside a node', doc('<Decide name="D" action="patrol">hello</Decide>'), True),
    ('character reference', one(compare('hp', 'lt', '&#49;')), True),
    ('SubTree in a comment', doc(DEFAULT).replace('<root ', '<!-- <SubTree --><root ', 1), False),
    ('include in a comment', doc(DEFAULT).replace('<root ', '<!-- <include --><root ', 1), False),
    ('blackboard subject', one(compare(subject='{x}')), False),
    ('empty subject', one(compare(subject='')), False),
    ('empty braces value', one(compare('hp', 'lt', '{}')), False),
    ('dollar value', one(compare('hp', 'lt', '${x}')), False),
    ('capital op', one(compare('hp', 'LT', '5')), False),
    ('duplicate attribute', doc('<Decide name="D" name="E" action="patrol"/>'), False),
    ('Decorator tag on a sequence', one('<Decorator ID="Sequence">' + compare() + '</Decorator>'), True),
    ('explicit stat in a sequence', one('<Sequence><Condition ID="CompareStat" stat="hp" op="lt" value="5"/></Sequence>'), True),
]

# The loader takes these and the dashboard does not, on purpose. A box cannot show a child
# the loader ignores, and writing the file back would silently drop it. The rest are XML
# the loader's parser is lenient about.
EDITOR_STRICTER = [
    ('Decide with a child', doc('<Decide name="D" action="patrol">' + compare() + '</Decide>')),
    ('stat with a child', one('<CompareStat stat="hp" op="lt" value="5">' + DEFAULT + '</CompareStat>')),
    ('document type', '<!DOCTYPE root>' + doc(DEFAULT)),
    ('bare ampersand', doc('<Decide name="A&B" action="patrol"/>')),
    ('second document element', doc(DEFAULT) + '<root/>'),
]
