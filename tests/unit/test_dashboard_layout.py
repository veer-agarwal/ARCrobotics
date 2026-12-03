"""The dashboard page's layout (arc_sim/launcher.html), without a browser.

- The panel table (#panel-table): for every scenario, control mode, runtime profile
  and Operator/Developer view, the panels the page shows are the expected ones, and a
  panel that is hidden is named with a reason. "Show all panels" shows them all.
- Reachability: every control of the page before the redesign is still in the page,
  has a place in the new layout, and is listed in docs/DASHBOARD.md.
- The classic layout (?classic=1) is the old markup, untouched and in its old order,
  and no rule of the new stylesheet can reach it.
- The page makes no request outside this machine, and its colours are readable.
"""
import json
import os
import re
import unittest
from html.parser import HTMLParser

from arc_sim import launcher, paths, scenario
from arc_sim.backends import get as get_backend

PAGE_PATH = os.path.join(paths.REPO_ROOT, 'arc_sim', 'launcher.html')
DOC_PATH = os.path.join(paths.REPO_ROOT, 'docs', 'DASHBOARD.md')

# Every id of the page before the redesign (4050a81), in document order.
OLD_IDS = '''mode-operator mode-developer error fault-banner map-note map pov-note pov pov-msg autonomy-controls
nav-x nav-y nav-goal nav-click nav-feedback nav-status practice-fire use-browser-keyboard use-keyboard use-gamepad
opponent-motion practice-input practice-impact match-source match-state match-timer match-timer-note match-start
match-pause match-end match-reset match-robots set-robot set-field set-value set-apply match-note behavior-state
behavior-tree simulation-title controls-mode controls-local controls-path controls-demo controls-verify
controls-source-note scenario control-mode autonomy-profile desc start stop check rec-state active active-detail
modes-line lights controller-hint reset-target reset-robots reset-scenario reset-match reset-metrics record mark-text
mark practice-note view-gazebo view-rviz views-detail last-run-name last-run last-run-note metrics-age metrics
metrics-note keys rules-card rules-source rules-status rules-boxes rules-add rules-otherwise rules-general
rules-warnings rules-notes rules-apply rules-discard rules-dirty rules-conflict rules-conflict-text rules-reload
rules-notice rules-export rules-import rules-file rules-save-default rules-history-box rules-history runs replay play
open-folder timeline timeline-note run-detail run-log debug log'''.split()

# Ids the classic markup gained so the new layout can take those elements; none replaces an old one.
ADDED_TO_CLASSIC = {'mode-switch', 'to-v2', 'map-key', 'pov-box', 'fire-note',
                    'typec-hud', 'typec-ctrl', 'typec-vision', 'typec-chassis',
                    'typec-shooter', 'typec-fire', 'typec-heat', 'rules-upload', 'rules-upload-status', 'chassis-motion-label', 'chassis-motion',
                    'pov-boxes', 'pov-tools', 'pov-boxes-on', 'pov-truth-on', 'pov-boxes-note',
                    # Start localization / Patrol, inside the Navigate controls (autonomy-controls).
                    'route-controls', 'route-localize', 'route-patrol', 'route-stop', 'route-status'}
# Old elements the new layout does not move, and what stands in for them there.
STAND_INS = {
    'simulation-title': 'v2-title',          # the heading of the classic Scenario card
    'control-mode': 'driver-cards',          # "Who drives" cards set this select
    'autonomy-profile': 'p-diagnostics',     # Advanced: Diagnostics sets this select
    'controls-mode': 'p-controls-code',      # Advanced: Controls code sets this select
}
# Places that are part of every screen they appear on, so need no row in the table.
FIXED_ZONES = {'topbar', 'readiness', 'messages', 'screen-setup', 'stage'}

VOID = {'input', 'meta', 'br', 'img', 'link', 'hr'}


class Node:
    def __init__(self, tag, attrs, parent):
        self.tag, self.attrs, self.parent, self.children = tag, dict(attrs), parent, []
        self.text = ''

    @property
    def id(self):
        return self.attrs.get('id')

    @property
    def classes(self):
        return (self.attrs.get('class') or '').split()

    def walk(self):
        yield self
        for child in self.children:
            yield from child.walk()

    def up(self):
        node = self.parent
        while node is not None:
            yield node
            node = node.parent

    def closest(self, selector):
        for node in [self, *self.up()]:
            if (node.tag == selector) or (selector.startswith('.') and selector[1:] in node.classes):
                return node
        return None


def parse(page):
    root = Node('#root', {}, None)

    class Build(HTMLParser):
        def __init__(self):
            super().__init__(convert_charrefs=True)
            self.at = root

        def handle_starttag(self, tag, attrs):
            node = Node(tag, attrs, self.at)
            self.at.children.append(node)
            if tag not in VOID:
                self.at = node

        def handle_endtag(self, tag):
            node = self.at
            while node is not root and node.tag != tag:
                node = node.parent
            if node is not root:
                self.at = node.parent

        def handle_data(self, data):
            self.at.text += data

    Build().feed(page)
    return root


def read(path):
    with open(path, encoding='utf-8') as handle:
        return handle.read()


PAGE = read(PAGE_PATH)
TREE = parse(PAGE)
BY_ID = {node.id: node for node in TREE.walk() if node.id}
TABLE = json.loads(BY_ID['panel-table'].text)
SHELL = BY_ID['v2']
MAIN = next(node for node in TREE.walk() if node.tag == 'main')
SLOTS = [node for node in SHELL.walk() if 'data-take' in node.attrs]


def taken(slot):
    """The classic element a slot of the shell takes: the element with that id, or its closest ancestor."""
    node = BY_ID[slot.attrs['data-take']]
    return node.closest(slot.attrs['data-closest']) if 'data-closest' in slot.attrs else node


# A panel is an element of the shell, or a classic element a slot takes and names (data-id) or that has an id.
PANEL_HOME = {}
for _slot in SLOTS:
    _node = taken(_slot)
    PANEL_HOME[_slot.attrs.get('data-id') or _node.id] = _slot
PANEL_IDS = {node.id for node in SHELL.walk() if node.id} | {key for key in PANEL_HOME if key}

# ---- the evaluator --------------------------------------------------------------------------
# A line-for-line copy of panelVerdict in the page. test_the_page_runs_this_evaluator fails when
# the page's function changes, so the two cannot drift apart unnoticed.
PANEL_VERDICT_JS = '''function panelVerdict(row, ctx) {
  if (!row.states.includes(ctx.state)) return { show: false, listed: false };
  if (row.view === "developer" && ctx.view !== "developer") return { show: false, listed: true, developer: true };
  if (ctx.pending && (row.modes || row.needs)) return { show: false, listed: false };    // the run is not known yet
  let reason = null;
  if (row.modes && !row.modes.includes(ctx.mode)) reason = row.why.modes;
  for (const need of row.needs || []) {
    if (reason) break;
    const negate = need[0] === "!", key = negate ? need.slice(1) : need;
    if (!!ctx.provides[key] === negate) {
      reason = (key === "camera" && ctx.provides.camera_in_scenario && row.why.camera_profile) || row.why[need];
    }
  }
  if (!reason) return { show: true, listed: false };
  const forced = ctx.showAll || ctx.shown.includes(row.panel);
  return { show: forced, listed: true, reason, forced };
}'''


def panel_verdict(row, ctx):
    if ctx['state'] not in row['states']:
        return {'show': False, 'listed': False}
    if row.get('view') == 'developer' and ctx['view'] != 'developer':
        return {'show': False, 'listed': True, 'developer': True}
    if ctx.get('pending') and (row.get('modes') or row.get('needs')):
        return {'show': False, 'listed': False}
    reason = None
    if row.get('modes') and ctx['mode'] not in row['modes']:
        reason = row['why']['modes']
    for need in row.get('needs', []):
        if reason:
            break
        negate = need[0] == '!'
        key = need[1:] if negate else need
        if bool(ctx['provides'].get(key)) == negate:
            reason = ((key == 'camera' and ctx['provides'].get('camera_in_scenario') and row['why'].get('camera_profile'))
                      or row['why'][need])
    if not reason:
        return {'show': True, 'listed': False}
    forced = bool(ctx.get('showAll')) or row['panel'] in ctx.get('shown', [])
    return {'show': forced, 'listed': True, 'reason': reason, 'forced': forced}


def context(state, view, mode='configured', provides=None, **more):
    return dict({'state': state, 'view': view, 'mode': mode, 'provides': provides or {}, 'shown': []}, **more)


def shown(ctx):
    return {row['panel'] for row in TABLE if panel_verdict(row, ctx)['show']}


# ---- what should show: the design, written down independently of the table ---------------------
EVERY_STATE = {'p-keys', 'p-lastrun'}
DEVELOPER_EVERYWHERE = {'p-runs', 'p-metrics', 'p-logs'}


def expected_live(mode, given, view):
    panels = EVERY_STATE | {'p-record', 'p-resets', 'p-views'}
    if given['referee']:
        panels |= {'p-hud', 'p-match'}
    if given['camera']:
        panels.add('p-pov')
    if mode in ('manual', 'aim', 'configured') and not given['nav']:
        panels.add('p-drive')
    if given['shooter']:
        panels.add('p-fire')
    if given['nav'] and mode != 'full':
        panels.add('p-goto')
    if mode == 'full':
        panels.add('rules-card')
    if given['opponent']:
        panels.add('p-opponent')
    if view == 'developer':
        panels |= DEVELOPER_EVERYWHERE | {'p-checks'}
    return panels


def expected_setup(mode, view):
    panels = set(EVERY_STATE)
    if mode in ('nav', 'full'):
        panels.add('p-diagnostics')
    if view == 'developer':
        panels |= DEVELOPER_EVERYWHERE | {'p-allscenarios', 'p-controls-code', 'p-windows'}
    return panels


def runs():
    """(scenario file, category, control mode, profile, what it provides) for every run the page can start."""
    for item in launcher.list_scenarios():
        if not item['runnable']:
            continue
        loaded_backend = None
        for mode in item['control_modes']:
            if not mode['supported']:
                continue
            for profile in ('practice', 'validation'):
                loaded = scenario.load(os.path.join(paths.SCENARIOS_DIR, item['file']), mode['id'])
                loaded_backend = loaded_backend or get_backend(loaded['backend'])
                yield (item['file'], item['category'], mode['id'], profile,
                       launcher.provides(loaded, loaded_backend, {'autonomy_profile': profile}))


class PanelTable(unittest.TestCase):
    def test_every_row_is_a_real_panel_with_its_reasons(self):
        self.assertEqual(len({row['panel'] for row in TABLE}), len(TABLE))
        for row in TABLE:
            self.assertIn(row['panel'], PANEL_IDS, row['panel'])
            self.assertTrue(row['name'])
            self.assertLessEqual(set(row['states']), {'setup', 'live', 'review'})
            self.assertLessEqual(set(row.get('pin', [])), set(row['states']))
            self.assertIn(row.get('view'), (None, 'developer'))
            if row.get('modes'):
                self.assertTrue(row['why']['modes'], row['panel'])
                self.assertLessEqual(set(row['modes']), {'manual', 'aim', 'nav', 'full', 'configured'})
            for need in row.get('needs', []):
                self.assertTrue(row['why'][need], (row['panel'], need))
                self.assertIn(need.lstrip('!'), ('camera', 'referee', 'opponent', 'nav', 'shooter', 'autoaim'))

    def test_the_page_runs_this_evaluator(self):
        self.assertIn(PANEL_VERDICT_JS, PAGE, 'panelVerdict changed in the page: change panel_verdict here to match')
        self.assertEqual(PAGE.count('panelVerdict('), 2)             # defined once, called once (applyLayout)

    def test_every_run_shows_its_panels_in_both_views(self):
        seen = set()
        for file, category, mode, profile, given in runs():
            seen.add((category, mode, profile))
            for view in ('operator', 'developer'):
                ctx = context('live', view, mode, given)
                self.assertEqual(shown(ctx), expected_live(mode, given, view), (file, mode, profile, view))
        # Each scenario category with each control mode and both profiles was covered.
        for mode in ('manual', 'aim', 'nav', 'full'):
            for profile in ('practice', 'validation'):
                self.assertIn(('practice', mode, profile), seen)
        self.assertIn(('test', 'configured', 'practice'), seen)
        self.assertIn(('test', 'configured', 'validation'), seen)

    def test_the_headline_runs(self):
        cases = {}
        for file, _category, mode, profile, given in runs():
            cases[(file, mode, profile)] = given
        battle = 'sentry_vs_opponent.yaml'
        # Match Autonomy for a behavior-tree developer: rules and match controls side by side.
        self.assertEqual(shown(context('live', 'developer', 'full', cases[(battle, 'full', 'practice')])), {
            'p-hud', 'rules-card', 'p-match', 'p-fire', 'p-opponent', 'p-record', 'p-resets', 'p-views', 'p-checks',
            'p-keys', 'p-lastrun', 'p-runs', 'p-metrics', 'p-logs'})
        # An operator driving Battle Practice.
        self.assertEqual(shown(context('live', 'operator', 'aim', cases[(battle, 'aim', 'practice')])), {
            'p-hud', 'p-pov', 'p-drive', 'p-fire', 'p-match', 'p-opponent', 'p-record', 'p-resets', 'p-views',
            'p-keys', 'p-lastrun'})
        # Click to go in the obstacle arena, light diagnostics: no camera, no referee.
        self.assertEqual(shown(context('live', 'operator', 'nav', cases[('jetson_autonomy.yaml', 'nav', 'practice')])), {
            'p-goto', 'p-record', 'p-resets', 'p-views', 'p-keys', 'p-lastrun'})
        # The same run with full diagnostics has the camera.
        self.assertIn('p-pov', shown(context('live', 'operator', 'nav', cases[('jetson_autonomy.yaml', 'nav', 'validation')])))
        # The Sentry Tournament duel under the robot's strategy.
        duel = shown(context('live', 'developer', 'full', cases[('sentry_tournament_duel.yaml', 'full', 'validation')]))
        self.assertLessEqual({'p-hud', 'p-pov', 'rules-card', 'p-match'}, duel)
        self.assertFalse({'p-drive', 'p-goto'} & duel)

    def test_setup_and_review(self):
        for view in ('operator', 'developer'):
            for mode in ('manual', 'aim', 'nav', 'full', 'configured'):
                self.assertEqual(shown(context('setup', view, mode)), expected_setup(mode, view), (view, mode))
            review = EVERY_STATE | (DEVELOPER_EVERYWHERE if view == 'developer' else set())
            self.assertEqual(shown(context('review', view)), review)
        pinned = lambda state: {row['panel'] for row in TABLE if state in row.get('pin', [])}     # noqa: E731
        self.assertEqual(pinned('setup'), {'p-lastrun'})
        self.assertEqual(pinned('review'), {'p-lastrun', 'p-runs', 'p-metrics', 'p-logs'})
        self.assertEqual(pinned('live'), set())                       # Live shows a sheet only on request

    def test_a_hidden_panel_is_always_named_with_its_reason(self):
        for file, _category, mode, profile, given in runs():
            for view in ('operator', 'developer'):
                ctx = context('live', view, mode, given)
                for row in TABLE:
                    verdict = panel_verdict(row, ctx)
                    if 'live' in row['states'] and not verdict['show']:
                        self.assertTrue(verdict['listed'], (file, mode, row['panel']))
                        self.assertTrue(verdict.get('developer') or verdict['reason'], (file, mode, row['panel']))
        # The two camera reasons are told apart.
        row = next(r for r in TABLE if r['panel'] == 'p-pov')
        off = panel_verdict(row, context('live', 'operator', 'full', {'camera': False, 'camera_in_scenario': True}))
        none = panel_verdict(row, context('live', 'operator', 'manual', {'camera': False, 'camera_in_scenario': False}))
        self.assertIn('Light diagnostics', off['reason'])
        self.assertIn('no robot camera', none['reason'])

    def test_show_all_panels_shows_everything(self):
        for state in ('setup', 'live', 'review'):
            in_state = {row['panel'] for row in TABLE if state in row['states']}
            self.assertEqual(shown(context(state, 'developer', 'manual', {}, showAll=True)), in_state, state)
            # Operator view keeps Developer panels behind the Developer switch, and says so.
            operator = context(state, 'operator', 'manual', {}, showAll=True)
            developer_only = {row['panel'] for row in TABLE if state in row['states'] and row.get('view') == 'developer'}
            self.assertEqual(shown(operator), in_state - developer_only, state)
            for row in TABLE:
                if row['panel'] in developer_only:
                    self.assertTrue(panel_verdict(row, operator)['developer'])

    def test_one_panel_can_be_shown_on_its_own(self):
        given = {'camera': False, 'referee': False, 'nav': True}
        ctx = context('live', 'operator', 'nav', given, shown=['p-match'])
        self.assertIn('p-match', shown(ctx))
        self.assertNotIn('p-hud', shown(ctx))

    def test_nothing_is_laid_out_until_the_run_is_known(self):
        ctx = context('live', 'developer', 'full', {}, pending=True)
        self.assertEqual(shown(ctx), EVERY_STATE | DEVELOPER_EVERYWHERE | {'p-record', 'p-resets', 'p-views', 'p-checks'})

    def test_the_layout_is_not_decided_on_a_poll(self):
        # applyLayout returns early unless the run, the control mode, the view or a Show choice changed.
        body = PAGE[PAGE.index('function applyLayout()'):PAGE.index('function renderUnused(')]
        self.assertIn('if (key === layoutKey) return;', body)
        keyed = PAGE[PAGE.index('function layoutContext()'):PAGE.index('function applyLayout()')]
        for part in ('state:', 'view:', 'mode:', 'provides:', 'run:', 'profile:', 'showAll', 'shown:'):
            self.assertIn(part, keyed)
        for volatile in ('live.', 'matchData', 'metrics'):
            self.assertNotIn(volatile, keyed)

    def test_start_screen_exposes_both_arena_layouts(self):
        items = {item['file']: item for item in launcher.list_scenarios()}
        allowed = set(re.search(r'const OPERATOR_SCENARIOS = new Set\(\[(.*?)\]\)', PAGE)
                      .group(1).replace('"', '').replace(' ', '').split(','))
        # Both arenas are in the Map list; the 1v1 duel is a Developer scenario, so Operator
        # view offers neither its card nor its map.
        self.assertEqual(allowed, {'sentry_vs_opponent.yaml', 'jetson_autonomy.yaml'})
        self.assertIn('if (!developer && !OPERATOR_SCENARIOS.has(item.file)) continue;', PAGE)
        for filename, world in [('sentry_tournament_duel.yaml', 'arc_2027_sentry_tournament'),
                                ('sentry_vs_opponent.yaml', 'arc_2026_3v3')]:
            self.assertTrue(items[filename]['runnable'])
            self.assertEqual(items[filename]['world'], world)
            self.assertTrue(any(mode['id'] == 'full' and mode['supported']
                                for mode in items[filename]['control_modes']))
        self.assertIn('arc_2027_sentry_tournament: "1v1"', PAGE)
        self.assertIn('arc_2026_3v3: "3v3"', PAGE)

    def test_the_operator_scenarios_and_the_cards_hold_no_other_scenario_names(self):
        script = PAGE[PAGE.index('<script>'):]
        names = {item['file'] for item in launcher.list_scenarios()} | {item['name'] for item in launcher.list_scenarios()}
        allowed = set(re.search(r'const OPERATOR_SCENARIOS = new Set\(\[(.*?)\]\)', PAGE).group(1).replace('"', '').replace(' ', '').split(','))
        for name in names - allowed:
            self.assertNotIn(f'"{name}"', script, name)


class Reachability(unittest.TestCase):
    def test_every_old_control_is_still_in_the_page_once(self):
        for old in OLD_IDS:
            self.assertEqual(PAGE.count(f'id="{old}"'), 1, old)

    def test_the_classic_markup_is_in_its_old_order(self):
        in_main = [node.id for node in MAIN.walk() if node.id]
        # XML import moved from More to the top of Behavior rules.
        expected = [i for i in OLD_IDS if i not in ('rules-import', 'rules-file')]
        offset = expected.index('rules-status')
        expected[offset:offset] = ['rules-import', 'rules-file']
        self.assertEqual([i for i in in_main if i not in ADDED_TO_CLASSIC], expected)
        self.assertLessEqual(ADDED_TO_CLASSIC, set(in_main))
        # The shell and its table come after the classic markup, outside it.
        self.assertFalse(any(node is MAIN for node in SHELL.up()))

    def place(self, old):
        """The panel or fixed zone an old control lives in after arrange()."""
        node = BY_ID[old]
        for slot in SLOTS:
            block = taken(slot)
            if block is node or any(parent is block for parent in node.up()):
                named = slot.attrs.get('data-id') or block.id
                if named in {row['panel'] for row in TABLE}:
                    return named
                for parent in slot.up():
                    if parent.id in {row['panel'] for row in TABLE} or parent.id in FIXED_ZONES:
                        return parent.id
        return None

    def test_every_old_control_has_a_place_in_the_new_layout(self):
        for old in OLD_IDS:
            if old in STAND_INS:
                self.assertIn(STAND_INS[old], BY_ID, old)
                continue
            self.assertIsNotNone(self.place(old), f'{old} is not taken into the new layout')
        # The selects that cards stand in for are still set by those cards.
        self.assertEqual(BY_ID['driver-cards'].attrs.get('data-drives'), 'control-mode')
        for select in ('autonomy-profile', 'controls-mode'):
            self.assertTrue([n for n in BY_ID[STAND_INS[select]].walk() if n.attrs.get('data-set') == select], select)
        self.assertTrue([n for n in BY_ID['p-windows'].walk() if n.attrs.get('data-radio') == 'view'])

    def test_every_slot_takes_something_that_exists(self):
        for slot in SLOTS:
            self.assertIn(slot.attrs['data-take'], BY_ID)
            self.assertIsNotNone(taken(slot), slot.attrs['data-take'])
            self.assertIn(slot.attrs.get('data-closest', 'section'), ('section', 'label', 'details', '.row'))
        blocks = [taken(slot) for slot in SLOTS]
        self.assertEqual(len(blocks), len({id(block) for block in blocks}))     # nothing is taken twice

    def test_a_new_id_in_the_classic_markup_needs_a_place(self):
        # A control a teammate adds inside a moved block comes along. One added elsewhere would be
        # hidden in the new layout: this fails until it is taken by a slot or listed here.
        for node in MAIN.walk():
            if node.id and node.id not in STAND_INS and node.id != 'to-v2':
                self.assertIsNotNone(self.place(node.id), f'{node.id}: add a data-take slot for it in #v2')

    def test_the_reachability_table_in_the_docs_lists_every_old_control(self):
        doc = read(DOC_PATH)
        self.assertTrue('## Where everything went' in doc, 'docs/DASHBOARD.md has no "Where everything went" table')
        table = doc[doc.index('## Where everything went'):]
        for old in OLD_IDS:
            self.assertIn(f'`{old}`', table, old)

    def test_developer_only_controls_stay_developer_only(self):
        # The .dev class is still what marks a control Developer-only inside a panel; a moved block that
        # was Developer-only as a whole lands in a panel the table marks "developer".
        developer_panels = {row['panel'] for row in TABLE if row.get('view') == 'developer'}
        for node in MAIN.walk():
            if 'dev' in node.classes and not any('dev' in parent.classes for parent in node.up()):
                ids = [inner.id for inner in node.walk() if inner.id and inner.id in OLD_IDS and inner.id not in STAND_INS]
                for old in ids:
                    home = BY_ID[old]
                    still_marked = any('dev' in n.classes for n in [home, *home.up()]
                                       if any(taken(slot) is n or any(p is taken(slot) for p in n.up()) for slot in SLOTS))
                    self.assertTrue(still_marked or self.place(old) in developer_panels, old)


class ClassicLayout(unittest.TestCase):
    def setUp(self):
        self.styles = re.findall(r'<style[^>]*>(.*?)</style>', PAGE, re.S)

    def test_the_new_stylesheet_cannot_reach_the_classic_layout(self):
        self.assertEqual(len(self.styles), 2)
        classic, new = self.styles
        self.assertNotIn('layout-v2', classic)
        shell_ids = {node.id for node in SHELL.walk() if node.id} | {
            'rules-scroll', 'rules-actions', 'rules-menu', 'match-details', 'p-match', 'p-metrics', 'p-views',
            'p-lastrun', 'p-runs'}
        classic_classes = {c for node in MAIN.walk() for c in node.classes} | set(re.findall(r'\.([a-z][\w-]*)', classic))
        shell_classes = {c for node in SHELL.walk() for c in node.classes} | {'sheet-close', 'unused-row'}
        scoped = ('body.layout-v2', 'body.state-', 'body.swapped', 'body.stale', 'body[data-drive')
        rules = re.sub(r'/\*.*?\*/', '', new, flags=re.S)
        rules = re.sub(r'@media[^{]*\{', '', rules)
        for selectors in re.findall(r'([^{}]+)\{[^{}]*\}', rules):
            for selector in selectors.split(','):
                selector = selector.strip()
                if not selector or selector.startswith(scoped):
                    continue
                first = re.match(r'[#.]([\w-]+)', selector)
                self.assertIsNotNone(first, f'unscoped selector: {selector}')
                name = first.group(1)
                if selector[0] == '#':
                    self.assertIn(name, shell_ids, f'unscoped selector reaches a classic element: {selector}')
                else:
                    self.assertIn(name, shell_classes - classic_classes, f'unscoped selector reaches a classic class: {selector}')

    def test_classic_is_chosen_by_the_address_and_remembered(self):
        self.assertIn('new URLSearchParams(location.search).get("classic")', PAGE)
        self.assertIn('localStorage.setItem("arcLayout", classic ? "classic" : "v2")', PAGE)
        self.assertIn('if (V2) arrange();', PAGE)
        self.assertIn('<a id="to-v2" href="?classic=0">New layout</a>', PAGE)
        # The token leaves the address bar, the layout choice stays.
        self.assertIn('history.replaceState(null, "", location.pathname + location.search);', PAGE)
        self.assertTrue(BY_ID['v2'].attrs.get('hidden') is not None or 'hidden' in BY_ID['v2'].attrs)


class Offline(unittest.TestCase):
    def test_the_page_names_no_outside_host(self):
        for needle in ('http://', 'https://', '@import', '<link', '<iframe', '<object', '<embed', 'WebSocket(',
                       'EventSource(', 'XMLHttpRequest', 'sendBeacon', 'import(', 'importScripts', 'font-face'):
            self.assertNotIn(needle, PAGE, needle)
        self.assertIsNone(re.search(r'''(?:src|href|action)\s*=\s*["']//''', PAGE))
        self.assertIsNone(re.search(r'url\(', PAGE))
        for script in re.findall(r'<script([^>]*)>', PAGE):
            self.assertNotIn('src', script)

    def test_every_address_the_page_asks_for_is_its_own(self):
        script = ''.join(re.findall(r'<script>(.*?)</script>', PAGE, re.S))
        paths_asked = set(re.findall(r'''["'`](/[A-Za-z][^"'`\s?$]*)''', script))
        self.assertTrue(paths_asked)
        for path in paths_asked:
            self.assertTrue(path.startswith('/api/') or path in launcher.ASSETS, path)
        for attribute, value in re.findall(r'''\b(src|href)\s*=\s*"([^"]*)"''', PAGE):
            self.assertTrue(value.startswith('?classic=') or value in launcher.WEB_ASSETS, (attribute, value))
        # Every request goes through fetch() to a path, never to a built address.
        self.assertEqual(sorted(re.findall(r'fetch\(([^,)]*)', script)), ['"/api/live/camera.jpg"', 'path'])

    def test_no_endpoint_the_old_page_called_was_dropped(self):
        old = '''/api/behavior/apply /api/behavior/check /api/behavior/export /api/behavior/history /api/behavior/import
        /api/behavior/revert /api/behavior/rules /api/behavior/save-default /api/bookmark /api/check /api/control /api/keys
        /api/live/camera.jpg /api/live/state /api/log /api/match /api/metrics /api/open-folder /api/record /api/reset
        /api/run /api/runs /api/scenarios /api/scene /api/start /api/status /api/stop /api/view'''.split()
        for endpoint in old:
            self.assertIn(endpoint, PAGE, endpoint)


def luminance(colour):
    channels = [int(colour[i:i + 2], 16) / 255 for i in (1, 3, 5)]
    linear = [c / 12.92 if c <= 0.03928 else ((c + 0.055) / 1.055) ** 2.4 for c in channels]
    return 0.2126 * linear[0] + 0.7152 * linear[1] + 0.0722 * linear[2]


def contrast(a, b):
    high, low = sorted((luminance(a), luminance(b)), reverse=True)
    return (high + 0.05) / (low + 0.05)


class Look(unittest.TestCase):
    def setUp(self):
        self.new = re.findall(r'<style[^>]*>(.*?)</style>', PAGE, re.S)[1]
        block = self.new[self.new.index('body.layout-v2 {'):]
        self.colour = dict(re.findall(r'--([\w-]+):\s*(#[0-9a-f]{6})', block[:block.index('}')]))

    def test_the_approved_palette(self):
        for name, value in (('bg', '#0e1217'), ('card', '#141a21'), ('line', '#27303a'), ('text', '#e6eaef'),
                            ('muted', '#a9b5c1'), ('accent', '#b592f5'), ('stop', '#ff8f6b')):
            self.assertEqual(self.colour[name], value, name)
        self.assertIn('{ red: "#ff8f6b", blue: "#6fb2ff" }', PAGE)       # the teams on the map

    def test_text_and_control_colours_are_readable(self):
        c = self.colour
        surfaces = [c['bg'], c['card'], c['tile'], c['select']]
        for name in ('text', 'muted', 'accent', 'ok', 'pending', 'danger', 'off', 'stop', 'edge', 'rec'):
            for surface in surfaces:
                self.assertGreaterEqual(contrast(c[name], surface), 4.5, (name, surface))
        for team in ('#ff8f6b', '#6fb2ff'):
            self.assertGreaterEqual(contrast(team, c['card']), 4.5)
        for text, fill in (('accent-text', 'accent'), ('stop-text', 'stop'), ('warn-text', 'warn-bg'),
                           ('danger-text', 'danger-bg'), ('stop-text', 'rec')):
            self.assertGreaterEqual(contrast(c[text], c[fill]), 4.5, (text, fill))
        for text, fill in (('#07140c', c['ok']), ('#1a1203', c['pending']), ('#1f0808', c['danger'])):
            self.assertGreaterEqual(contrast(text, fill), 4.5)

    def test_controls_are_at_least_44_px_tall_and_focus_is_visible(self):
        self.assertRegex(self.new, r'body\.layout-v2 button, body\.layout-v2 select, body\.layout-v2 input\[type=text\], '
                                   r'body\.layout-v2 input\[type=number\] \{\s*min-height: 44px;')
        for smaller in re.findall(r'min-height:\s*(\d+)px', self.new):
            self.assertTrue(int(smaller) >= 44 or int(smaller) in (0, 18, 28, 60, 250, 320), smaller)   # text lines and boxes
        self.assertIn('body.layout-v2 :focus-visible { outline: 2px solid var(--accent)', self.new)

    def test_it_is_light_on_the_gpu(self):
        for heavy in ('blur(', 'backdrop-filter', 'box-shadow: 0', 'transition:', '@keyframes', 'will-change'):
            self.assertNotIn(heavy, self.new.replace('transition: none', ''), heavy)
        self.assertIn('body.layout-v2 .dot, body.layout-v2 .recdot { animation: none; }', self.new)
        self.assertIn('@media (prefers-reduced-motion: reduce)', self.new)
        self.assertNotIn('requestAnimationFrame', PAGE)

    def test_status_is_words_as_well_as_colour(self):
        for words in ('"Sim ready"', '"Sim off"', 'Start failed:', 'Data stale', 'Data live', 'OLD DATA', 'Running now',
                      'content: "Selected"', 'Sending…', 'Nav2 driving', 'Arrived', 'Failed', 'Sentry · ', 'Opponent · '):
            self.assertIn(words, PAGE, words)


class SafeMidMatch(unittest.TestCase):
    def test_typing_never_drives_or_fires(self):
        self.assertIn('const typing = (target) => ["INPUT", "TEXTAREA", "SELECT"].includes(target.tagName) || '
                      'target.isContentEditable ||', PAGE)
        self.assertIn('target.closest("#rules-card")', PAGE)
        self.assertIn('if (keyboardActive && !typing(event.target)) {', PAGE)
        self.assertIn('if (event.code === "KeyF" && !event.repeat && !typing(event.target)) {', PAGE)
        self.assertIn('if (typing(event.target)) driveKeys.clear();', PAGE)

    def test_space_never_presses_start_or_stop(self):
        self.assertIn('for (const id of ["start", "stop"]) for (const type of ["keydown", "keyup"]) {', PAGE)
        self.assertIn('if (event.code === "Space") event.preventDefault();', PAGE)

    def test_leaving_the_page_still_releases_driving(self):
        self.assertIn('window.addEventListener("blur", releaseGamepad);', PAGE)
        self.assertIn('document.addEventListener("visibilitychange", () => { if (document.hidden) releaseGamepad(); });', PAGE)

    def test_old_data_is_said_to_be_old(self):
        freshness = PAGE[PAGE.index('function renderFreshness()'):PAGE.index('// Called after every status poll')]
        for words in ('ArcSim is not answering', 'The dashboard bridge is not answering', 'The simulation clock has not moved',
                      'Stop still works', 'Stop cannot reach the simulation', 'OLD DATA'):
            self.assertIn(words, freshness, words)
        self.assertIn('document.body.classList.toggle("stale", !!text);', freshness)
        self.assertIn('body.stale .hud-tile, body.stale #map-box canvas, body.stale #pov-box { opacity: 0.4; }', PAGE)
        # Polls give up rather than hang, so the age keeps counting.
        for poll in ('api("/api/status", undefined, 4000)', 'api("/api/live/state", undefined, 3000)',
                     'api("/api/match", undefined, 4000)'):
            self.assertIn(poll, PAGE)

    def test_a_goal_is_marked_before_the_request_and_can_fail_visibly(self):
        send = PAGE[PAGE.index('async function sendNavigationGoal(x, y) {'):PAGE.index('$("nav-goal").addEventListener')]
        self.assertLess(send.index('state: "pending"'), send.index('drawMap();'))
        self.assertLess(send.index('drawMap();'), send.index('await api("/api/control"'))
        self.assertIn('goal.state = "failed"; goal.error = error.message;', send)
        self.assertIn('failed: ["Failed", "--danger"]', PAGE)

    def test_polls_do_not_rebuild_what_is_in_use(self):
        for guard in ('if (table.dataset.shown === shown) return;', 'if (box.dataset.shown === shown) return;',
                      'grid.dataset.lit === lit ? [] : LIGHTS', 'if (key === layoutKey) return;'):
            self.assertIn(guard, PAGE, guard)


if __name__ == '__main__':
    unittest.main()
