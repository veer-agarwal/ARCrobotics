"""What the launcher and the bridge tell the dashboard page about a run, so the page
holds no scenario names and no guesses: what the run provides (/api/status), the
optional team logo, the page's network policy, and Nav2's word on a goal the
dashboard sent. Against the host stand-ins: no Docker, ROS or browser."""
import http.client
import json
import os
import signal
import subprocess
import sys
import time
import unittest

from arc_sim import launcher, paths, scenario
from arc_sim.backends import get as get_backend

from ._standins import StandIns

ARC = os.path.join(paths.REPO_ROOT, 'arc')
sys.path.insert(0, os.path.join(paths.SIMULATION_DIR, 'arc_dashboard'))
import dashboard_state as ds  # noqa: E402

KEYS = {'camera', 'camera_in_scenario', 'referee', 'opponent', 'nav', 'shooter', 'autoaim'}


def provided(name, mode=None, profile='practice'):
    loaded = scenario.load(os.path.join(paths.SCENARIOS_DIR, name + '.yaml'), mode)
    return launcher.provides(loaded, get_backend(loaded['backend']), {'autonomy_profile': profile})


class Provides(unittest.TestCase):
    def test_every_scenario_and_control_mode_answers_every_question(self):
        for item in launcher.list_scenarios():
            for mode in item['control_modes']:
                if mode['supported']:
                    given = provided(item['name'], mode['id'])
                    self.assertEqual(set(given), KEYS, (item['file'], mode['id']))
                    self.assertTrue(all(isinstance(v, bool) for v in given.values()))

    def test_match_autonomy_always_has_a_referee_and_nav2(self):
        for name in ('sentry_vs_opponent', 'jetson_autonomy', 'sentry_tournament_duel'):
            given = provided(name, 'full')
            self.assertTrue(given['referee'] and given['nav'], name)
        self.assertFalse(provided('jetson_autonomy', 'nav')['referee'])
        self.assertFalse(provided('jetson_autonomy', 'manual')['nav'])

    def test_the_camera_is_off_in_the_light_profile_only_when_nav2_drives(self):
        self.assertEqual(provided('sentry_vs_opponent', 'aim', 'practice')['camera'], True)
        light = provided('sentry_vs_opponent', 'full', 'practice')
        self.assertEqual((light['camera'], light['camera_in_scenario']), (False, True))
        self.assertTrue(provided('sentry_vs_opponent', 'full', 'validation')['camera'])
        solo = provided('sentry_solo', 'manual')
        self.assertEqual((solo['camera'], solo['camera_in_scenario']), (False, False))

    def test_opponent_and_shooter_come_from_the_scenario(self):
        battle = provided('sentry_vs_opponent', 'aim')
        self.assertTrue(battle['opponent'] and battle['shooter'] and battle['autoaim'])
        practice = provided('jetson_autonomy', 'nav')
        self.assertFalse(practice['opponent'] or practice['shooter'] or practice['autoaim'])


class Served(StandIns):
    def setUp(self):
        super().setUp()
        self.proc = subprocess.Popen([ARC, 'launcher', '--no-browser', '--port', '0'], env=self.env,
                                     stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                                     stderr=subprocess.STDOUT, text=True)
        deadline = time.time() + 30
        while time.time() < deadline:
            line = self.proc.stdout.readline()
            if line.startswith('ArcSim launcher: '):
                url = line.split(': ', 1)[1].strip()
                self.port, self.token = int(url.split(':')[2].split('/')[0]), url.split('#t=')[1]
                return
        self.fail('the launcher printed no address')

    def tearDown(self):
        if self.proc.poll() is None:
            self.proc.send_signal(signal.SIGINT)
            try:
                self.proc.communicate(timeout=120)
            except subprocess.TimeoutExpired:
                self.proc.kill()
        super().tearDown()

    def get(self, path, token=True, host=None):
        conn = http.client.HTTPConnection('127.0.0.1', self.port, timeout=10)
        headers = {'Host': host or f'127.0.0.1:{self.port}'}
        if token:
            headers['X-Arc-Token'] = self.token
        conn.request('GET', path, headers=headers)
        response = conn.getresponse()
        raw = response.read()
        conn.close()
        return response, raw

    def post(self, path, body):
        conn = http.client.HTTPConnection('127.0.0.1', self.port, timeout=10)
        conn.request('POST', path, body=json.dumps(body), headers={
            'X-Arc-Token': self.token, 'Host': f'127.0.0.1:{self.port}', 'Content-Type': 'application/json'})
        response = conn.getresponse()
        response.read()
        conn.close()
        return response.status

    def test_status_says_what_the_run_provides(self):
        self.assertIsNone(json.loads(self.get('/api/status')[1])['provides'])
        self.assertEqual(self.post('/api/start', {'scenario': 'jetson_autonomy.yaml', 'control_mode': 'full',
                                                  'autonomy_profile': 'practice', 'view': 'headless'}), 202)
        deadline = time.time() + 120
        while time.time() < deadline:
            state = json.loads(self.get('/api/status')[1])
            if state['job'] and not state['job']['running']:
                break
            time.sleep(0.3)
        given = state['provides']
        self.assertEqual(set(given), KEYS)
        self.assertTrue(given['referee'] and given['nav'])
        self.assertFalse(given['camera'])
        self.assertTrue(given['camera_in_scenario'])
        self.assertEqual(state['camera'], given['camera'])          # the older field keeps its meaning

    def test_the_page_may_load_only_itself_and_its_own_api(self):
        response, page = self.get('/', token=False)
        self.assertEqual(response.status, 200)
        policy = response.getheader('Content-Security-Policy')
        self.assertEqual(policy, launcher.PAGE_POLICY)
        directives = dict(part.strip().split(' ', 1) for part in policy.split(';'))
        self.assertEqual(directives['default-src'], "'none'")
        self.assertEqual(directives['connect-src'], "'self'")
        self.assertEqual(directives['img-src'], "'self' blob: data:")
        for directive in directives.values():
            self.assertNotIn('http', directive)                     # no outside host is ever allowed
            self.assertNotIn('*', directive)

    def test_the_logo_is_served_only_when_the_file_is_there(self):
        self.assertEqual(set(launcher.ASSETS), {'/assets/logo.svg', '/assets/logo.png'})
        for path in launcher.ASSETS:
            if not os.path.isfile(os.path.join(launcher.ASSETS_DIR, os.path.basename(path))):
                self.assertEqual(self.get(path, token=False)[0].status, 404)
        self.assertEqual(self.get('/assets/logo.svg', token=False, host='evil.example')[0].status, 403)
        hud_logo = self.get('/assets/typec-ultraviolet.png', token=False)[0]
        self.assertEqual((hud_logo.status, hud_logo.getheader('Content-Type')), (200, 'image/png'))
        self.assertEqual(self.get('/assets/../launcher.py', token=False)[0].status, 404)
        self.assertEqual(self.get('/assets/other.svg', token=False)[0].status, 404)


class DeadBridge(unittest.TestCase):
    def test_a_relay_that_answers_with_something_else_is_a_bridge_that_does_not_answer(self):
        # Seen live on WSL2 when the bridge was killed mid-run: the relay's line was not a reply, the
        # launcher's request thread died on it, and the page got an empty response instead of a reason.
        from arc_sim import bridge_relay
        relay = bridge_relay.Relay([sys.executable, '-c',
                                    'import sys; sys.stdin.readline(); print("Error response from daemon", flush=True)'])
        try:
            with self.assertRaises(OSError):
                relay.request('/state', timeout=1.0)
        finally:
            relay.close()


class LogoFile(unittest.TestCase):
    def test_a_dropped_in_logo_is_read_from_the_assets_folder(self):
        # The route reads arc_sim/assets/<name>; nothing else in that folder is reachable.
        self.assertEqual(launcher.ASSETS_DIR, os.path.join(paths.REPO_ROOT, 'arc_sim', 'assets'))
        self.assertTrue(all(os.path.basename(path) in ('logo.svg', 'logo.png') for path in launcher.ASSETS))


class GoalStatus(unittest.TestCase):
    """dashboard_state: Nav2's status for the goal the dashboard sent (pure Python)."""

    def test_a_sent_goal_is_only_sent_until_nav2_speaks(self):
        state = ds.State()
        self.assertIsNone(state.autonomy['goal'])
        self.assertEqual(state.goal_sent(1.2, -0.7, 40.0), 1)
        self.assertEqual(state.autonomy['goal'], {'seq': 1, 'x': 1.2, 'y': -0.7, 'sent_sim_time': 40.0, 'status': 'sent'})

    def test_goals_accepted_before_ours_are_not_ours(self):
        state = ds.State()
        state.goal_sent(1.0, 0.0, 40.0)
        state.goal_statuses([(12.0, 4), (39.9, 6)])                 # an old success and an old failure
        self.assertEqual(state.autonomy['goal']['status'], 'sent')

    def test_nav2_accepts_then_arrives(self):
        state = ds.State()
        state.goal_sent(1.0, 0.0, 40.0)
        for code, word in ((1, 'accepted'), (2, 'accepted'), (4, 'arrived')):
            state.goal_statuses([(12.0, 4), (40.1, code)])
            self.assertEqual(state.autonomy['goal']['status'], word)

    def test_a_goal_nav2_gives_up_on_is_failed_not_accepted(self):
        state = ds.State()
        state.goal_sent(1.0, 0.0, 40.0)
        state.goal_statuses([(40.1, 2)])
        state.goal_statuses([(40.1, 6)])
        self.assertEqual(state.autonomy['goal']['status'], 'failed')

    def test_a_new_goal_starts_again_and_takes_the_newest_status(self):
        state = ds.State()
        state.goal_sent(1.0, 0.0, 40.0)
        state.goal_statuses([(40.1, 4)])
        self.assertEqual(state.goal_sent(2.0, 0.5, 60.0), 2)
        self.assertEqual(state.autonomy['goal']['status'], 'sent')
        state.goal_statuses([(40.1, 5), (60.2, 2)])                 # the first was canceled, ours is running
        self.assertEqual(state.autonomy['goal']['status'], 'accepted')

    def test_nav2_saying_done_far_from_the_goal_is_not_arrived(self):
        # Seen live: goals a second apart, and Nav2 reports the last one succeeded 2.5 m short of it.
        state = ds.State()
        state.sentry_pose = (-1.17, -1.52, 0.0, 0.0, 0.0, 0.0, 1.0)
        state.goal_sent(1.19, -0.69, 17.772)
        state.goal_statuses([(16.578, 6), (17.772, 4)])
        self.assertEqual(state.autonomy['goal']['status'], 'short')
        state.sentry_pose = (1.0, -0.6, 0.0, 0.0, 0.0, 0.0, 1.0)      # within ARRIVAL_SLACK_M of the goal
        state.goal_statuses([(17.772, 4)])
        self.assertEqual(state.autonomy['goal']['status'], 'arrived')
        self.assertEqual(ds.ARRIVAL_SLACK_M, 0.5)

    def test_statuses_without_a_goal_change_nothing(self):
        state = ds.State()
        state.goal_statuses([(5.0, 2)])
        self.assertIsNone(state.autonomy['goal'])

    def test_the_snapshot_copies_the_goal(self):
        with open(os.path.join(paths.SIMULATION_DIR, 'arc_dashboard', 'dashboard_state.py'), encoding='utf-8') as handle:
            self.assertIn("goal=dict(self.autonomy['goal']) if self.autonomy['goal'] else None", handle.read())

    def test_the_bridge_listens_to_nav2_and_numbers_its_goals(self):
        with open(os.path.join(paths.SIMULATION_DIR, 'arc_dashboard', 'dashboard_bridge.py'), encoding='utf-8') as handle:
            bridge = handle.read()
        self.assertIn("'/navigate_to_pose/_action/status'", bridge)
        self.assertIn("'seq': seq", bridge)
        # Match Autonomy sends no dashboard goals, so it does not listen.
        self.assertIn('if not match_autonomy:', bridge)


if __name__ == '__main__':
    unittest.main()
