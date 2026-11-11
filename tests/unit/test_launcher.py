"""The launcher (`./arc`, no command) and its page API, end to end, against stand-ins.

The real launcher process runs with the host stand-ins from _standins.py: no
Docker, ROS, Gazebo, browser or terminal. It drives the real `./arc up`,
`check` and `down` as child processes, which is the point: the page adds no
launch behaviour of its own.
"""
import http.client
import json
import os
import shutil
import signal
import subprocess
import time
import unittest

import yaml

from arc_sim import paths

from ._standins import StandIns

ARC = os.path.join(paths.REPO_ROOT, 'arc')


def _dev_only_ids(page):
    """ids of the elements that are, or are inside, an element with class "dev"."""
    from html.parser import HTMLParser
    void = {'input', 'meta', 'br', 'img', 'link', 'hr'}

    class Walk(HTMLParser):
        def __init__(self):
            super().__init__()
            self.stack, self.found = [], set()

        def handle_starttag(self, tag, attrs):
            attrs = dict(attrs)
            dev = 'dev' in (attrs.get('class') or '').split() or bool(
                self.stack and self.stack[-1][1])
            if attrs.get('id') and dev:
                self.found.add(attrs['id'])
            if tag not in void:
                self.stack.append((tag, dev))

        def handle_endtag(self, tag):
            while self.stack:
                if self.stack.pop()[0] == tag:
                    break
    walk = Walk()
    walk.feed(page)
    return walk.found


class StandInBridge:
    """Answers like simulation/arc_dashboard/dashboard_bridge.py, Host check included."""

    JPEG = b'\xff\xd8stand-in jpeg\xff\xd9'
    RULES = ('<root main_tree_to_execute="Rules"><BehaviorTree ID="Rules">'
             '<Decide name="Default" action="patrol"/></BehaviorTree></root>')

    def __init__(self, port, camera=True):
        import http.server
        import threading
        self.rules = rules = {'xml': StandInBridge.RULES, 'revision': 0, 'source': 'file'}
        self.rule_posts = posts = []
        # Filled by a test: what GET /rules reports while /behavior/state trails the apply.
        self.lagging = lagging = {}
        state = {'sim_time': 12.5, 'truth': {'sentry': {'x': -2.05, 'y': 0.0, 'yaw': 0.0},
                                              'opponent': {'x': 0.0, 'y': 0.0, 'yaw': 1.0, 'plates': []}},
                 'estimate': {'processor': {'robot_center': {'x': 0.03, 'y': 0.01, 'z': 0.2}},
                              'tracker': None},
                 'detection': {'plate_visible': True, 'armors': 2}, 'aim': None, 'gimbal': None,
                 'trails': {'sentry': [], 'opponent': []}, 'camera_frames': 9}
        allowed = {f'127.0.0.1:{port}', f'localhost:{port}'}

        class Handler(http.server.BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def do_GET(self):
                if self.headers.get('Host') not in allowed:
                    body, code, kind = b'{}', 403, 'application/json'
                elif self.path == '/state':
                    body, code, kind = json.dumps(state).encode(), 200, 'application/json'
                elif self.path == '/rules':
                    body, code, kind = json.dumps(lagging or rules).encode(), 200, 'application/json'
                elif self.path == '/camera.jpg' and camera:
                    body, code, kind = StandInBridge.JPEG, 200, 'image/jpeg'
                else:
                    body, code, kind = b'{"error": "no"}', 404, 'application/json'
                self.answer(code, body, kind)

            def answer(self, code, body, kind='application/json'):
                self.send_response(code)
                self.send_header('Content-Type', kind)
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def do_POST(self):
                request = json.loads(self.rfile.read(int(self.headers['Content-Length'])))
                if self.headers.get('Host') not in allowed or self.path != '/rules':
                    return self.answer(404, b'{"error": "no"}')
                posts.append(request)
                # In the order of RuleSet::replace: an unchanged document wins over a stale base.
                if request['xml'] == rules['xml']:
                    reply = {'ok': True, 'reason': 'identical to the live rules; nothing changed'}
                elif request['base_revision'] != rules['revision']:
                    reply = {'ok': False, 'reason': f'rules changed: the live revision is {rules["revision"]}'}
                elif 'robot refuses' in request['xml']:
                    reply = {'ok': False, 'reason': 'the robot refused this'}
                else:
                    rules.update(xml=request['xml'], revision=rules['revision'] + 1, source='live')
                    reply = {'ok': True, 'reason': f'applied rules revision {rules["revision"]}'}
                self.answer(200, json.dumps(reply).encode())
        self.server = http.server.ThreadingHTTPServer(('127.0.0.1', port), Handler)
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def close(self):
        self.server.shutdown()
        self.server.server_close()


class Launcher(StandIns):
    def setUp(self):
        super().setUp()
        self.proc = None

    def tearDown(self):
        if self.proc and self.proc.poll() is None:
            self.proc.send_signal(signal.SIGINT)
            try:
                self.proc.communicate(timeout=120)
            except subprocess.TimeoutExpired:
                self.proc.kill()
        super().tearDown()

    def launch(self, env=None):
        self.proc = subprocess.Popen([ARC, 'launcher', '--no-browser', '--port', '0'],
                                     env=dict(self.env, **(env or {})), stdin=subprocess.DEVNULL,
                                     stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        deadline = time.time() + 30
        while time.time() < deadline:
            line = self.proc.stdout.readline()
            if line.startswith('ArcSim launcher: '):
                url = line.split(': ', 1)[1].strip()
                self.port = int(url.split(':')[2].split('/')[0])
                self.token = url.split('#t=')[1]
                return
        self.fail('the launcher printed no address')

    def call(self, method, path, body=None, token=None, host=None):
        conn = http.client.HTTPConnection('127.0.0.1', self.port, timeout=10)
        headers = {'X-Arc-Token': self.token if token is None else token,
                   'Host': host or f'127.0.0.1:{self.port}'}
        data = None
        if body is not None:
            data = json.dumps(body)
            headers['Content-Type'] = 'application/json'
        conn.request(method, path, body=data, headers=headers)
        response = conn.getresponse()
        raw = response.read()
        conn.close()
        try:
            return response.status, json.loads(raw)
        except ValueError:
            return response.status, raw.decode()

    def status(self):
        return self.call('GET', '/api/status')[1]

    def wait_job(self, kind, timeout=120):
        deadline = time.time() + timeout
        while time.time() < deadline:
            s = self.status()
            if s['job'] and s['job']['kind'] == kind and not s['job']['running']:
                return s
            time.sleep(0.3)
        self.fail(f'{kind} did not finish within {timeout} s')

    def log(self):
        return '\n'.join(self.call('GET', '/api/log?since=0')[1]['lines'])

    # ---- tests ------------------------------------------------------------
    def test_control_mode_survives_reset_and_rejects_unsupported_navigation(self):
        self.launch()
        code, body = self.call('POST', '/api/start', {'scenario': 'opponent_spin.yaml', 'control_mode': 'nav'})
        self.assertEqual(code, 409)
        self.assertIn('Requires', body['error'])
        code, _ = self.call('POST', '/api/start', {'scenario': 'jetson_autonomy.yaml',
                                                'control_mode': 'manual', 'view': 'headless'})
        self.assertEqual(code, 202)
        state = self.wait_job('start')
        self.assertEqual(state['job']['rc'], 0, self.log())
        self.assertEqual(state['run']['control_mode'], 'manual')
        self.assertEqual(state['modes']['chassis'], 'mcu')
        self.assertEqual(state['modes']['input'], 'keyboard')
        with open(os.path.join(self.state, 'args')) as handle:
            self.assertNotIn('autonomy:=true', handle.read())
        time.sleep(1.1)
        self.call('POST', '/api/reset', {'what': 'scenario'})
        state = self.wait_job('reset')
        self.assertEqual(state['job']['rc'], 0, self.log())
        self.assertEqual(state['run']['control_mode'], 'manual')
        self.assertEqual(state['modes']['input'], 'keyboard')

    def test_api_needs_the_token_and_a_local_host(self):
        self.launch()
        self.assertEqual(self.call('GET', '/api/status', token='')[0], 403)
        self.assertEqual(self.call('GET', '/api/status', token='wrong')[0], 403)
        self.assertEqual(self.call('POST', '/api/start', {'scenario': 'x'}, token='')[0], 403)
        self.assertEqual(self.call('GET', '/api/status', host='evil.example:80')[0], 403)
        code, page = self.call('GET', '/')
        self.assertEqual(code, 200)
        self.assertIn('<title>ArcSim Dashboard</title>', page)
        self.assertEqual(self.call('GET', '/api/status')[0], 200)

    def test_scenarios_come_from_the_yaml_files(self):
        self.launch()
        listed = self.call('GET', '/api/scenarios')[1]['scenarios']
        files = sorted(f for f in os.listdir(paths.SCENARIOS_DIR)
                       if f.endswith('.yaml') and f != 'worlds.yaml')
        self.assertEqual(sorted(s['file'] for s in listed), files)
        for item in listed:
            with open(os.path.join(paths.SCENARIOS_DIR, item['file']), encoding='utf-8') as handle:
                data = yaml.safe_load(handle)
            self.assertEqual(item['name'], data['name'])
            self.assertEqual(item['description'], data['description'])
            self.assertTrue(item['runnable'], item)
        self.assertEqual(listed[0]['category'], 'practice')    # practice first, tests after
        # No display mode in the list: how a run is watched is chosen at Start.
        self.assertTrue(all('display' not in s for s in listed))
        self.assertFalse(any('_headless' in s['file'] for s in listed))

    def test_rejects_unknown_scenarios_and_paths(self):
        self.launch()
        for name in ('nope.yaml', '../arc.repos', os.path.join(paths.SCENARIOS_DIR, 'sentry_solo.yaml')):
            code, body = self.call('POST', '/api/start', {'scenario': name})
            self.assertEqual(code, 409, name)
            self.assertIn('unknown scenario', body['error'])
        self.assertFalse(os.path.exists(os.path.join(self.state, 'args')))

    def test_start_check_stop(self):
        self.launch()
        self.assertEqual(self.call('POST', '/api/check', {})[0], 409)        # nothing to check yet
        code, _ = self.call('POST', '/api/start', {'scenario': 'check_opponent_spin.yaml', 'view': 'headless'})
        self.assertEqual(code, 202)
        s = self.wait_job('start')
        self.assertEqual(s['job']['rc'], 0, self.log())
        self.assertTrue(s['active'] and s['owned'])
        self.assertEqual(s['scenario_name'], 'check_opponent_spin')
        self.assertEqual(s['view'], 'headless')
        self.assertEqual(s['lights'], {'backend': 'ok', 'sensors': 'ok', 'cv': 'ok', 'autoaim': 'ok',
                                       'controller': 'na'})
        self.assertIn('$ ./arc up scenarios/check_opponent_spin.yaml --detach --source-mode stable --headless\n',
                      self.log() + '\n')
        self.assertNotIn('foxglove', json.dumps(s).lower())
        with open(os.path.join(self.state, 'args')) as handle:
            self.assertIn('sentry_autoaim_sim combined_sim.launch.py', handle.read())
        self.assertEqual(self.call('POST', '/api/start', {'scenario': 'sentry_solo.yaml'})[0], 409)

        self.assertEqual(self.call('POST', '/api/check', {})[0], 202)
        s = self.wait_job('check')
        self.assertEqual(s['job']['rc'], 0, self.log())
        self.assertIn('--live-only', self.log())
        self.assertIn('LIVE CHECKS PASSED', self.log())
        self.assertTrue(os.path.exists(os.path.join(self.state, 'running')))    # still up

        self.assertEqual(self.call('POST', '/api/stop', {})[0], 202)
        s = self.wait_job('stop')
        self.assertFalse(s['active'])
        self.assertFalse(os.path.exists(os.path.join(self.state, 'running')))
        self.assertEqual(self.run_json()['state'], 'stopped')
        # Ordinary page reads after Stop must never launch a new container.
        for endpoint in ('/', '/api/status', '/api/scene', '/api/telemetry', '/api/camera'):
            self.call('GET', endpoint)
        self.assertFalse(os.path.exists(os.path.join(self.state, 'running')))

    def test_metrics_come_from_the_runs_own_files(self):
        self.launch()
        self.assertEqual(self.call('GET', '/api/metrics')[1]['metrics'], {})
        self.call('POST', '/api/start', {'scenario': 'check_opponent_spin.yaml', 'view': 'headless'})
        self.assertEqual(self.wait_job('start')['job']['rc'], 0, self.log())
        m = self.call('GET', '/api/metrics')[1]['metrics']
        self.assertEqual(m['aim']['rows'], 30)
        self.assertEqual(m['aim']['hit_rate'], 1.0)
        self.assertAlmostEqual(m['aim']['aim_error_mean_deg'], 0.03)
        self.assertAlmostEqual(m['truth_eval']['angle_deg_rms'], 0.01564)
        self.assertEqual(m['tracker']['fps'], 99.3)

    def test_parity_panel_and_modes(self):
        self.launch()
        static = self.call('GET', '/api/parity')[1]
        self.assertFalse(static['saved'])
        self.assertIn('aim_solution', [r['id'] for r in static['rows']])
        self.assertEqual(self.call('POST', '/api/parity', {})[0], 409)       # nothing running
        self.call('POST', '/api/start', {'scenario': 'lidar_dropout.yaml', 'view': 'headless'})
        s = self.wait_job('start')
        self.assertEqual(s['job']['rc'], 0, self.log())
        self.assertEqual(s['faults'], {'lidar': {'dropout': 0.3, 'latency_s': 0.05}})            # the fault banner
        self.assertEqual(s['modes'], {'detector': 'ground_truth', 'localization': 'truth',
                                      'chassis': 'direct', 'input': 'keyboard'})
        self.assertEqual(self.call('POST', '/api/parity', {})[0], 202)
        self.assertEqual(self.wait_job('parity')['job']['rc'], 0, self.log())
        saved = self.call('GET', '/api/parity')[1]
        self.assertTrue(saved['saved'])
        self.assertEqual(saved['modes']['faults'], {'lidar': {'dropout': 0.3, 'latency_s': 0.05}})

    def test_controller_keys_come_from_the_controllers_source(self):
        self.launch()
        combined = self.call('GET', '/api/keys?scenario=sentry_vs_opponent.yaml')[1]['keys']
        self.assertIn('I/K J/L U/O', combined)            # control.py HELP
        solo = self.call('GET', '/api/keys?scenario=sentry_solo.yaml')[1]['keys']
        self.assertIn('W / S', solo)                      # drive_teleop.py "Keys"
        self.assertNotIn('I/K', solo)
        self.assertEqual(self.call('GET', '/api/keys?scenario=../arc.repos')[0], 409)

    @unittest.skipUnless(os.path.isdir('/tmp/.X11-unix'), 'no X11 socket directory here (Linux desktop only)')
    def test_open_gazebo_and_rviz_on_a_visual_run(self):
        self.launch(env={'DISPLAY': ':99'})
        self.assertEqual(self.call('POST', '/api/view', {'which': 'gazebo'})[0], 409)   # nothing runs
        self.call('POST', '/api/start', {'scenario': 'sentry_vs_opponent.yaml'})
        s = self.wait_job('start')
        self.assertEqual(s['job']['rc'], 0, self.log())
        with open(os.path.join(self.state, 'args')) as handle:
            self.assertIn('headless:=true', handle.read())                 # headless world
        self.assertEqual(s['views'], {'available': True, 'gazebo': False, 'rviz': False,
                                      'reason': None})
        for which in ('gazebo', 'rviz'):
            code, body = self.call('POST', '/api/view', {'which': which})
            self.assertEqual(code, 200, body)
        self.assertIn('already open', json.dumps(self.call('POST', '/api/view', {'which': 'rviz'})[1]))
        time.sleep(3.2)                                                     # the status cache
        views = self.status()['views']
        self.assertTrue(views['gazebo'] and views['rviz'], views)
        with open(os.path.join(self.state, 'xhost')) as handle:
            self.assertIn('+SI:localuser:', handle.read())                  # granted on first use
        self.assertEqual(self.call('POST', '/api/view', {'which': 'blender'})[0], 409)
        self.call('POST', '/api/stop', {})
        self.wait_job('stop')
        with open(os.path.join(self.state, 'xhost')) as handle:
            self.assertIn('-SI:localuser:', handle.read())                  # revoked at stop

    def test_no_windows_for_a_run_without_a_display(self):
        self.launch()                                                       # no DISPLAY
        self.call('POST', '/api/start', {'scenario': 'check_opponent_spin.yaml', 'view': 'visual'})
        s = self.wait_job('start')
        self.assertFalse(s['views']['available'])
        self.assertIn('without a desktop display', s['views']['reason'])
        code, body = self.call('POST', '/api/view', {'which': 'gazebo'})
        self.assertEqual(code, 409)
        self.assertIn('no desktop display', body['error'])

    def test_headless_runs_never_open_windows(self):
        self.launch(env={'DISPLAY': ':99'})                                  # a desktop is there
        self.call('POST', '/api/start', {'scenario': 'opponent_spin.yaml', 'view': 'headless'})
        s = self.wait_job('start')
        self.assertEqual(s['job']['rc'], 0, self.log())
        with open(os.path.join(self.state, 'docker.log')) as handle:
            self.assertNotIn('DISPLAY=', handle.read())                      # no X11 at all
        self.assertFalse(s['views']['available'])
        self.assertIn('Headless / Testing', s['views']['reason'])
        code, body = self.call('POST', '/api/view', {'which': 'rviz'})
        self.assertEqual(code, 409)
        self.assertIn('Headless / Testing', body['error'])
        self.assertEqual(self.call('POST', '/api/start', {'scenario': 'x.yaml', 'view': 'gui'})[0], 409)

    def test_macos_visual_run_opens_windows_over_vnc(self):
        # No XQuartz (DISPLAY unset): a Mac shows each window over VNC instead.
        self.launch(env={'ARC_HOST_KIND': 'macos'})
        self.call('POST', '/api/start', {'scenario': 'sentry_vs_opponent.yaml'})
        s = self.wait_job('start')
        self.assertEqual(s['job']['rc'], 0, self.log())
        with open(os.path.join(self.state, 'docker.log')) as handle:
            log = handle.read()
        self.assertNotIn('X11-unix', log)                                   # no socket to share
        self.assertIn('gpu-macos.yaml', log)
        self.assertTrue(s['views']['available'], s['views'])
        self.assertEqual(self.call('POST', '/api/view', {'which': 'rviz'})[0], 200)
        with open(os.path.join(self.state, 'opened')) as handle:
            self.assertRegex(handle.read(), r'vnc://:[0-9a-f]{8}@127\.0\.0\.1:5901')
        self.assertFalse(os.path.exists(os.path.join(self.state, 'xhost')))
        self.call('POST', '/api/stop', {})
        self.wait_job('stop')

    @unittest.skipUnless(os.path.isdir('/tmp/.X11-unix'), 'no X11 socket directory here (Linux desktop only)')
    def test_open_gazebo_and_rviz_on_a_visual_run(self):
        self.launch(env={'DISPLAY': ':99'})
        self.assertEqual(self.call('POST', '/api/view', {'which': 'gazebo'})[0], 409)   # nothing runs
        self.call('POST', '/api/start', {'scenario': 'sentry_vs_opponent.yaml'})
        s = self.wait_job('start')
        self.assertEqual(s['job']['rc'], 0, self.log())
        with open(os.path.join(self.state, 'args')) as handle:
            self.assertIn('headless:=true', handle.read())                 # headless world
        self.assertEqual(s['views'], {'available': True, 'gazebo': False, 'rviz': False,
                                      'reason': None})
        for which in ('gazebo', 'rviz'):
            code, body = self.call('POST', '/api/view', {'which': which})
            self.assertEqual(code, 200, body)
        self.assertIn('already open', json.dumps(self.call('POST', '/api/view', {'which': 'rviz'})[1]))
        time.sleep(3.2)                                                     # the status cache
        views = self.status()['views']
        self.assertTrue(views['gazebo'] and views['rviz'], views)
        with open(os.path.join(self.state, 'xhost')) as handle:
            self.assertIn('+SI:localuser:', handle.read())                  # granted on first use
        self.assertEqual(self.call('POST', '/api/view', {'which': 'blender'})[0], 409)
        self.call('POST', '/api/stop', {})
        self.wait_job('stop')
        with open(os.path.join(self.state, 'xhost')) as handle:
            self.assertIn('-SI:localuser:', handle.read())                  # revoked at stop

    def test_no_windows_for_a_run_without_a_display(self):
        self.launch()                                                       # no DISPLAY
        self.call('POST', '/api/start', {'scenario': 'check_opponent_spin.yaml', 'view': 'visual'})
        s = self.wait_job('start')
        self.assertFalse(s['views']['available'])
        self.assertIn('without a desktop display', s['views']['reason'])
        code, body = self.call('POST', '/api/view', {'which': 'gazebo'})
        self.assertEqual(code, 409)
        self.assertIn('no desktop display', body['error'])

    def test_headless_runs_never_open_windows(self):
        self.launch(env={'DISPLAY': ':99'})                                  # a desktop is there
        self.call('POST', '/api/start', {'scenario': 'opponent_spin.yaml', 'view': 'headless'})
        s = self.wait_job('start')
        self.assertEqual(s['job']['rc'], 0, self.log())
        with open(os.path.join(self.state, 'docker.log')) as handle:
            self.assertNotIn('DISPLAY=', handle.read())                      # no X11 at all
        self.assertFalse(s['views']['available'])
        self.assertIn('Headless / Testing', s['views']['reason'])
        code, body = self.call('POST', '/api/view', {'which': 'rviz'})
        self.assertEqual(code, 409)
        self.assertIn('Headless / Testing', body['error'])
        self.assertEqual(self.call('POST', '/api/start', {'scenario': 'x.yaml', 'view': 'gui'})[0], 409)

    @unittest.skipUnless(os.path.isdir('/tmp/.X11-unix'), 'no X11 socket directory here (Linux desktop only)')
    def test_any_scenario_can_open_windows_in_visual_mode(self):
        self.launch(env={'DISPLAY': ':99'})
        for name in ('sentry_solo.yaml', 'occluded_target.yaml'):
            self.call('POST', '/api/start', {'scenario': name, 'view': 'visual'})
            s = self.wait_job('start')
            self.assertEqual(s['job']['rc'], 0, self.log())
            self.assertEqual(s['view'], 'visual')
            self.assertTrue(s['views']['available'], s['views'])
            self.assertEqual(self.call('POST', '/api/view', {'which': 'rviz'})[0], 200)
            self.call('POST', '/api/stop', {})
            self.wait_job('stop')
            os.unlink(os.path.join(self.state, 'views'))

    def test_unknown_static_paths_are_not_served(self):
        self.launch()
        for path in ('/vendor/three/three.module.min.js', '/vendor/../launcher.py',
                     '/vendor/%2e%2e/launcher.py', '/launcher.py'):
            self.assertEqual(self.call('GET', path)[0], 404, path)

    # ---- P0: presets, modes, resets, recording, runs -------------------------
    def test_presets_appear_by_title_from_the_yaml(self):
        self.launch()
        listed = {s['file']: s for s in self.call('GET', '/api/scenarios')[1]['scenarios']}
        for name in ('opponent_spin', 'opponent_strafe', 'close_range_duel', 'long_range_duel',
                     'occluded_target', 'target_lost_reacquire', 'stationary_defense',
                     'sensor_dropout'):
            item = listed[name + '.yaml']
            with open(os.path.join(paths.SCENARIOS_DIR, name + '.yaml')) as handle:
                self.assertEqual(item['title'], yaml.safe_load(handle)['title'])
            self.assertTrue(item['runnable'], item['problems'])
        self.assertEqual(listed['occluded_target.yaml']['target_visibility'], 'never')

    def test_modes_are_presentation_only(self):
        self.launch()
        page = self.call('GET', '/')[1]
        self.assertIn('id="mode-operator"', page)
        self.assertIn('id="mode-developer"', page)
        self.assertIn('Visual / Interactive', page)
        self.assertIn('Headless / Testing', page)
        self.assertNotIn('Gazebo + RViz windows', page)
        self.assertIn('body.mode-operator .dev { display: none', page)
        # Developer-only elements sit in (or are) a .dev element; operator essentials do not.
        dev_only = _dev_only_ids(page)
        for element in ('check', 'reset-metrics', 'metrics', 'log', 'runs', 'open-folder', 'debug'):
            self.assertIn(element, dev_only)
        for element in ('start', 'stop', 'lights', 'record', 'mark', 'reset-target',
                        'reset-robots', 'reset-scenario', 'keys', 'last-run', 'view-gazebo',
                        'view-rviz'):
            self.assertNotIn(element, dev_only)
        self.assertNotIn('scenario', dev_only)
        self.assertNotIn('autonomy-profile', dev_only)

    def test_match_autonomy_honors_practice_profile(self):
        self.launch()
        code, _ = self.call('POST', '/api/start', {
            'scenario': 'jetson_autonomy.yaml', 'control_mode': 'full',
            'autonomy_profile': 'practice', 'view': 'headless'})
        self.assertEqual(code, 202)
        state = self.wait_job('start')
        self.assertEqual(state['job']['rc'], 0, self.log())
        self.assertEqual(state['run']['autonomy_profile'], 'practice')
        with open(os.path.join(self.state, 'args')) as handle:
            args = handle.read()
        self.assertIn('autonomy_profile:=practice', args)
        self.assertIn('referee_sim:=true', args)

    def _ready(self, scenario_file='check_opponent_spin.yaml', env=None, view='headless'):
        self.launch(env=env)
        self.call('POST', '/api/start', {'scenario': scenario_file, 'view': view})
        s = self.wait_job('start')
        self.assertEqual(s['job']['rc'], 0, self.log())
        return s

    def test_reset_target_robots_and_metrics(self):
        self.assertEqual(self.launch() or self.call('POST', '/api/reset', {'what': 'target'})[0], 409)
        self.proc.send_signal(signal.SIGINT)
        self.proc.communicate(timeout=60)
        self._ready()
        code, body = self.call('POST', '/api/reset', {'what': 'target'})
        self.assertEqual(code, 200, body)
        self.assertIn('opponent back at its spawn', body['result'])
        code, body = self.call('POST', '/api/reset', {'what': 'robots'})
        self.assertEqual(code, 200, body)
        with open(os.path.join(self.state, 'resets')) as handle:
            resets = handle.read()
        self.assertIn('set_pose', resets)
        self.assertNotIn('/control', resets)                       # never a world reset
        before = self.call('GET', '/api/metrics')[1]['metrics']['aim']['rows']
        self.assertEqual(before, 30)
        self.assertEqual(self.call('POST', '/api/reset', {'what': 'metrics'})[0], 200)
        after = self.call('GET', '/api/metrics')[1]['metrics']['aim']
        self.assertEqual((after['rows'], after['samples']), (0, 0))
        self.assertEqual(self.call('POST', '/api/reset', {'what': 'world'})[0], 409)
        marks = self.call('GET', '/api/run?id=last')[1]['bookmarks']
        self.assertEqual([m['text'] for m in marks], ['reset target', 'reset robots', 'metrics reset'])

    def test_repeated_reset_scenario_leaves_one_world(self):
        self._ready()
        first = self.status()['run']['id']
        pgids = []
        for _ in range(2):
            pgids.append(self.run_json()['pgid'])
            time.sleep(1.1)                                      # a new run folder name
            self.assertEqual(self.call('POST', '/api/reset', {'what': 'scenario'})[0], 200)
            s = self.wait_job('reset')
            self.assertEqual(s['job']['rc'], 0, self.log())
            self.assertTrue(s['active'] and s['owned'])
        self.assertNotEqual(self.status()['run']['id'], first)
        for pgid in pgids:                                        # the old worlds are gone
            alive = subprocess.run(['pgrep', '-g', str(pgid)], capture_output=True, text=True)
            self.assertEqual(alive.stdout.strip(), '')
        runs_dir = os.path.join(self.tmp, 'runs')
        states = [json.load(open(os.path.join(runs_dir, d, 'run.json')))['state']
                  for d in sorted(os.listdir(runs_dir)) if d != 'current']
        self.assertEqual(states, ['stopped', 'stopped', 'ready'])
        self.proc.send_signal(signal.SIGINT)                      # quitting stops the reset world too
        self.proc.communicate(timeout=120)
        self.assertFalse(os.path.exists(os.path.join(self.state, 'running')))

    def test_record_bookmark_and_summary(self):
        s = self._ready()
        run_dir = s['run']['dir']
        code, body = self.call('POST', '/api/record', {'action': 'start'})
        self.assertEqual(code, 200, body)
        self.assertEqual(self.status()['recording'][:4], 'rec-')
        with open(os.path.join(self.state, 'recording')) as handle:
            self.assertIn(f'-o /runs/{os.path.basename(run_dir)}/bags/rec-', handle.read())
        self.assertEqual(self.call('POST', '/api/record', {'action': 'start'})[0], 409)
        self.assertEqual(self.call('POST', '/api/bookmark', {'text': 'lost lock here'})[0], 200)
        self.assertEqual(self.call('POST', '/api/bookmark', {'text': '   '})[0], 409)
        self.assertEqual(self.call('POST', '/api/record', {'action': 'stop'})[0], 200)
        self.assertIsNone(self.status()['recording'])
        self.call('POST', '/api/record', {'action': 'start'})       # stopped by Stop Simulation
        self.call('POST', '/api/stop', {})
        self.wait_job('stop')
        self.assertFalse(os.path.exists(os.path.join(self.state, 'recording')), 'bag not closed')
        with open(os.path.join(run_dir, 'summary.json')) as handle:
            summary = json.load(handle)
        self.assertEqual(summary['aim']['solutions'], 30)
        self.assertEqual(len(summary['recordings']), 2)
        self.assertTrue(all(r['stopped_at'] for r in summary['recordings']))
        self.assertIn('lost lock here', [b['text'] for b in summary['bookmarks']])
        self.assertEqual(summary['title'], 'Acceptance check: opponent spinning (3 rad/s)')

    def test_runs_browsing_and_folder(self):
        s = self._ready(env={'DISPLAY': ':99'})
        self.call('POST', '/api/stop', {})
        self.wait_job('stop')
        runs_list = self.call('GET', '/api/runs')[1]['runs']
        self.assertEqual(runs_list[0]['run'], s['run']['id'])
        detail = self.call('GET', '/api/run?id=last')[1]
        self.assertEqual(detail['aim']['solutions'], 30)
        self.assertEqual(len(detail['timeline']), 30)
        self.assertTrue(any('truth eval' in line for line in detail['log_tail']))
        self.assertEqual(self.call('GET', '/api/run?id=../../etc')[0], 409)
        code, body = self.call('POST', '/api/open-folder', {'run': s['run']['id']})
        self.assertEqual(code, 200, body)
        deadline = time.time() + 10
        while not os.path.exists(os.path.join(self.state, 'opened')) and time.time() < deadline:
            time.sleep(0.1)
        with open(os.path.join(self.state, 'opened')) as handle:
            # realpath: on macOS the temporary directory /var/... is /private/var/...
            self.assertEqual(os.path.realpath(handle.read().strip()),
                             os.path.realpath(s['run']['dir']))
        cli = self.arc('runs', 'show', 'last')
        self.assertIn('solutions 30', cli.stdout)

    # ---- P1: tactical map, robot POV, game state -----------------------------
    def test_scene_is_the_arena_gazebo_loads(self):
        from arc_sim import scenario as scenario_mod
        from arc_sim.sources import field_geometry
        self.launch()
        scene = self.call('GET', '/api/scene')[1]
        structural = [b for b in field_geometry.structural_boxes() if b.name != 'floor']
        self.assertEqual([b['name'] for b in scene['boxes']], [b.name for b in structural])
        by_name = {b['name']: b for b in scene['boxes']}
        self.assertEqual((by_name['long_base_m']['x'], by_name['long_base_m']['y']), (-3.665, -0.3085))
        spawns = scenario_mod.worlds()['arc_2026_3v3']['spawns']
        self.assertEqual({z['name'] for z in scene['zones']}, set(spawns))
        self.assertEqual(scene['robots']['sentry'], {'length': 0.58, 'width': 0.58})
        self.assertEqual(self.call('GET', '/api/scene', token='')[0], 403)

    def test_live_view_and_camera_through_the_bridge(self):
        bridge = StandInBridge(int(self.env['ARC_BRIDGE_PORT']))
        try:
            s = self._ready('sentry_vs_opponent.yaml', view='visual')
            self.assertEqual(s['bridge']['ok'], True)
            self.assertTrue(s['camera'])                       # this scenario turns it on
            with open(os.path.join(self.state, 'bridge')) as handle:
                self.assertIn(f'--port {self.env["ARC_BRIDGE_PORT"]}', handle.read())
            live = self.call('GET', '/api/live/state')[1]
            self.assertTrue(live['available'])
            self.assertEqual(live['truth']['sentry']['x'], -2.05)
            self.assertIn('processor', live['estimate'])       # estimate stays apart from truth
            conn = http.client.HTTPConnection('127.0.0.1', self.port, timeout=10)
            conn.request('GET', '/api/live/camera.jpg', headers={'X-Arc-Token': self.token})
            response = conn.getresponse()
            self.assertEqual((response.status, response.getheader('Content-Type')), (200, 'image/jpeg'))
            self.assertEqual(response.read(), StandInBridge.JPEG)
            conn.close()
        finally:
            bridge.close()

    def test_live_view_explains_why_it_is_missing(self):
        self.launch()
        self.assertFalse(self.call('GET', '/api/live/state')[1]['available'])    # nothing running
        self.call('POST', '/api/start', {'scenario': 'opponent_spin.yaml', 'view': 'visual'})
        s = self.wait_job('start')
        self.assertFalse(s['camera'])                           # camera off in this scenario
        live = self.call('GET', '/api/live/state')[1]              # started, nothing answers
        self.assertFalse(live['available'])
        self.assertIn('does not answer', live['reason'])
        self.assertEqual(self.call('GET', '/api/live/camera.jpg')[0], 404)

    def test_a_failed_bridge_does_not_fail_the_run(self):
        open(os.path.join(self.state, 'bridge_fails'), 'w').close()
        s = self._ready('opponent_spin.yaml', view='visual')
        self.assertTrue(s['active'])
        self.assertFalse(s['bridge']['ok'])
        self.assertIn('WARNING: the dashboard bridge did not start', self.log())
        self.assertIn('boom', self.call('GET', '/api/live/state')[1]['reason'])

    def test_game_state_panel(self):
        self.launch()
        self.assertFalse(self.call('GET', '/api/match')[1]['active'])
        self.assertEqual(self.call('POST', '/api/match', {'action': 'start'})[0], 409)
        # Engineering scenarios without a referee retain the explicit placeholder state.
        self.call('POST', '/api/start', {'scenario': 'check_opponent_spin.yaml', 'view': 'headless'})
        self.wait_job('start')
        m = self.call('GET', '/api/match')[1]
        self.assertTrue(m['placeholder'] and m['active'])
        self.assertEqual(m['state'], 'idle')
        self.assertIsNone(m['remaining_s'])                     # no match length in the rules file
        self.assertEqual([r['id'] for r in m['robots']], ['red_sentry', 'blue_opponent'])
        self.assertEqual(m['robots'][0]['hp'], {'value': None, 'source': 'unknown'})
        self.assertEqual(self.call('POST', '/api/match', {'action': 'start'})[1]['state'], 'running')
        self.assertEqual(self.call('POST', '/api/match', {'action': 'start'})[0], 409)
        self.assertEqual(self.call('POST', '/api/match', {'action': 'pause'})[1]['state'], 'paused')
        m = self.call('POST', '/api/match', {'action': 'set', 'robot': 'blue_opponent',
                                             'field': 'hp', 'value': '0'})[1]
        self.assertEqual(m['robots'][1]['alive'], {'value': False, 'source': 'manual'})
        self.assertEqual(self.call('POST', '/api/match', {'action': 'set', 'robot': 'red_sentry',
                                                          'field': 'hp', 'value': '-5'})[0], 409)
        cli = self.arc('match', 'status')                       # the CLI sees the same state
        self.assertIn('match paused', cli.stdout)
        self.assertIn('PLACEHOLDER', cli.stdout)
        self.assertIn('hp 0 (manual)', cli.stdout)
        self.assertEqual(self.call('POST', '/api/match', {'action': 'reset'})[1]['state'], 'idle')
        marks = [b['text'] for b in self.call('GET', '/api/run?id=last')[1]['bookmarks']]
        self.assertIn('match start', marks)
        self.assertIn('match reset', marks)

    @staticmethod
    def _draft(hp=40, action='retreat_home', name='Low'):
        return {'boxes': [{'name': name, 'action': action, 'conditions': [
            {'subject': 'self', 'stat': 'hp', 'op': 'lt', 'value': hp}]}], 'default': 'patrol', 'default_name': 'Default'}

    def _rule_files(self):
        run = self.call('GET', '/api/run?id=last')[1]
        return sorted(os.listdir(os.path.join(run['dir'], 'rules')))

    def test_rule_boxes_without_a_running_robot(self):
        self.launch()
        data = self.call('GET', '/api/behavior/rules')[1]
        self.assertFalse(data['available'])
        self.assertEqual(data['reason'], 'no simulation is running')
        self.assertEqual(data['options']['stats'][0]['value'], 'hp')      # the page can still draw its controls
        self.assertEqual(self.call('GET', '/api/behavior/history')[1], {'versions': []})
        self.assertEqual(self.call('POST', '/api/behavior/apply', {'rules': self._draft(), 'base_revision': 0})[0], 409)

    def test_rule_box_check_export_and_import_need_no_robot(self):
        self.launch()
        status, result = self.call('POST', '/api/behavior/check', {'rules': self._draft()})
        self.assertEqual(status, 200)
        self.assertTrue(result['ok'])
        self.assertIn('<CompareStat', result['xml'])
        self.assertEqual(self.call('POST', '/api/behavior/check', {'rules': self._draft(hp=401)})[1]['errors'][0]['message'],
                         'hp value must be from 0 to 400')
        self.assertEqual(self.call('POST', '/api/behavior/check', {'rules': 'nope'})[0], 400)
        self.assertEqual(self.call('POST', '/api/behavior/check', [1])[0], 400)
        self.assertEqual(self.call('POST', '/api/behavior/nope', {})[0], 404)
        status, exported = self.call('POST', '/api/behavior/export', {'rules': self._draft()})
        self.assertEqual((status, exported['xml']), (200, result['xml']))
        self.assertEqual(self.call('POST', '/api/behavior/export', {'rules': self._draft(hp=401)})[0], 422)
        status, imported = self.call('POST', '/api/behavior/import', {'xml': result['xml']})
        self.assertEqual((status, imported['rules']), (200, self._draft()))
        self.assertTrue(imported['check']['ok'])
        status, bad = self.call('POST', '/api/behavior/import', {'xml': '<root>'})
        self.assertEqual(status, 422)
        self.assertIn('not valid XML', bad['error'])
        self.assertEqual(self.call('POST', '/api/behavior/import', {'xml': 5})[0], 400)

    def test_save_as_default_writes_only_the_default_file(self):
        path = os.path.join(self.state, 'saved_rules.xml')
        self.launch({'ARC_SENTRY_RULES_FILE': path})
        self.assertEqual(self.call('POST', '/api/behavior/save-default', {'rules': self._draft(hp=401)})[0], 422)
        self.assertFalse(os.path.exists(path))
        status, reply = self.call('POST', '/api/behavior/save-default', {'rules': self._draft()})
        self.assertEqual(status, 200)
        self.assertIn('next run', reply['message'])
        with open(path, encoding='utf-8') as handle:
            self.assertIn('name="Low"', handle.read())
        self.assertEqual(os.listdir(self.state).count('saved_rules.xml'), 1)
        self.assertFalse([n for n in os.listdir(self.state) if n.startswith('.sentry_rules.')])

    def test_apply_conflict_history_and_revert(self):
        bridge = StandInBridge(int(self.env['ARC_BRIDGE_PORT']))
        try:
            self._ready('sentry_vs_opponent.yaml', view='visual')
            live = self.call('GET', '/api/behavior/rules')[1]
            self.assertTrue(live['available'])
            self.assertEqual((live['revision'], live['source'], live['xml']), (0, 'file', StandInBridge.RULES))
            self.assertEqual(live['rules']['default'], 'patrol')
            self.assertTrue(live['check']['ok'])

            # A draft with an error never reaches the robot.
            status, refused = self.call('POST', '/api/behavior/apply', {'rules': self._draft(hp=401), 'base_revision': 0})
            self.assertEqual(status, 422)
            self.assertEqual(refused['check']['errors'][0]['box'], 0)
            self.assertEqual(bridge.rule_posts, [])
            for bad in ({'rules': self._draft()}, {'rules': self._draft(), 'base_revision': True},
                        {'rules': self._draft(), 'base_revision': -1}):
                self.assertEqual(self.call('POST', '/api/behavior/apply', bad)[0], 400)

            status, applied = self.call('POST', '/api/behavior/apply', {'rules': self._draft(), 'base_revision': 0})
            self.assertEqual((status, applied['changed'], applied['revision']), (200, True, 1))
            self.assertEqual(bridge.rule_posts[-1]['base_revision'], 0)
            self.assertEqual(bridge.rules['source'], 'live')
            # The starting rules are saved too, so the first change can be undone.
            files = self._rule_files()
            self.assertEqual(len(files), 2)
            self.assertRegex(files[0], r'^\d{8}-\d{6}-\d{3}-r0-start\.xml$')
            self.assertRegex(files[1], r'^\d{8}-\d{6}-\d{3}-r1-apply\.xml$')
            versions = self.call('GET', '/api/behavior/history')[1]['versions']
            self.assertEqual([(v['revision'], v['kind']) for v in versions], [(1, 'apply'), (0, 'start')])
            self.assertRegex(versions[0]['time'], r'^\d{4}-\d\d-\d\d \d\d:\d\d:\d\d$')
            marks = [b['text'] for b in self.call('GET', '/api/run?id=last')[1]['bookmarks']]
            self.assertIn('behavior rules: apply revision 1', marks)

            # Sending what is already live changes nothing and adds no version.
            status, same = self.call('POST', '/api/behavior/apply', {'rules': self._draft(), 'base_revision': 1})
            self.assertEqual((status, same['changed'], same['revision']), (200, False, 1))
            self.assertEqual(len(self._rule_files()), 2)

            # Someone else applied first: this draft is stale.
            status, stale = self.call('POST', '/api/behavior/apply', {'rules': self._draft(hp=30), 'base_revision': 0})
            self.assertEqual(status, 409)
            self.assertEqual(stale['error'], 'rules changed, reload')
            self.assertTrue(stale['stale'])
            self.assertEqual(len(self._rule_files()), 2)

            # The robot's own refusal is not mistaken for a conflict.
            status, refused = self.call('POST', '/api/behavior/apply', {
                'rules': self._draft(name='the robot refuses this'), 'base_revision': 1})
            self.assertEqual(status, 422)
            self.assertEqual(refused['error'], 'the robot refused this')
            self.assertNotIn('stale', refused)
            self.assertEqual(len(self._rule_files()), 2)

            # Revert sends the saved text and is itself a version.
            start = versions[-1]['id']
            status, reverted = self.call('POST', '/api/behavior/revert', {'id': start, 'base_revision': 1})
            self.assertEqual((status, reverted['changed'], reverted['revision']), (200, True, 2))
            self.assertEqual(bridge.rules['xml'], StandInBridge.RULES)
            self.assertEqual(self.call('GET', '/api/behavior/history')[1]['versions'][0]['kind'], 'revert')
            status, stale = self.call('POST', '/api/behavior/revert', {'id': start, 'base_revision': 1})
            self.assertEqual(status, 200)                     # identical to the live text, so not stale
            self.assertFalse(stale['changed'])

            self.assertEqual(self.call('POST', '/api/behavior/revert', {'id': '../../etc/passwd', 'base_revision': 2})[0], 409)
            self.assertEqual(self.call('POST', '/api/behavior/revert',
                                       {'id': '20200101-000000-000-r9-apply.xml', 'base_revision': 2})[0], 409)
            status, exported = self.call('POST', '/api/behavior/export', {})
            self.assertEqual((status, exported['xml']), (200, StandInBridge.RULES))
        finally:
            bridge.close()

    def test_apply_answers_the_live_source_before_behavior_state_catches_up(self):
        bridge = StandInBridge(int(self.env['ARC_BRIDGE_PORT']))
        try:
            self._ready('sentry_vs_opponent.yaml', view='visual')
            bridge.lagging.update(bridge.rules)       # /behavior/state still says revision 0, file
            status, applied = self.call('POST', '/api/behavior/apply', {'rules': self._draft(), 'base_revision': 0})
            self.assertEqual((status, applied['changed'], applied['revision'], applied['source']), (200, True, 1, 'live'))
            live = self.call('GET', '/api/behavior/rules')[1]
            self.assertEqual((live['revision'], live['source']), (0, 'file'))    # what the page must not keep showing
            # The page takes both from the answer, after its reload of the lagging rules.
            page = self.call('GET', '/')[1]
            sent = page[page.index('async function rulesSent'):page.index('function rulesFailed')]
            self.assertLess(sent.index('await loadRules(true)'), sent.index('rulesLive.source = result.source'))
            self.assertIn('rulesLive.revision = result.revision', sent)
        finally:
            bridge.close()

    def test_rules_the_boxes_cannot_show_are_still_reported(self):
        bridge = StandInBridge(int(self.env['ARC_BRIDGE_PORT']))
        bridge.rules['xml'] = '<!DOCTYPE root>' + StandInBridge.RULES
        try:
            self._ready('sentry_vs_opponent.yaml', view='visual')
            live = self.call('GET', '/api/behavior/rules')[1]
            self.assertTrue(live['available'])
            self.assertIsNone(live['rules'])
            self.assertIn('document type', live['parse_error'])
        finally:
            bridge.close()

    def test_match_panel_takes_real_hp(self):
        self._ready()
        m = self.call('GET', '/api/match')[1]
        self.assertEqual(m['hp_max'], 400)
        self.call('POST', '/api/match', {'action': 'start'})
        ok = self.call('POST', '/api/match', {'action': 'set', 'robot': 'red_sentry', 'field': 'hp', 'value': '400'})
        self.assertEqual(ok[0], 200)
        self.assertEqual(ok[1]['robots'][0]['hp'], {'value': 400, 'source': 'manual'})
        status, refused = self.call('POST', '/api/match', {'action': 'set', 'robot': 'red_sentry', 'field': 'hp',
                                                          'value': '401'})
        self.assertEqual((status, refused['error']), (409, 'HP must be a whole number from 0 to 400'))

    def test_importing_rules_from_the_old_hp_scale_warns(self):
        self.launch()
        old = ('<!-- CompareStat: subject self; stat hp (0-100), heat, or ammo -->'
               '<root main_tree_to_execute="Rules"><BehaviorTree ID="Rules"><WhileDoElse name="Low">'
               '<CompareStat subject="self" stat="hp" op="lt" value="63"/><Decide name="Low" action="retreat_home"/>'
               '<Decide name="Default" action="patrol"/></WhileDoElse></BehaviorTree></root>')
        status, imported = self.call('POST', '/api/behavior/import', {'xml': old})
        self.assertEqual(status, 200)
        self.assertIn('multiply them by 4', imported['scale_warning'])
        self.assertEqual(imported['rules']['boxes'][0]['conditions'][0]['value'], 63)
        new = self.call('POST', '/api/behavior/check', {'rules': imported['rules']})[1]['xml']
        self.assertIsNone(self.call('POST', '/api/behavior/import', {'xml': new})[1]['scale_warning'])

    def test_page_has_the_operator_panels(self):
        self.launch()
        page = self.call('GET', '/')[1]
        dev_only = _dev_only_ids(page)
        for element in ('map', 'pov', 'match-start', 'match-pause', 'match-reset'):
            self.assertIn(f'id="{element}"', page)
            self.assertNotIn(element, dev_only)                 # operator mode shows them
        self.assertNotIn('truth-estimate', page)
        self.assertNotIn('parity-table', page)
        self.assertIn('<summary>Reset & record</summary>', page)
        self.assertIn('<summary>Debug</summary>', page)
        self.assertIn('<summary>Log</summary>', page)
        self.assertIn('manual values · no referee', page)

    def test_page_has_the_rule_boxes(self):
        self.launch()
        page = self.call('GET', '/')[1]
        dev_only = _dev_only_ids(page)
        for element in ('rules-card', 'rules-boxes', 'rules-otherwise', 'rules-status'):
            self.assertIn(f'id="{element}"', page)
            self.assertNotIn(element, dev_only)                 # operator mode shows the boxes
        for element in ('rules-add', 'rules-apply', 'rules-discard', 'rules-dirty', 'rules-export', 'rules-import',
                        'rules-save-default', 'rules-history', 'rules-warnings', 'rules-notes', 'rules-reload'):
            self.assertIn(element, dev_only)                    # editing is developer only
        self.assertIn('The current goal restarts only if the chosen action changes.', page)
        self.assertIn('unapplied changes', page)

    def test_a_failed_start_is_explained(self):
        with open(os.path.join(self.state, 'fail_gate'), 'w') as handle:
            handle.write('/odin1/cloud_raw sensor_msgs')
        self.launch()
        self.call('POST', '/api/start', {'scenario': 'sentry_solo.yaml', 'view': 'headless'})
        s = self.wait_job('start')
        self.assertEqual(s['job']['rc'], 1)
        self.assertIn('gate lidar failed', s['start_error'])
        self.assertEqual(s['lights']['backend'], 'fail')
        self.assertEqual(s['lights']['sensors'], 'fail')
        self.assertFalse(s['active'])
        self.assertFalse(os.path.exists(os.path.join(self.state, 'running')))

    def test_quitting_the_launcher_stops_what_it_started(self):
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            with self.subTest(signal=sig.name):
                self.launch()
                self.call('POST', '/api/start', {'scenario': 'sentry_solo.yaml', 'view': 'headless'})
                self.assertEqual(self.wait_job('start')['job']['rc'], 0, self.log())
                self.assertTrue(os.path.exists(os.path.join(self.state, 'running')))
                self.proc.send_signal(sig)
                out = self.proc.communicate(timeout=120)[0]
                self.assertIn('Launcher closed.', out)
                self.assertFalse(os.path.exists(os.path.join(self.state, 'running')), out)
                self.assertEqual(self.run_json()['state'], 'stopped')

    def test_quitting_during_a_start_stops_it(self):
        with open(os.path.join(self.state, 'hang_gate'), 'w') as handle:
            handle.write('/robot/odometry nav_msgs')
        self.launch()
        self.call('POST', '/api/start', {'scenario': 'sentry_solo.yaml', 'view': 'headless'})
        deadline = time.time() + 60
        while not os.path.exists(os.path.join(self.state, 'running')) and time.time() < deadline:
            time.sleep(0.2)
        self.assertTrue(self.status()['job']['running'])
        self.proc.send_signal(signal.SIGINT)
        out = self.proc.communicate(timeout=120)[0]
        self.assertIn('Interrupting the start in progress', out)
        self.assertFalse(os.path.exists(os.path.join(self.state, 'running')), out)
        self.assertEqual(self.run_json()['state'], 'stopped')

    def test_controller_runs_in_the_launchers_terminal(self):
        """After a successful Start the controller (./arc control) takes the
        terminal ./arc was typed in; when it closes, Enter opens it again."""
        import pty
        import select
        master, slave = pty.openpty()
        self.proc = subprocess.Popen([ARC, 'launcher', '--no-browser', '--port', '0'],
                                     env=self.env, stdin=slave, stdout=slave, stderr=slave,
                                     text=True)
        os.close(slave)
        out = ''

        def read_until(text, timeout=60):
            nonlocal out
            deadline = time.time() + timeout
            while text not in out and time.time() < deadline:
                if select.select([master], [], [], 0.2)[0]:
                    try:
                        out += os.read(master, 4096).decode(errors='replace')
                    except OSError:
                        break
            self.assertIn(text, out)

        try:
            read_until('ArcSim launcher: ')
            read_until('#t=')
            read_until('\n')
            url = out.split('ArcSim launcher: ', 1)[1].split()[0]
            self.port = int(url.split(':')[2].split('/')[0])
            self.token = url.split('#t=')[1]
            self.assertTrue(self.status()['interactive'])
            self.call('POST', '/api/start', {'scenario': 'check_opponent_spin.yaml', 'view': 'headless'})
            self.assertEqual(self.wait_job('start')['job']['rc'], 0, self.log())
            read_until('Controller: this terminal now drives the simulation')
            read_until('Press Enter to open it again')     # the stand-in controller exits at once
            controller = os.path.join(self.state, 'controller')
            with open(controller) as handle:
                self.assertIn('autoaim_control.py', handle.read())
            self.assertEqual(self.status()['lights']['controller'], 'idle')
            os.write(master, b'\n')
            deadline = time.time() + 30
            while time.time() < deadline:
                with open(controller) as handle:
                    if len(handle.read().splitlines()) >= 2:
                        break
                time.sleep(0.2)
            with open(controller) as handle:
                self.assertEqual(len(handle.read().splitlines()), 2)
            self.proc.send_signal(signal.SIGINT)
            self.proc.wait(timeout=120)
            self.assertFalse(os.path.exists(os.path.join(self.state, 'running')))
        finally:
            os.close(master)

    def test_leaves_a_run_it_did_not_start(self):
        up = self.arc('up', os.path.join(paths.SCENARIOS_DIR, 'sentry_solo.yaml'), '--headless',
                      '--detach')
        self.assertEqual(up.returncode, 0, up.stdout)
        self.launch()
        s = self.status()
        self.assertTrue(s['active'])
        self.assertFalse(s['owned'])
        self.proc.send_signal(signal.SIGINT)
        out = self.proc.communicate(timeout=60)[0]
        self.assertIn('was not started from this launcher', out)
        self.assertTrue(os.path.exists(os.path.join(self.state, 'running')))


if __name__ == '__main__':
    import unittest
    unittest.main()


class TelemetryHotPath(unittest.TestCase):
    def test_job_finishes_after_ownership_callback(self):
        import threading
        from arc_sim.launcher import Job
        entered, release = threading.Event(), threading.Event()
        def after(job):
            entered.set()
            release.wait(5)
        job = Job('test', [shutil.which('true')], lambda line: None, after)
        try:
            self.assertTrue(entered.wait(5))
            self.assertTrue(job.running())
        finally:
            release.set()
            job.thread.join(5)
        self.assertFalse(job.running())

    def test_state_read_waits_for_writer(self):
        import fcntl
        import tempfile
        import threading
        from arc_sim import runs
        with tempfile.TemporaryDirectory() as directory:
            runs.write(directory, state='ready')
            with open(os.path.join(directory, 'run.json'), 'r+') as handle:
                fcntl.flock(handle, fcntl.LOCK_EX)
                handle.truncate(0)
                result = []
                reader = threading.Thread(target=lambda: result.append(runs.read(directory)))
                reader.start()
                reader.join(.05)
                self.assertTrue(reader.is_alive())
                handle.write('{"state":"stopped"}')
                handle.flush()
            reader.join(5)
            self.assertEqual(result, [{'state': 'stopped'}])

    def test_stopped_dashboard_does_not_poll_docker(self):
        from unittest.mock import patch
        from arc_sim.launcher import Launcher
        state = {'backend': 'gazebo', 'state': 'stopped'}
        with patch('arc_sim.cli.runs.current', return_value='/tmp/test-run'), \
             patch('arc_sim.cli.runs.read', return_value=state), \
             patch('arc_sim.launcher.threading.Thread', side_effect=AssertionError('Background probe')):
            launcher = Launcher()
            self.assertFalse(launcher.status()['active'])
            self.assertFalse(launcher.status()['active'])

    def test_failed_stop_never_marks_run_stopped(self):
        from unittest.mock import patch
        from arc_sim import cli
        from arc_sim.backends import gazebo
        for running in (True, None):
            with self.subTest(running=running), \
                 patch.object(cli.docker, 'refresh_access'), \
                 patch.object(cli.docker, 'command', return_value=['docker']), \
                 patch.object(cli, '_running', return_value=running), \
                 patch.object(cli.runs, 'read', return_value={}), \
                 patch.object(cli.runs, 'write') as write, \
                 patch.object(cli.subprocess, 'run', return_value=subprocess.CompletedProcess(
                     [], 1, '', 'stop failed')):
                with self.assertRaisesRegex(cli.Abort, 'shutdown is not confirmed'):
                    cli._stop(gazebo, '/unused')
                write.assert_not_called()

    def test_bridge_proxy_does_not_probe_docker(self):
        from unittest.mock import patch
        from arc_sim.launcher import Launcher
        state = {'backend': 'gazebo', 'state': 'ready', 'bridge': {'ok': False}}
        with patch('arc_sim.cli.runs.current', return_value='/tmp/test-run'), \
             patch('arc_sim.cli.runs.read', return_value=state), \
             patch('arc_sim.cli.docker.needs_sudo', side_effect=AssertionError('Docker probe')):
            response, reason = Launcher()._bridge('/state')
            self.assertIsNone(response)
            self.assertIn('bridge is not running', reason)
