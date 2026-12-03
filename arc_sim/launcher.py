"""`./arc` with no command: the ArcSim dashboard.

A small local web server and one page (launcher.html). The page lists the
scenarios in scenarios/, starts, stops and checks them, shows status and
metrics, and opens Gazebo or RViz on request. It never launches anything
itself. Every action runs the same `./arc` commands developers and CI use, as
child processes, so launch behaviour exists once:

    Start         ./arc up <scenario> --detach [--headless]   (Visual / Interactive, or
                  Headless / Testing: chosen in the page, never part of a scenario)
    Stop          ./arc down
    Run Checks    ./arc check --live-only <active scenario>
    Open Gazebo   ./arc view gazebo        Open RViz   ./arc view rviz
    Reset         ./arc reset target|robots|scenario  (Reset Metrics: this page's counters)
    Recording     ./arc record start|stop, ./arc mark TEXT
    Runs          arc_sim.runsummary (the same as ./arc runs)
    Live view     the dashboard bridge in the container (simulation/arc_dashboard), proxied
                  here as /api/live/state and /api/live/camera.jpg; the static scene
                  (/api/scene) comes from the arena files on this machine
    Game state    arc_sim.match: a placeholder state machine, rules/arc2026.yaml
    Parity        ./arc parity [--drive] (arc_sim/parity.py), saved with the run
    Controller    browser WASD/gamepad through the ROS bridge, or ./arc control in this terminal

Metrics come from arc_sim.metrics (the run's aim CSV and node summary lines),
the key reference from the controller's own source. No Foxglove, no account,
no network: the page and its files are served from this repository.

The page reads status from the same code as `./arc status --json` and from the
run record those commands write. Scenarios come from the YAML files through
arc_sim.scenario, so the page holds no copy of them.

Lifetime: Ctrl+C here, SIGTERM or SIGHUP (the terminal closed) stops the
controller, interrupts a start in progress, and stops any simulation this
launcher started. Closing the browser tab changes nothing.

Safety: the server listens on 127.0.0.1 only. Every API request must carry the
random token from the address ./arc opened (header X-Arc-Token), and a local
Host header, so no other web page or local process can drive it.
"""
import http.server
import json
import os
import re
import secrets
import select
import signal
import subprocess
import sys
import tempfile
import threading
import time
import urllib.parse
import webbrowser

from . import behavior_rules, cli, docker, hostgpu, match, metrics, paths, runs, runsummary, scenario as scenario_mod
from .backends import get as get_backend

ARC = os.path.join(paths.REPO_ROOT, 'arc')
WEB_DIR = os.path.dirname(os.path.abspath(__file__))
PAGE = os.path.join(WEB_DIR, 'launcher.html')
LOG_LIMIT = 4000
# Overridable so tests can substitute a stand-in, like docker.DOCKER.
XDG_OPEN = os.environ.get('ARC_XDG_OPEN_BIN') or ('open' if sys.platform == 'darwin' else 'xdg-open')
TIMELINE_POINTS = 600
# "Save as default" writes the file the next run loads. Overridable so tests leave it alone.
DEFAULT_RULES_FILE = os.environ.get('ARC_SENTRY_RULES_FILE') or os.path.join(
    paths.REPO_ROOT, 'simulation', 'sentry_sim', 'behavior_trees', 'sentry_rules.xml')
RULES_VERSION = re.compile(r'(\d{8})-(\d{6})-\d{3}-r(\d+)-(start|apply|revert)\.xml')
# The team logo is optional: drop logo.svg or logo.png in arc_sim/assets/ and the page shows it.
ASSETS_DIR = os.path.join(WEB_DIR, 'assets')
ASSETS = {'/assets/logo.svg': 'image/svg+xml', '/assets/logo.png': 'image/png'}
WEB_ASSETS = {**ASSETS, '/assets/typec-ultraviolet.png': 'image/png'}
# The page works offline: it may load only itself, its own API and those assets.
PAGE_POLICY = ("default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; "
               "img-src 'self' blob: data:; connect-src 'self'; base-uri 'none'; form-action 'none'")


def _string_constant(path, name):
    import ast
    with open(path, encoding='utf-8') as handle:
        for node in ast.parse(handle.read()).body:
            if isinstance(node, ast.Assign) and any(
                    isinstance(t, ast.Name) and t.id == name for t in node.targets):
                return ast.literal_eval(node.value)
    return None


def _floor_markings(world_path):
    """Visual-only floor decals (zone_*) of an arc_arena-style world: where they are, and their colour."""
    import xml.etree.ElementTree as ET
    out = []
    for visual in ET.parse(world_path).getroot().iter('visual'):
        name = visual.get('name', '')
        size = visual.findtext('geometry/box/size')
        if not name.startswith('zone') or size is None:
            continue
        x, y, _, _, _, yaw = (float(v) for v in visual.findtext('pose', '0 0 0 0 0 0').split())
        sx, sy, _ = (float(v) for v in size.split())
        r, g, b = (float(v) for v in (visual.findtext('material/diffuse') or '0.5 0.5 0.5 1').split()[:3])
        out.append({'name': name[:-2] if name.endswith('_v') else name, 'x': x, 'y': y, 'yaw': yaw,
                    'length': sx, 'width': sy,
                    'color': f'rgb({round(r * 255)}, {round(g * 255)}, {round(b * 255)})'})
    return out


def _map_bounds(geometry, margin=0.1):
    """The map's extent: every structural box's footprint, rounded out to 0.1 m, plus `margin`."""
    import math
    xs, ys = [], []
    for b in geometry:
        if b.name == 'floor':
            continue
        c, s = math.cos(b.rpy[2]), math.sin(b.rpy[2])
        for dx in (-b.size[0] / 2, b.size[0] / 2):
            for dy in (-b.size[1] / 2, b.size[1] / 2):
                xs.append(b.pos[0] + c * dx - s * dy)
                ys.append(b.pos[1] + s * dx + c * dy)
    out = lambda v: math.ceil(round(v * 10, 6)) / 10 + margin   # noqa: E731
    return {'xmin': -out(-min(xs)), 'xmax': out(max(xs)), 'ymin': -out(-min(ys)), 'ymax': out(max(ys))}


def scene(world_name='arc_2026_3v3'):
    """The tactical map's static content, from the files Gazebo itself loads:
    the arena's structural boxes (arc_arena.sdf through field_geometry), the
    named spawns and the capture point (scenarios/worlds.yaml), the Sentry's
    footprint (sentry_dims.xacro) and the opponent's (robot_model.py).

    Other arc_arena-style worlds (one static model of boxes, such as
    arc_sentry_tournament.sdf) are read the same way from their own file, and
    also give the map its extent and the floor markings to draw. arc_arena and
    test_arena keep the page's fixed 12 x 8 m frame."""
    from .sources import field_geometry, sentry_dims
    world = scenario_mod.worlds()[world_name]
    extra = {}
    if world_name == 'test_arena':
        import math
        import xml.etree.ElementTree as ET
        source = os.path.join(paths.SIMULATION_DIR, 'sentry_sim', 'worlds', 'test_arena.sdf')
        geometry = []
        def pose(element):
            return [float(v) for v in element.findtext('pose', '0 0 0 0 0 0').split()]
        for model in ET.parse(source).getroot().findall('./world/model'):
            m = pose(model)
            for link in model.findall('link'):
                l = pose(link)
                for c in link.findall('collision'):
                    p = pose(c)
                    size = c.findtext('geometry/box/size')
                    cylinder = c.find('geometry/cylinder')
                    if size:
                        dims = tuple(map(float, size.split()))
                    elif cylinder is not None:
                        diameter = 2 * float(cylinder.findtext('radius'))
                        dims = (diameter, diameter, float(cylinder.findtext('length')))
                    else:
                        continue  # floor plane has no top-down obstacle footprint
                    x, y = l[0] + p[0], l[1] + p[1]
                    geometry.append(field_geometry.Box(model.get('name') + '/' + c.get('name'),
                        (m[0] + math.cos(m[5])*x - math.sin(m[5])*y,
                         m[1] + math.sin(m[5])*x + math.cos(m[5])*y, m[2]+l[2]+p[2]),
                        (m[3]+l[3]+p[3], m[4]+l[4]+p[4], m[5]+l[5]+p[5]), dims))
    elif world.get('gazebo_world', 'arc_arena') == 'arc_arena':
        geometry = field_geometry.structural_boxes()
    else:
        source = os.path.join(paths.SIMULATION_DIR, 'sentry_sim', 'worlds', world['gazebo_world'] + '.sdf')
        geometry = field_geometry.structural_boxes(source)
        extra = {'bounds': _map_bounds(geometry), 'markings': _floor_markings(source)}
    boxes = []
    for b in geometry:
        if b.name == 'floor':
            continue
        length = b.size[0] * abs(__import__('math').cos(b.rpy[1])) if b.is_rotated else b.size[0]
        boxes.append({'name': b.name, 'x': b.pos[0], 'y': b.pos[1], 'top': b.pos[2] + b.size[2] / 2,
                      'length': round(length, 4), 'width': b.size[1], 'yaw': b.rpy[2],
                      'kind': 'ramp' if b.name.startswith('ramp') else
                              'perimeter' if b.name.startswith('perim') else 'obstacle'})
    dims = sentry_dims.load()
    robot_model = os.path.join(paths.SIMULATION_DIR, 'sentry_autoaim_sim', 'sentry_autoaim_sim',
                               'robot_model.py')
    opponent_box = _string_constant(robot_model, 'COLLISION_BOX')
    return {
        'frame': world['gazebo_world'] + '.sdf world frame, metres',
        'boxes': boxes,
        'zones': [{'name': name, 'x': p['x'], 'y': p['y'], 'yaw': p['yaw']}
                  for name, p in world['spawns'].items()],
        'robots': {'sentry': {'length': dims['armor_len'], 'width': dims['armor_wid']},
                   'opponent_4plate': {'length': opponent_box[0], 'width': opponent_box[1],
                                       'plate_width': 0.135}},
        **extra,
    }
def provides(loaded, backend, run):
    """What a run gives the dashboard to show, from the scenario as it was started
    (control mode applied). The page lays its panels out from this, so it holds
    no scenario names. The same facts the bridge is started with (cli._start_bridge)."""
    robot = backend.sentry(loaded)
    nav = bool(robot['stack']['nav'])
    camera = bool(robot['sensors']['operator_camera'])
    return {'camera': camera and not (nav and run.get('autonomy_profile') == 'practice'),
            'camera_in_scenario': camera,
            'referee': bool(loaded['referee']['enabled']),
            'opponent': backend.opponent(loaded) is not None,
            'nav': nav,
            'shooter': bool(robot.get('shooter')),
            'autoaim': bool(robot['stack']['autoaim'])}


# Which readiness gates (arc_sim/backends/gazebo.py gates()) each status light stands for.
LIGHTS = {'sensors': ('clock', 'odometry', 'lidar'), 'cv': ('detections', 'aim_solution'),
          'autoaim': ('gimbal',)}


def _say(text=''):
    """Print to the terminal; never fail when it has gone away (SIGHUP)."""
    try:
        print(text, flush=True)
    except OSError:
        pass


def list_scenarios():
    """Every scenario file in scenarios/, read through arc_sim.scenario."""
    out = []
    for name in sorted(os.listdir(paths.SCENARIOS_DIR)):
        if not name.endswith('.yaml') or name == 'worlds.yaml':
            continue
        path = os.path.join(paths.SCENARIOS_DIR, name)
        item = {'file': name, 'name': name[:-5], 'title': name[:-5], 'description': '',
                'category': None, 'runnable': False, 'problems': []}
        try:
            loaded = scenario_mod.load(path)
            backend = get_backend(loaded['backend'])
            problems = backend.capability_errors(loaded)
            robot = backend.sentry(loaded)
            default_mode = ('configured' if loaded['category'] == 'test' else
                            'nav' if robot['stack']['nav'] else
                            'aim' if robot['stack']['autoaim'] else 'manual')
            item.update(name=loaded['name'], title=loaded['title'], world=loaded['world'],
                        target_visibility=loaded['run']['target_visibility'],
                        description=loaded.get('description', ''),
                        category=loaded['category'], runnable=not problems, problems=problems,
                        control_modes=scenario_mod.control_modes(loaded),
                        default_control_mode=default_mode,
                        robots=[{'id': r['id'], 'type': r['type']} for r in loaded['robots']])
        except scenario_mod.ScenarioError as error:
            item['problems'] = error.problems
        out.append(item)
    # Practice first, then engineering tests; broken files last.
    order = {'practice': 0, 'test': 1, None: 2}
    return sorted(out, key=lambda i: (order[i['category']], i['title'].lower()))


class Job:
    """One ./arc child process. Own process group, same session: Ctrl+C in the
    terminal does not reach it directly, but a cached sudo login still does."""

    def __init__(self, kind, argv, log, after=None):
        self.kind, self.argv, self.log = kind, argv, log
        self.after = after
        self.finished = threading.Event()
        self.rc = None
        self.error = None
        self.started = time.time()
        self.process = subprocess.Popen(argv, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                                        stderr=subprocess.STDOUT, text=True, bufsize=1,
                                        preexec_fn=os.setpgrp)
        self.thread = threading.Thread(target=self._read, daemon=True)
        self.thread.start()

    def _read(self):
        for line in self.process.stdout:
            line = line.rstrip('\n')
            self.log(line)
            if line.startswith('ERROR:') and self.error is None:
                self.error = line[len('ERROR:'):].strip()
            elif self.error and line.startswith('  ') and len(self.error) < 2000:
                self.error += '\n' + line.strip()
        self.rc = self.process.wait()
        try:
            if self.after:
                self.after(self)
        except Exception as error:
            self.rc, self.error = 1, str(error)
            self.log('ERROR: ' + self.error)
        finally:
            self.finished.set()

    def running(self):
        return not self.finished.is_set()

    def interrupt(self, wait=90):
        """Ctrl+C for this job only: ./arc stops whatever it was starting."""
        if self.process.poll() is None:
            try:
                os.killpg(self.process.pid, signal.SIGINT)
            except (ProcessLookupError, PermissionError):   # EPERM: macOS, group already exited
                pass
            try:
                self.process.wait(timeout=wait)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(self.process.pid, signal.SIGKILL)
                except (ProcessLookupError, PermissionError):
                    pass
        self.thread.join(timeout=5)

    def summary(self):
        return {'kind': self.kind, 'running': self.running(), 'rc': self.rc,
                'error': self.error, 'started': self.started}


class Launcher:
    def __init__(self):
        self.token = secrets.token_urlsafe(18)
        self.lock = threading.Lock()
        self.log_lines = []
        self.log_base = 0          # index of log_lines[0] in the whole log
        self.job = None
        self.last_start = None     # the most recent Start job, for its error
        self.owned_runs = set()    # run ids this launcher started
        self.controller = None     # the ./arc control process, while it runs
        self.want_controller = threading.Event()
        self.shutting_down = False
        self.interactive = sys.stdin.isatty()
        self.metrics = metrics.RunMetrics()
        self._views = (0.0, None, {})     # (when, run id, {gazebo, rviz})
        self._health_lock = threading.Lock()
        # (time, run id, run state, container running). Keyed by state too: a probe
        # made while a run was starting must not answer for it once it is ready.
        self._health = (0.0, None, None, None)
        self._relay = (None, None)        # (run id, bridge_relay.Relay) when direct is refused
        self._rules_lock = threading.Lock()

    # ---- log ------------------------------------------------------------
    def log(self, line):
        with self.lock:
            self.log_lines.append(line)
            if len(self.log_lines) > LOG_LIMIT:
                drop = len(self.log_lines) - LOG_LIMIT
                del self.log_lines[:drop]
                self.log_base += drop

    def log_since(self, index):
        with self.lock:
            start = max(index - self.log_base, 0)
            return self.log_base + len(self.log_lines), self.log_lines[start:]

    # ---- actions --------------------------------------------------------
    def _busy(self):
        return self.job is not None and self.job.running()

    def _run_job(self, kind, argv, after=None):
        if self._busy():
            raise ActionError(f'{self.job.kind} is still running; wait for it to finish')
        shown = [os.path.relpath(a, paths.REPO_ROOT) if a.startswith(paths.REPO_ROOT) else a
                 for a in argv[1:]]
        self.log('$ ./arc ' + ' '.join(shown))
        job = Job(kind, argv, self.log, after)
        self.job = job
        return job

    def start(self, file, view='visual', source_mode='stable', controls_checkout='', demo=False,
              verify=False, control_mode=None, autonomy_profile='practice'):
        known = {s['file']: s for s in list_scenarios()}
        if file not in known:
            raise ActionError(f'unknown scenario {file!r}')
        if not known[file]['runnable']:
            raise ActionError(f'{file} cannot run yet: ' + '; '.join(known[file]['problems']))
        selected = None
        if control_mode:
            try:
                selected, _backend = cli._load_scenario(
                    os.path.join(paths.SCENARIOS_DIR, file), control_mode)
            except cli.Abort as error:
                raise ActionError(str(error))
        run = cli.status_data(deps=False, probe=False)['run']
        if run and run['state'] in ('starting', 'ready'):
            raise ActionError(f'a simulation is already running ({run["id"]}); stop it first')
        if view not in ('visual', 'headless'):
            raise ActionError(f'view must be visual or headless, not {view!r}')
        if source_mode not in ('stable', 'local'):
            raise ActionError('Choose Stable or Local Development')
        if verify and (source_mode != 'local' or file != 'jetson_autonomy.yaml'):
            raise ActionError('Local verification requires Local Development and the Jetson autonomy scenario')
        if autonomy_profile not in ('practice', 'validation'):
            raise ActionError('Unknown autonomy profile')
        argv = [ARC, 'up', os.path.join(paths.SCENARIOS_DIR, file), '--detach', '--source-mode', source_mode]
        if control_mode:
            argv += ['--control-mode', control_mode]
        selected_robot = (next((r for r in selected['robots'] if r['type'] == 'sentry'), None)
                          if selected else None)
        if selected_robot and selected_robot['stack']['nav']:
            argv += ['--autonomy-profile',
                     'validation' if verify else autonomy_profile]
        if source_mode == 'local':
            if not isinstance(controls_checkout, str) or not os.path.isabs(os.path.expanduser(controls_checkout)):
                raise ActionError('Choose an absolute Controls checkout path')
            argv += ['--controls-checkout', controls_checkout]
            if demo:
                argv += ['--dev-max-linear-speed', '0.1']
            if verify:
                argv += ['--verify-controls']
        if view == 'headless':
            argv.append('--headless')
        self.last_start = self._run_job('start', argv, self._started(runs.current(), 'up'))

    def _started(self, before, verb):
        """Callback for a job that starts a world: remember the run as ours,
        then hand the terminal to the controller."""
        def done(job):
            now = runs.current()
            if now and now != before:
                self.owned_runs.add(os.path.basename(now))
                self.metrics = metrics.RunMetrics()
            if job.rc == 0:
                state = runs.read(now) or {}
                loaded, backend = cli._load_scenario(state['scenario'], state.get('control_mode'))
                if state.get('state') == 'ready' and not backend.sentry(loaded)['stack']['nav']:
                    self.want_controller.set()
            elif job.error is None:
                job.error = f'./arc {verb} exited with code {job.rc}; see the log below'
        return done

    def _quick(self, argv, timeout=90):
        """A short ./arc command beside any job: its output goes to the log, its
        ERROR line becomes the page's error."""
        self.log('$ ./arc ' + ' '.join(argv))
        try:
            result = subprocess.run([ARC] + argv, stdin=subprocess.DEVNULL, capture_output=True,
                                    text=True, timeout=timeout, preexec_fn=os.setpgrp)
        except subprocess.TimeoutExpired:
            raise ActionError(f'./arc {" ".join(argv)} did not finish within {timeout} s')
        for line in (result.stdout + result.stderr).splitlines():
            self.log(line)
        if result.returncode != 0:
            errors = [l[len('ERROR:'):].strip() for l in result.stdout.splitlines()
                      if l.startswith('ERROR:')]
            raise ActionError(errors[0] if errors else f'./arc {argv[0]} failed')
        lines = result.stdout.strip().splitlines()
        return lines[-1] if lines else 'done'

    def reset(self, what):
        """Reset Scenario restarts the world (stop, then start the same scenario
        fresh); Reset Target and Reset Robots act on the running world; Reset
        Metrics restarts this page's counters. Never a Gazebo world reset."""
        if what == 'metrics':
            self.metrics.reset()
            run = cli.status_data(deps=False, probe=False)['run']
            if run:
                runsummary.add_bookmark(run['dir'], 'metrics reset')
            self.log('Metrics reset: aim figures count from now.')
            return 'metrics reset'
        if what not in ('target', 'robots', 'scenario'):
            raise ActionError(f'unknown reset {what!r}')
        if self._busy():
            raise ActionError(f'{self.job.kind} is still running; wait for it to finish')
        run = cli.status_data(deps=False, probe=False)['run']
        if not run or run['state'] != 'ready':
            raise ActionError('nothing to reset: no simulation is ready')
        if what != 'scenario':
            return self._quick(['reset', what])
        self.stop_controller()
        self.last_start = self._run_job('reset', [ARC, 'reset', 'scenario'],
                                        self._started(runs.current(), 'reset scenario'))
        return 'restarting'

    def record(self, action, with_cloud=False):
        if action not in ('start', 'stop'):
            raise ActionError(f'unknown record action {action!r}')
        argv = ['record', action] + (['--with-cloud'] if with_cloud and action == 'start' else [])
        return self._quick(argv, timeout=60)

    def bookmark(self, text):
        text = ' '.join(str(text).split())[:200]
        if not text:
            raise ActionError('a bookmark needs some text')
        return self._quick(['mark', text])

    # ---- runs -----------------------------------------------------------
    def _run_dir(self, run):
        names = {item['run'] for item in runsummary.list_runs(500)}
        if run in (None, '', 'last'):
            listed = runsummary.list_runs(1)
            if not listed:
                raise ActionError('no runs yet')
            run = listed[0]['run']
        if run not in names:
            raise ActionError(f'unknown run {run!r}')
        return os.path.join(paths.RUNS_DIR, run)

    def run_detail(self, run):
        """A saved run: its summary, its aim error over time (the CSV, thinned)
        and the end of its log. The "replay" this pass offers."""
        run_dir = self._run_dir(run)
        summary = runsummary.summarize(run_dir)
        rows = []
        import glob
        files = sorted(glob.glob(os.path.join(run_dir, 'autoaim', 'run_*.csv')),
                       key=os.path.getmtime)
        if files:
            rows = runsummary._aim_rows(files[-1])
        step = max(1, len(rows) // TIMELINE_POINTS)
        summary['timeline'] = [[round(t, 3), round(e, 4), h] for t, e, h in rows[::step]]
        summary['log_tail'] = metrics._tail_lines(os.path.join(run_dir, 'backend.log'),
                                                  64 * 1024)[-200:]
        return summary

    def open_folder(self, run):
        run_dir = self._run_dir(run)
        if not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')
                or hostgpu.host_kind() == 'macos'):
            raise ActionError(f'no desktop display here; the folder is {run_dir}')
        try:
            subprocess.Popen([XDG_OPEN, run_dir], stdin=subprocess.DEVNULL,
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                             start_new_session=True)
        except OSError as error:
            raise ActionError(f'could not open {run_dir}: {error}')
        return run_dir

    def stop(self):
        if self._busy() and self.job.kind in ('start', 'reset'):
            self.log('Interrupting the start ...')
            self.job.interrupt()
        self.stop_controller()
        self._run_job('stop', [ARC, 'down'])

    def check(self):
        run = cli.status_data(deps=False, probe=False)['run']
        if not run or run['state'] != 'ready':
            raise ActionError('start a simulation first; checks run against the running world')
        self._run_job('check', [ARC, 'check', '--live-only', run['scenario']])

    def open_view(self, which):
        """./arc view gazebo|rviz: a short command, so it runs beside any job."""
        if which not in ('gazebo', 'rviz'):
            raise ActionError(f'unknown view {which!r}')
        result = self._quick(['view', which])
        run = cli.status_data(deps=False, probe=False)['run']
        if run:
            views = dict(self._views[2]) if self._views[1] == run['id'] else {}
            views[which] = True
            self._views = (time.monotonic(), run['id'], views)
        return result

    # ---- live view and game state ------------------------------------------
    def _bridge(self, path, timeout=1.0, body=None):
        """(status, body, content type) from the dashboard bridge, or a reason.

        Directly on 127.0.0.1 when that reaches the container (Linux). When it is refused
        (Docker Desktop on WSL2), through bridge_relay for the rest of the run."""
        from . import bridge_relay
        from .backends import gazebo
        run = cli.status_data(deps=False, probe=False)['run']
        if not run or run['state'] != 'ready':
            return None, 'no simulation is running'
        bridge = (runs.read(run['dir']) or {}).get('bridge') or {}
        if not bridge.get('ok'):
            return None, ('the dashboard bridge is not running in this run'
                          + (f': {bridge["error"]}' if bridge.get('error') else
                             ' (started with --no-bridge, or before the bridge existed)'))
        relay_run, relay = self._relay
        try:
            if relay_run != run['id']:
                try:
                    return bridge_relay.fetch(gazebo.BRIDGE_PORT, path, body, timeout), None
                except OSError as error:
                    if not bridge_relay.refused(error):
                        raise
                if relay is not None:
                    relay.close()
                relay = bridge_relay.Relay(docker.command() + [
                    'exec', '-i', gazebo.CONTAINER, 'python3', '-u', bridge_relay.SCRIPT,
                    '--port', str(gazebo.BRIDGE_PORT)])
                self._relay = (run['id'], relay)
            return relay.request(path, body, timeout), None
        except OSError as error:
            return None, f'the dashboard bridge does not answer: {error}'

    def operator_action(self, body):
        kind = body.get('kind')
        if kind == 'keyboard':
            self._bridge('/control', body=dict(body, release=True))
            self.want_controller.set()
            return {'ok': True}
        if kind in ('gamepad', 'browser_keyboard'):
            self.want_controller.clear()
            self.stop_controller()
        if kind not in ('fire', 'gamepad', 'browser_keyboard', 'drive', 'release', 'goal', 'route', 'opponent', 'chassis'):
            raise ActionError('Unknown operator action')
        result, reason = self._bridge('/goal' if kind == 'goal' else '/route' if kind == 'route' else '/fire' if kind == 'fire'
            else '/opponent' if kind == 'opponent' else '/chassis' if kind == 'chassis' else '/control',
            body=dict(body, release=True) if kind == 'release' else body)
        if result is None:
            raise ActionError(reason)
        data = json.loads(result[1])
        if result[0] != 200:
            raise ActionError(data.get('error', 'Control request failed'))
        return data

    def live_state(self):
        result, reason = self._bridge('/state')
        if result is None or result[0] != 200:
            return {'available': False, 'reason': reason or f'bridge answered {result[0]}'}
        data = json.loads(result[1])
        data['available'] = True
        return data

    def live_camera(self):
        return self.live_camera_frame()[0]

    def live_camera_frame(self):
        """(JPEG bytes, the detection boxes of that frame as the bridge sent them, or None)."""
        result, reason = self._bridge('/camera.jpg', timeout=2.0)
        if result is None:
            raise ActionError(reason)
        if result[0] != 200:
            raise ActionError('no camera frame yet')
        return result[1], getattr(result, 'pov', None)

    def _match_run(self, need_active=True):
        run = cli.status_data(deps=False, probe=False)['run']
        if need_active and (not run or run['state'] not in ('starting', 'ready')):
            raise ActionError('start a simulation first: the game state belongs to a run')
        return run

    def match_status(self):
        run = cli.status_data(deps=False, probe=False)['run']
        loaded = None
        if run and run.get('scenario') and os.path.isfile(run['scenario']):
            loaded = scenario_mod.load(run['scenario'], run.get('control_mode'))
        active = bool(run and run['state'] in ('starting', 'ready'))
        data = dict(match.status(run['dir'] if active else None, loaded if active else None),
                    active=active)
        if active and loaded and loaded['referee']['enabled']:
            result, reason = self._bridge('/referee')
            received = json.loads(result[1]) if result and result[0] == 200 else {}
            game, robot = received.get('game') or {}, received.get('robot') or {}
            data.update(referee_ros=True, placeholder=False,
                active=bool(received.get('available')), state={0: 'idle', 4: 'running', 5: 'ended'}.get(
                    game.get('game_progress'), 'unavailable'), remaining_s=game.get('stage_remain_time'),
                elapsed_s=0, events=[],
                note=('HP, heat and phase use Controls ROS messages; ammo is an ArcSim adapter. '
                      'The behavior node, never the dashboard, selects goals.' if received.get('available') else
                      reason or received.get('reason', 'Referee source unavailable')))
            # One production RobotStatus represents our Sentry, never its opponent.
            data['robots'] = [r for r in data['robots'] if r['type'] == 'sentry'][:1]
            for entry in data['robots']:
                entry['max_hp'] = match.HP_MAX
                entry['team'] = ('blue' if robot['team_color'] else 'red') if robot else 'unknown'
                for field, key in (('hp', 'current_hp'), ('heat', 'shooter_heat')):
                    entry[field] = {'value': robot.get(key), 'source': 'ROS test input'}
                entry['ammo'] = {'value': received.get('ammo'), 'source': 'sim adapter'}
                entry['alive'] = {'value': robot.get('current_hp', 0) > 0, 'source': 'HP test value'}
            data['behavior'] = received.get('behavior')
        return data

    # ---- behavior rules ----------------------------------------------------
    def _rules_live(self):
        """(text, revision, source from the bridge, None) or (None, reason)."""
        result, reason = self._bridge('/rules', timeout=3.0)
        if result is None:
            return None, reason
        data = json.loads(result[1])
        if result[0] != 200:
            return None, data.get('error', 'the rules are not available')
        return data, None

    def behavior_rules(self):
        live, reason = self._rules_live()
        if live is None:
            return {'available': False, 'reason': reason, 'options': behavior_rules.OPTIONS}
        data = dict(live, available=True, options=behavior_rules.OPTIONS, rules=None, parse_error=None, check=None,
                    scale_warning=behavior_rules.scale_warning(live['xml']))
        try:
            data['rules'] = behavior_rules.parse(live['xml'])
        except behavior_rules.RulesError as error:
            data['parse_error'] = str(error)         # the robot took a file boxes cannot show
        else:
            data['check'] = behavior_rules.check(data['rules'])
        return data

    def behavior_history(self):
        run = cli.status_data(deps=False, probe=False)['run']
        directory = os.path.join(run['dir'], 'rules') if run else None
        if not directory or not os.path.isdir(directory):
            return {'versions': []}
        versions = []
        for name in sorted(os.listdir(directory), reverse=True):
            found = RULES_VERSION.fullmatch(name)
            if found:
                date, clock = found[1], found[2]
                versions.append({'id': name, 'revision': int(found[3]), 'kind': found[4],
                                 'time': f'{date[:4]}-{date[4:6]}-{date[6:]} {clock[:2]}:{clock[2:4]}:{clock[4:]}'})
        return {'versions': versions}

    def _rules_save(self, run, text, revision, kind):
        directory = os.path.join(run['dir'], 'rules')
        os.makedirs(directory, exist_ok=True)
        now = time.time()
        stamp = time.strftime('%Y%m%d-%H%M%S', time.localtime(now))
        path = os.path.join(directory, f'{stamp}-{int(now * 1000) % 1000:03d}-r{revision}-{kind}.xml')
        with open(path, 'w', encoding='utf-8') as handle:
            handle.write(text)

    def _rules_send(self, run, text, base, kind):
        """Give rules to the robot: (HTTP status, answer). Only what it took enters the history."""
        with self._rules_lock:
            live, reason = self._rules_live()
            if live is None:
                return 409, {'error': reason}
            result, reason = self._bridge('/rules', timeout=3.0, body={'xml': text, 'base_revision': base})
            if result is None:
                return 409, {'error': reason}
            reply = json.loads(result[1])
            if result[0] != 200:
                return 409, {'error': reply.get('error', 'the bridge refused the rules')}
            answer = reply.get('reason', '')
            if not reply.get('ok'):
                if answer.startswith('rules changed'):
                    return 409, {'error': 'rules changed, reload', 'stale': True, 'reason': answer}
                return 422, {'error': answer or 'the robot refused the rules'}
            applied = re.fullmatch(r'applied rules revision (\d+)', answer)
            if not applied:              # identical to what is running: nothing happened
                return 200, {'ok': True, 'changed': False, 'revision': live['revision'],
                             'source': live.get('source'), 'message': answer}
            revision = int(applied[1])
            if not self.behavior_history()['versions']:      # so the first change can be undone
                self._rules_save(run, live['xml'], live['revision'], 'start')
            self._rules_save(run, text, revision, kind)
            runsummary.add_bookmark(run['dir'], f'behavior rules: {kind} revision {revision}')
            # Stated here because the bridge's source and revision trail the apply until
            # the next /behavior/state.
            return 200, {'ok': True, 'changed': True, 'revision': revision, 'source': 'live', 'message': answer}

    @staticmethod
    def _rules_base(body):
        base = body.get('base_revision')
        if isinstance(base, bool) or not isinstance(base, int) or base < 0:
            raise behavior_rules.RulesError('Expected the revision these rules were based on')
        return base

    @staticmethod
    def _rules_checked(body):
        """(the check result, None) for a draft with no errors, or (None, the 422 answer)."""
        result = behavior_rules.check(behavior_rules.normalize(body.get('rules')))
        if result['ok']:
            return result, None
        return None, (422, {'error': result['errors'][0]['message'], 'check': result})

    def behavior_apply(self, body):
        run = self._match_run()
        base = self._rules_base(body)
        result, refused = self._rules_checked(body)
        return refused or self._rules_send(run, result['xml'], base, 'apply')

    def behavior_revert(self, body):
        run = self._match_run()
        base = self._rules_base(body)
        name = str(body.get('id', ''))
        if not RULES_VERSION.fullmatch(name):
            raise ActionError('unknown rules version')
        try:
            with open(os.path.join(run['dir'], 'rules', name), encoding='utf-8') as handle:
                text = handle.read()
        except OSError:
            raise ActionError('that rules version is not saved in this run') from None
        return self._rules_send(run, text, base, 'revert')

    def behavior_export(self, body):
        if body.get('rules') is None:
            live, reason = self._rules_live()
            if live is None:
                raise ActionError(reason)
            return 200, {'xml': live['xml'], 'filename': 'sentry_rules.xml'}
        result, refused = self._rules_checked(body)
        return refused or (200, {'xml': result['xml'], 'filename': 'sentry_rules.xml'})

    @staticmethod
    def behavior_import(body):
        text = body.get('xml')
        if not isinstance(text, str):
            raise behavior_rules.RulesError('Expected the rules text')
        try:
            parsed = behavior_rules.parse(text)
        except behavior_rules.RulesError as error:
            return 422, {'error': str(error)}
        return 200, {'rules': parsed, 'check': behavior_rules.check(parsed),
                     'scale_warning': behavior_rules.scale_warning(text)}

    def behavior_save_default(self, body):
        result, refused = self._rules_checked(body)
        if refused:
            return refused
        directory = os.path.dirname(DEFAULT_RULES_FILE)
        descriptor, temporary = tempfile.mkstemp(dir=directory, prefix='.sentry_rules.')
        try:
            with os.fdopen(descriptor, 'w', encoding='utf-8') as handle:
                handle.write(result['xml'])
            os.chmod(temporary, 0o644)
            os.replace(temporary, DEFAULT_RULES_FILE)
        except OSError as error:
            os.unlink(temporary)
            raise ActionError(f'could not save the default rules: {error}') from None
        return 200, {'ok': True, 'message': 'Saved as the default. The next run starts with these rules; '
                                            'the robot keeps its current ones until you Apply.'}

    def behavior_post(self, action, body):
        """(HTTP status, answer) for POST /api/behavior/<action>."""
        if not isinstance(body, dict):
            return 400, {'error': 'Expected a JSON object'}
        try:
            if action == 'check':
                return 200, behavior_rules.check(behavior_rules.normalize(body.get('rules')))
            handler = {'apply': self.behavior_apply, 'revert': self.behavior_revert,
                       'export': self.behavior_export, 'import': self.behavior_import,
                       'save-default': self.behavior_save_default}.get(action)
            return handler(body) if handler else (404, {'error': 'not found'})
        except behavior_rules.RulesError as error:
            return 400, {'error': str(error)}

    def match_action(self, body):
        run = self._match_run()
        current = self.match_status()
        if current.get('referee_ros'):
            if body.get('action') == 'set' and body.get('robot') not in [r['id'] for r in current['robots']]:
                raise ActionError('Referee input supports only this Sentry')
            result, reason = self._bridge('/referee', body=body)
            if result is None:
                raise ActionError(reason)
            reply = json.loads(result[1])
            if result[0] != 200:
                raise ActionError(reply.get('error', 'Referee command rejected'))
            runsummary.add_bookmark(run['dir'], f'referee test input submitted: {body}')
            return self.match_status()
        try:
            if body.get('action') == 'set':
                match.set_value(run['dir'], str(body.get('robot')), str(body.get('field')),
                                body.get('value'))
                runsummary.add_bookmark(run['dir'], f'match: {body.get("robot")} '
                                                    f'{body.get("field")} = {body.get("value")} (manual)')
            else:
                match.act(run['dir'], str(body.get('action')))
                runsummary.add_bookmark(run['dir'], f'match {body.get("action")}')
        except match.MatchError as error:
            raise ActionError(str(error))
        return self.match_status()

    def parity_data(self):
        """The current run's saved parity report, else the static matrix for its scenario."""
        from . import parity
        run = cli.status_data(deps=False, probe=False)['run']
        loaded = None
        if run and run.get('scenario') and os.path.isfile(run['scenario']):
            loaded = scenario_mod.load(run['scenario'], run.get('control_mode'))
            try:
                with open(os.path.join(run['dir'], 'parity.json'), encoding='utf-8') as handle:
                    return dict(json.load(handle), saved=True)
            except (OSError, ValueError):
                pass
        return dict(parity.report(loaded, {}, None, run['id'] if run else None), saved=False)

    def run_parity(self, drive):
        run = cli.status_data(deps=False, probe=False)['run']
        if not run or run['state'] != 'ready':
            raise ActionError('start a simulation first: parity checks run against the live world')
        self._run_job('parity', [ARC, 'parity'] + (['--drive'] if drive else []))

    def metrics_data(self):
        run = cli.status_data(deps=False, probe=False)['run']
        return {'run': run['id'] if run else None,
                'metrics': self.metrics.read(run['dir']) if run else {}}

    def keys(self, file=None, control_mode=None):
        """The controller's key help for a scenario file, or the active run's."""
        path = None
        if file:
            if file not in {s['file'] for s in list_scenarios()}:
                raise ActionError(f'unknown scenario {file!r}')
            path = os.path.join(paths.SCENARIOS_DIR, file)
        else:
            run = cli.status_data(deps=False, probe=False)['run']
            path = run['scenario'] if run else None
            control_mode = run.get('control_mode') if run else None
        if not path:
            return ''
        try:
            loaded = scenario_mod.load(path, control_mode)
        except scenario_mod.ScenarioError as error:
            raise ActionError(str(error))
        if get_backend(loaded['backend']).sentry(loaded)['stack']['nav']:
            return 'Select a goal on the tactical map in Practice controls.'
        return get_backend(loaded['backend']).controller_help(loaded)

    # ---- status ---------------------------------------------------------
    def _open_views(self, run, backend):
        """{gazebo, rviz}: which windows are open, asked of the container
        every few seconds."""
        stamp, run_id, views = self._views
        if run_id == run['id'] and time.monotonic() - stamp < 3.0:
            return views
        views = {'gazebo': False, 'rviz': False}
        try:
            result = subprocess.run(backend.exec_command(docker.command(),
                                                         backend.views_open_shell()),
                                    capture_output=True, text=True, timeout=10)
            for name in result.stdout.split():
                if name in views:
                    views[name] = True
        except (subprocess.SubprocessError, OSError):
            pass
        self._views = (time.monotonic(), run['id'], views)
        return views

    def _refresh_health(self, run):
        # One bounded background probe, never Docker on a camera/control HTTP request.
        try:
            data = cli.status_data(deps=False)
            current = data['run']
            if current and current['id'] == run['id']:
                if current['container_running'] and current['view'] != 'headless':
                    self._open_views(current, get_backend(current['backend']))
                self._health = (time.monotonic(), run['id'], run['state'],
                                current['container_running'])
        except (OSError, RuntimeError, subprocess.SubprocessError):
            self._health = (time.monotonic(), run['id'], run['state'], None)
        finally:
            self._health_lock.release()

    def status(self):
        # Snapshot completion before reading the run. A reset may finish during
        # this request; don't pair its completed job with the previous run.
        job = self.job
        job_summary = job.summary() if job else None
        data = cli.status_data(deps=False, probe=False)
        run = data['run']
        active = run is not None and run['state'] in ('starting', 'ready')
        if active:
            stamp, run_id, state, alive = self._health
            same = run_id == run['id'] and state == run['state']
            if same and time.monotonic() - stamp < 10:
                run['container_running'] = alive
            if (not same or time.monotonic() - stamp >= 3) and self._health_lock.acquire(blocking=False):
                threading.Thread(target=self._refresh_health, args=(run,), daemon=True).start()
        start_failed = (self.last_start is not None and not self.last_start.running()
                        and self.last_start.rc not in (0, None))
        loaded = None
        if run and run.get('scenario') and os.path.isfile(run['scenario']):
            try:
                loaded = scenario_mod.load(run['scenario'], run.get('control_mode'))
            except scenario_mod.ScenarioError:
                loaded = None
        backend = get_backend(loaded['backend']) if loaded else None
        gate_names = [g[0] for g in backend.gates(loaded)] if loaded else []
        events = run['events'] if run else {}

        def light(gates):
            needed = [g for g in gates if g in gate_names]
            if loaded and not needed:
                return 'na'
            if not active:
                # After a failed start, the gates that never passed show red.
                failed = start_failed and needed and not all(g in events for g in needed)
                return 'fail' if failed else 'off'
            if needed and all(g in events for g in needed):
                return 'ok'
            return 'pending'

        lights = {
            'backend': ('ok' if active and run['state'] == 'ready' and
                        run['container_running'] is not False else
                        'pending' if active else 'fail' if start_failed else 'off'),
        }
        lights.update({name: light(gates) for name, gates in LIGHTS.items()})
        if self.controller is not None and self.controller.poll() is None:
            controller = 'ok'
        elif not self.interactive:
            controller = 'na'
        else:
            controller = 'off' if not (active and run['state'] == 'ready') else 'idle'
        lights['controller'] = controller

        views = {'available': False, 'gazebo': False, 'rviz': False, 'reason': None}
        if active and run['state'] == 'ready' and loaded:
            raw = runs.read(run['dir']) or {}
            views['available'] = ((bool(raw.get('display')) or hostgpu.host_kind() == 'macos')
                                  and run['view'] != 'headless')
            if run['view'] == 'headless':
                views['reason'] = ('Headless / Testing mode: no windows in this run. Start it in '
                                   'Visual / Interactive mode to open Gazebo or RViz.')
            elif not views['available']:
                views['reason'] = ('this run was started without a desktop display; '
                                   'start it from your desktop session to open windows')
            elif self._views[1] == run['id']:
                views.update(self._views[2])
        summary = backend.summary(loaded) if loaded else None
        raw = runs.read(run['dir']) if run else {}
        given = provides(loaded, backend, run) if loaded else None
        return {
            'run': run, 'active': active, 'lights': lights, 'views': views, 'summary': summary,
            'scenario_name': loaded['name'] if loaded else None,
            'scenario_title': loaded['title'] if loaded else None,
            'target_visibility': loaded['run']['target_visibility'] if loaded else None,
            'combined': bool(loaded and backend.combined(loaded)),
            'recording': (raw or {}).get('recording'),
            'recordings': len((raw or {}).get('recordings', [])),
            'display': (raw or {}).get('display'),
            'view': run['view'] if run else None,
            'camera': bool(given and given['camera']),
            'provides': given,
            'faults': (loaded or {}).get('faults') or {},
            'modes': ({'detector': backend.sentry(loaded)['stack']['detector'],
                       'localization': backend.sentry(loaded)['stack'].get('localization', 'truth'),
                       'chassis': backend.sentry(loaded).get('chassis', 'direct'),
                       'input': backend.sentry(loaded).get('input', 'keyboard')} if loaded else None),
            'bridge': (raw or {}).get('bridge'),
            'category': loaded['category'] if loaded else None,
            'owned': bool(run and run['id'] in self.owned_runs),
            'job': job_summary,
            'start_error': self.last_start.error if start_failed else None,
            'interactive': self.interactive,
        }

    # ---- the controller, in this terminal ------------------------------
    def stop_controller(self):
        proc = self.controller
        if proc is not None and proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.kill()

    def _run_controller(self):
        _say('\n=== Controller: this terminal now drives the simulation. '
             'Esc closes the controller; the simulation keeps running. ===')
        self.controller = subprocess.Popen([ARC, 'control'])
        try:
            self.controller.wait()
        finally:
            self.controller = None
            subprocess.run(['stty', 'sane'], stdin=sys.stdin, stderr=subprocess.DEVNULL)

    def terminal_loop(self):
        """Main thread: run the controller when a start succeeds; otherwise
        wait for Enter, which reopens it."""
        while not self.shutting_down:
            if self.want_controller.is_set():
                self.want_controller.clear()
                run = cli.status_data(deps=False, probe=False)['run']
                if run and run['state'] == 'ready' and self.interactive:
                    self._run_controller()
                    if self.shutting_down:
                        break
                    _say('Controller closed. Press Enter to open it again. Stop the '
                         'simulation from the page, or press Ctrl+C here.')
                continue
            if self.interactive:
                ready, _, _ = select.select([sys.stdin], [], [], 0.3)
                if ready:
                    if not sys.stdin.readline():      # end of input
                        self.interactive = False
                        continue
                    run = cli.status_data(deps=False, probe=False)['run']
                    if run and run['state'] == 'ready':
                        self.want_controller.set()
                    else:
                        _say('No simulation is running. Start one from the page.')
            else:
                time.sleep(0.3)

    # ---- shutdown -------------------------------------------------------
    def shutdown(self):
        """Stop everything this launcher started. Never relies on the browser."""
        if self.shutting_down:
            return
        self.shutting_down = True
        self.stop_controller()
        if self._relay[1] is not None:
            self._relay[1].close()
        if self._busy():
            if self.job.kind in ('start', 'reset'):
                _say('Interrupting the start in progress ...')
            self.job.interrupt()
        run = cli.status_data(deps=False, probe=False)['run']
        if run and run['id'] in self.owned_runs and run['state'] != 'stopped':
            _say(f'Stopping the simulation this launcher started ({run["id"]}) ...')
            subprocess.run([ARC, 'down'], stdin=subprocess.DEVNULL)
        elif run and run['state'] in ('starting', 'ready'):
            _say(f'Leaving {run["id"]} running: it was not started from this launcher '
                 '(./arc down stops it).')


class ActionError(Exception):
    pass


def make_handler(launcher, port_ref):
    class Handler(http.server.BaseHTTPRequestHandler):
        server_version = 'ArcSimLauncher'

        def log_message(self, *args):     # the terminal belongs to the controller
            pass

        def _allowed_host(self):
            host = self.headers.get('Host', '')
            return host in (f'127.0.0.1:{port_ref[0]}', f'localhost:{port_ref[0]}')

        def _send(self, code, body, content_type='application/json', policy=None, pov=None):
            data = body if isinstance(body, bytes) else json.dumps(body).encode()
            self.send_response(code)
            self.send_header('Content-Type', content_type)
            if policy:
                self.send_header('Content-Security-Policy', policy)
            if pov:
                self.send_header('X-Arc-Pov', pov)       # the frame's detection boxes, with the frame
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Content-Type-Options', 'nosniff')
            self.end_headers()
            self.wfile.write(data)

        def _authorized(self):
            if not self._allowed_host():
                self._send(403, {'error': 'bad host'})
                return False
            if not secrets.compare_digest(self.headers.get('X-Arc-Token', ''), launcher.token):
                self._send(403, {'error': 'missing or wrong token; open the address ./arc printed'})
                return False
            return True

        def do_GET(self):
            path = urllib.parse.urlparse(self.path).path
            if path in ('/', '/index.html'):
                if not self._allowed_host():
                    return self._send(403, {'error': 'bad host'})
                with open(PAGE, 'rb') as handle:
                    return self._send(200, handle.read(), 'text/html; charset=utf-8', PAGE_POLICY)
            if path in WEB_ASSETS:
                # An <img> cannot send the token; like the page, the logo needs only a local Host.
                if not self._allowed_host():
                    return self._send(403, {'error': 'bad host'})
                try:
                    with open(os.path.join(ASSETS_DIR, os.path.basename(path)), 'rb') as handle:
                        return self._send(200, handle.read(), WEB_ASSETS[path], "default-src 'none'")
                except OSError:
                    return self._send(404, {'error': 'no logo file'})
            if not path.startswith('/api/') or not self._authorized():
                if not path.startswith('/api/'):
                    self._send(404, {'error': 'not found'})
                return
            query = urllib.parse.parse_qs(urllib.parse.urlparse(self.path).query)
            if path == '/api/scenarios':
                return self._send(200, {'scenarios': list_scenarios()})
            if path == '/api/status':
                return self._send(200, launcher.status())
            if path == '/api/metrics':
                return self._send(200, launcher.metrics_data())
            if path == '/api/keys':
                try:
                    text = launcher.keys(query.get('scenario', [None])[0], query.get('control_mode', [None])[0])
                except ActionError as error:
                    return self._send(409, {'error': str(error)})
                return self._send(200, {'keys': text})
            if path == '/api/scene':
                state = runs.read(runs.current()) or {}
                world = 'arc_2026_3v3'
                if state.get('scenario'):
                    world = scenario_mod.load(state['scenario'])['world']
                return self._send(200, scene(world))
            if path == '/api/live/state':
                return self._send(200, launcher.live_state())
            if path == '/api/live/camera.jpg':
                try:
                    jpeg, pov = launcher.live_camera_frame()
                    return self._send(200, jpeg, 'image/jpeg', pov=pov)
                except ActionError as error:
                    return self._send(404, {'error': str(error)})
            if path == '/api/match':
                return self._send(200, launcher.match_status())
            if path == '/api/behavior/rules':
                return self._send(200, launcher.behavior_rules())
            if path == '/api/behavior/history':
                return self._send(200, launcher.behavior_history())
            if path == '/api/parity':
                return self._send(200, launcher.parity_data())
            if path == '/api/runs':
                return self._send(200, {'runs': runsummary.list_runs(30)})
            if path == '/api/run':
                try:
                    return self._send(200, launcher.run_detail(query.get('id', ['last'])[0]))
                except ActionError as error:
                    return self._send(409, {'error': str(error)})
            if path == '/api/log':
                since = int(query.get('since', ['0'])[0])
                end, lines = launcher.log_since(since)
                return self._send(200, {'next': end, 'lines': lines})
            self._send(404, {'error': 'not found'})

        def do_POST(self):
            path = urllib.parse.urlparse(self.path).path
            if not self._authorized():
                return
            length = int(self.headers.get('Content-Length') or 0)
            try:
                body = json.loads(self.rfile.read(length) or b'{}')
            except ValueError:
                return self._send(400, {'error': 'body must be JSON'})
            try:
                if path == '/api/control':
                    return self._send(200, launcher.operator_action(body))
                if path.startswith('/api/behavior/'):
                    return self._send(*launcher.behavior_post(path[len('/api/behavior/'):], body))
                if path == '/api/start':
                    launcher.start(str(body.get('scenario', '')), str(body.get('view', 'visual')),
                                   str(body.get('source_mode', 'stable')), body.get('controls_checkout', ''),
                                   body.get('demo') is True, body.get('verify') is True,
                                   body.get('control_mode'), str(body.get('autonomy_profile', 'practice')))
                elif path == '/api/stop':
                    launcher.stop()
                elif path == '/api/check':
                    launcher.check()
                elif path == '/api/view':
                    return self._send(200, {'result': launcher.open_view(str(body.get('which')))})
                elif path == '/api/reset':
                    return self._send(200, {'result': launcher.reset(str(body.get('what')))})
                elif path == '/api/record':
                    return self._send(200, {'result': launcher.record(
                        str(body.get('action')), bool(body.get('with_cloud')))})
                elif path == '/api/bookmark':
                    return self._send(200, {'result': launcher.bookmark(body.get('text', ''))})
                elif path == '/api/match':
                    return self._send(200, launcher.match_action(body))
                elif path == '/api/parity':
                    launcher.run_parity(bool(body.get('drive')))
                elif path == '/api/open-folder':
                    return self._send(200, {'result': launcher.open_folder(body.get('run'))})
                else:
                    return self._send(404, {'error': 'not found'})
            except ActionError as error:
                return self._send(409, {'error': str(error)})
            self._send(202, {'ok': True})

    return Handler


def _keep_sudo_alive(launcher):
    """Refresh the cached sudo login while the launcher runs, so a long session
    does not lose Docker access (no-op without sudo)."""
    while not launcher.shutting_down:
        time.sleep(240)
        if docker.needs_sudo():
            subprocess.run([docker.SUDO, '-n', '-v'], capture_output=True)


def main(port=8766, open_browser=True):
    launcher = Launcher()
    # Docker access is settled here, in the terminal, where sudo can ask for a
    # password once; the ./arc children then reuse that login.
    problem = docker.gpu_problem() if docker.installed() else None
    if problem:
        _say(f'WARNING: {problem}')
    if docker.installed() and not docker.ensure_access(_say):
        _say('WARNING: Docker is not usable yet; Start will fail until it is.')
    port_ref = [port]
    server = None
    for candidate in ([port] if port == 0 else [port, port + 1, port + 2, 0]):
        try:
            server = http.server.ThreadingHTTPServer(('127.0.0.1', candidate),
                                                     make_handler(launcher, port_ref))
            break
        except OSError:
            continue
    if server is None:
        _say('ERROR: could not open a local port for the launcher')
        return 1
    server.daemon_threads = True
    port_ref[0] = server.server_address[1]
    url = f'http://127.0.0.1:{port_ref[0]}/#t={launcher.token}'
    threading.Thread(target=server.serve_forever, daemon=True).start()
    threading.Thread(target=_keep_sudo_alive, args=(launcher,), daemon=True).start()

    def on_signal(signum, frame):
        raise KeyboardInterrupt
    for sig in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, on_signal)

    _say(f'ArcSim launcher: {url}')
    if open_browser:
        try:
            webbrowser.open(url)
        except webbrowser.Error:
            pass
    _say('Pick a scenario in the page and press Start. The controller will run in this '
         'terminal.\nPress Ctrl+C here to quit; that also stops a simulation started '
         'from the page.')
    try:
        launcher.terminal_loop()
    except KeyboardInterrupt:
        _say('')
    finally:
        launcher.shutdown()
        server.shutdown()
        _say('Launcher closed.')
    return 0
