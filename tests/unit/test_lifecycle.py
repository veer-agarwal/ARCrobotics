"""`./arc up`, `status` and `down`, end to end, against stand-ins.

Stand-in `docker`, `sudo` and `nvidia-smi`, injected by absolute path
(ARC_DOCKER_BIN, ARC_SUDO_BIN, ARC_NVIDIA_SMI_BIN), and a stand-in
controls_odin1_nav under a temporary dependency root with its own pins
(ARC_DEPS_DIR, ARC_PINS_FILE, ARC_TRACKING_FILE) let the real launcher run its
whole lifecycle with no Docker, no ROS and no Gazebo.

Isolation is enforced, not assumed:
  * tripwire `docker`, `sudo` and `nvidia-smi` come first on PATH, so any call
    that bypasses the injected stand-ins is recorded and fails the test;
  * a logging `git` fails the test if anything runs git inside the real deps/
    or the sibling repositories;
  * `./arc` always gets /dev/null as stdin, so the result does not depend on
    whether the suite runs from a terminal;
  * every ARC_* variable from the caller's environment is dropped.
The tests therefore pass whether or not Gazebo or Docker is running on the
machine. What they cannot prove is that the real Gazebo container passes the
real gates; that needs `./arc check --live`.
"""
import json
import os
import shutil
import subprocess
import tempfile
import textwrap
import time
import unittest

from arc_sim import paths

FAKE_DOCKER = textwrap.dedent('''\
    #!/usr/bin/env bash
    S="$FAKE_STATE"
    echo "$*" >> "$S/docker.log"
    # With a needs_sudo marker, plain `docker info` fails as for a user outside
    # the docker group; only a call made through the stand-in sudo succeeds.
    if [[ -f "$S/needs_sudo" && "${FAKE_ROOT:-0}" != 1 ]]; then echo "permission denied"; exit 1; fi
    case "$1" in
      info|image) exit 0 ;;
      ps) [[ -f "$S/running" ]] && echo c0ffee; exit 0 ;;
      exec) [[ -f "$S/fail_gate" ]] && grep -q -- "$(cat "$S/fail_gate")" <<<"$*" && { echo "no data"; exit 1; }
            exit 0 ;;
      stop) rm -f "$S/running"; exit 0 ;;
    esac
    exit 0
''')

# Stand-in sudo, sudo 1.9-like: `-n` never prompts. A login is "cached" when
# the sudo_cached marker exists. `background_denied` makes it fail the way
# real sudo does in a process that lost the user's terminal; the stand-in
# tells the backend's arrangement apart by its stdin being a pseudo-terminal.
FAKE_SUDO = textwrap.dedent('''\
    #!/usr/bin/env bash
    S="$FAKE_STATE"
    echo "sudo $*" >> "$S/sudo.log"
    noninteractive=0
    while [[ "${1:-}" == -* ]]; do
      case "$1" in -n) noninteractive=1 ;; -v) [[ -f "$S/sudo_cached" ]]; exit $? ;; esac
      shift
    done
    if [[ -t 0 && -f "$S/background_denied" ]]; then
      echo "sudo: a terminal is required to read the password"; exit 1
    fi
    if [[ ! -f "$S/sudo_cached" ]]; then
      echo "sudo: a password is required"; exit 1
    fi
    [[ "$1" == env ]] && shift
    FAKE_ROOT=1 exec "$@"
''')

FAKE_RUN_SIM = textwrap.dedent('''\
    #!/usr/bin/env bash
    S="$FAKE_STATE"
    case "$1" in
      sim) shift
           [[ -t 1 ]] && echo "has a terminal" || echo "NO TERMINAL"
           echo "domain=$ODIN1_SIM_ROS_DOMAIN_ID args: $*" | tee "$S/args"
           touch "$S/running"
           trap 'rm -f "$S/running"; exit 0' TERM INT
           while [[ -f "$S/running" ]]; do sleep 0.1; done
           echo "container stopped" ;;
      check|check-interfaces) echo PASS ;;
    esac
''')


REAL_ROOTS = tuple(os.path.realpath(p) for p in (
    os.path.join(paths.REPO_ROOT, 'deps'),
    os.path.join(paths.REPO_ROOT, '..', 'controls_odin1_nav'),
    os.path.join(paths.REPO_ROOT, '..', 'CV_Detection'),
    os.path.join(paths.REPO_ROOT, '..', 'TR-Simulation-ARCTIC-2026')))

TRIPWIRE = textwrap.dedent('''\
    #!/usr/bin/env bash
    echo "$(basename "$0") $*" >> "$TRIPWIRE_LOG"
    echo "tripwire: the real $(basename "$0") must not be called from a test" >&2
    exit 97
''')

# Passes through to the real git, but records any use inside a real checkout.
GIT_WATCH = textwrap.dedent('''\
    #!/usr/bin/env bash
    here="$(pwd -P)"
    for arg in "$@"; do [[ -d "$arg" ]] && here="$here $(cd "$arg" && pwd -P)"; done
    IFS=: read -ra roots <<< "$REAL_ROOTS"
    for root in "${roots[@]}"; do
      [[ " $here" == *" $root"* ]] && echo "git $* (in $here)" >> "$TRIPWIRE_LOG"
    done
    exec "$REAL_GIT" "$@"
''')


class Lifecycle(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix='arc_lifecycle_')
        self.state = os.path.join(self.tmp, 'state')
        fakes = os.path.join(self.tmp, 'fakes')
        tripwires = os.path.join(self.tmp, 'tripwires')
        deps = os.path.join(self.tmp, 'deps')
        controls = os.path.join(deps, 'controls_odin1_nav')
        self.tripwire_log = os.path.join(self.tmp, 'tripwire.log')
        for d in (self.state, fakes, tripwires, os.path.join(controls, 'scripts'),
                  os.path.join(controls, 'ros_ws', 'install_docker')):
            os.makedirs(d)
        open(self.tripwire_log, 'w').close()
        scripts = [(os.path.join(fakes, 'fake-docker'), FAKE_DOCKER),
                   (os.path.join(fakes, 'fake-sudo'), FAKE_SUDO),
                   (os.path.join(fakes, 'fake-nvidia-smi'),
                    '#!/usr/bin/env bash\necho "GPU 0: stand-in"\n'),
                   (os.path.join(controls, 'scripts', 'run-sim.sh'), FAKE_RUN_SIM),
                   (os.path.join(controls, 'scripts', 'smoke_test.sh'),
                    '#!/usr/bin/env bash\necho SMOKE PASS\n'),
                   (os.path.join(tripwires, 'git'), GIT_WATCH)]
        scripts += [(os.path.join(tripwires, name), TRIPWIRE)
                    for name in ('docker', 'sudo', 'nvidia-smi')]
        for path, text in scripts:
            with open(path, 'w') as handle:
                handle.write(text)
            os.chmod(path, 0o755)
        open(os.path.join(controls, 'ros_ws', 'install_docker', 'setup.bash'), 'w').close()
        real_git = shutil.which('git')
        subprocess.run([real_git, 'init', '-q', controls], check=True)
        subprocess.run([real_git, '-C', controls, '-c', 'user.name=test', '-c', 'user.email=t@t',
                        'commit', '-q', '--allow-empty', '-m', 'stand-in'], check=True)
        head = subprocess.run([real_git, '-C', controls, 'rev-parse', 'HEAD'], check=True,
                              capture_output=True, text=True).stdout.strip()
        # Pins for the stand-in only, so the run is "at pin" and nothing reads
        # the real arc.repos or the real checkouts.
        manifest = ('repositories:\n  controls_odin1_nav:\n    type: git\n'
                    f'    url: file://{controls}\n    version: {{}}\n')
        pins = os.path.join(self.tmp, 'arc.repos')
        tracking = os.path.join(self.tmp, 'arc.tracking.repos')
        with open(pins, 'w') as handle:
            handle.write(manifest.format(head))
        with open(tracking, 'w') as handle:
            handle.write(manifest.format('main'))
        base = {k: v for k, v in os.environ.items() if not k.startswith('ARC_')}
        self.env = dict(
            base, PATH=tripwires + os.pathsep + base['PATH'],
            FAKE_STATE=self.state, TRIPWIRE_LOG=self.tripwire_log,
            REAL_GIT=real_git, REAL_ROOTS=':'.join(REAL_ROOTS),
            ARC_DOCKER_BIN=os.path.join(fakes, 'fake-docker'),
            ARC_SUDO_BIN=os.path.join(fakes, 'fake-sudo'),
            ARC_NVIDIA_SMI_BIN=os.path.join(fakes, 'fake-nvidia-smi'),
            ARC_DEPS_DIR=deps, ARC_PINS_FILE=pins, ARC_TRACKING_FILE=tracking,
            ARC_RUNS_DIR=os.path.join(self.tmp, 'runs'))

    def tearDown(self):
        subprocess.run([os.path.join(paths.REPO_ROOT, 'arc'), 'down'], env=self.env,
                       stdin=subprocess.DEVNULL, capture_output=True)
        with open(self.tripwire_log) as handle:
            hits = handle.read()
        shutil.rmtree(self.tmp, ignore_errors=True)
        self.assertEqual(hits, '', 'a test touched real host state:\n' + hits)

    def arc(self, *args, timeout=60):
        # stdin is /dev/null: the outcome must not depend on whether the suite
        # itself was started from a terminal.
        return subprocess.run([os.path.join(paths.REPO_ROOT, 'arc')] + list(args),
                              env=self.env, stdin=subprocess.DEVNULL,
                              capture_output=True, text=True, timeout=timeout)

    def run_json(self):
        with open(os.path.join(self.tmp, 'runs', 'current', 'run.json')) as handle:
            return json.load(handle)

    def test_tripwires_fire(self):
        # Without the injected stand-in, arc's Docker call must hit the tripwire.
        env = {k: v for k, v in self.env.items() if k != 'ARC_DOCKER_BIN'}
        subprocess.run([os.path.join(paths.REPO_ROOT, 'arc'), 'down'], env=env,
                       stdin=subprocess.DEVNULL, capture_output=True)
        # `git --version` reads no repository; it only proves the watch fires
        # for a git call made from inside a real checkout's directory.
        if os.path.isdir(REAL_ROOTS[0]):
            subprocess.run(['git', '--version'], cwd=REAL_ROOTS[0], env=self.env,
                           capture_output=True)
        with open(self.tripwire_log) as handle:
            hits = handle.read()
        self.assertIn('docker info', hits)
        if os.path.isdir(REAL_ROOTS[0]):
            self.assertIn('git --version', hits)
        open(self.tripwire_log, 'w').close()      # expected hits; keep tearDown clean

    def test_up_status_down(self):
        up = self.arc('up', os.path.join(paths.SCENARIOS_DIR, 'sentry_solo_headless.yaml'),
                      '--detach')
        self.assertEqual(up.returncode, 0, up.stdout + up.stderr)
        self.assertIn('READY', up.stdout)
        for gate in ('clock', 'topics', 'odometry', 'lidar'):
            self.assertRegex(up.stdout, rf'{gate}\s+ok')
        state = self.run_json()
        self.assertEqual(state['state'], 'ready')
        self.assertEqual(set(state['events']), {'container', 'clock', 'topics', 'odometry', 'lidar'})

        with open(os.path.join(self.state, 'args')) as handle:
            args = handle.read()
        self.assertIn('domain=42', args)
        self.assertIn('world:=arc_arena start:=red headless:=true', args)
        with open(os.path.join(self.tmp, 'runs', 'current', 'backend.log')) as handle:
            log = handle.read()
        self.assertIn('has a terminal', log)       # run on a pseudo-terminal

        status = self.arc('status')
        self.assertIn('ready, container running', status.stdout)

        second = self.arc('up', '--detach')
        self.assertEqual(second.returncode, 1)
        self.assertIn('already running', second.stdout)

        down = self.arc('down')
        self.assertEqual(down.returncode, 0, down.stdout)
        self.assertFalse(os.path.exists(os.path.join(self.state, 'running')))
        self.assertEqual(self.run_json()['state'], 'stopped')
        pgid = state['pgid']
        time.sleep(0.3)
        alive = subprocess.run(['pgrep', '-g', str(pgid)], capture_output=True, text=True)
        self.assertEqual(alive.stdout.strip(), '', 'processes left behind after down')

        self.assertIn('Nothing is running', self.arc('down').stdout)

    def test_check_runs_the_existing_checkers(self):
        up = self.arc('up', os.path.join(paths.SCENARIOS_DIR, 'sentry_solo_headless.yaml'),
                      '--detach', '--check')
        self.assertEqual(up.returncode, 0, up.stdout)
        for name in ('=== smoke ===', '=== odin1_cloud ===', '=== interfaces_stopped ==='):
            self.assertIn(name, up.stdout)
        self.assertIn('SMOKE PASS', up.stdout)
        self.assertIn('LIVE CHECKS PASSED', up.stdout)

    def test_ctrl_c_in_the_foreground_stops_everything(self):
        import signal
        proc = subprocess.Popen(
            [os.path.join(paths.REPO_ROOT, 'arc'), 'up',
             os.path.join(paths.SCENARIOS_DIR, 'sentry_solo_headless.yaml')],
            env=self.env, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT, text=True)
        out = ''
        deadline = time.time() + 60
        while 'Press Ctrl+C' not in out and time.time() < deadline:
            out += proc.stdout.readline()
        self.assertIn('Press Ctrl+C', out)
        self.assertTrue(os.path.exists(os.path.join(self.state, 'running')))
        proc.send_signal(signal.SIGINT)
        out += proc.communicate(timeout=60)[0]
        self.assertEqual(proc.returncode, 0, out)
        self.assertIn('Stopped.', out)
        self.assertFalse(os.path.exists(os.path.join(self.state, 'running')))
        self.assertEqual(self.run_json()['state'], 'stopped')

    def test_failed_gate_cleans_up(self):
        with open(os.path.join(self.state, 'fail_gate'), 'w') as handle:
            handle.write('/odin1/cloud_raw sensor_msgs')
        up = self.arc('up', os.path.join(paths.SCENARIOS_DIR, 'sentry_solo_headless.yaml'),
                      '--detach')
        self.assertEqual(up.returncode, 1)
        self.assertIn('gate lidar failed', up.stdout)
        self.assertFalse(os.path.exists(os.path.join(self.state, 'running')))
        self.assertEqual(self.run_json()['state'], 'stopped')

    def test_driver_mismatch_is_explained_before_anything_starts(self):
        with open(self.env['ARC_NVIDIA_SMI_BIN'], 'w') as handle:
            handle.write('#!/usr/bin/env bash\n'
                         'echo "Failed to initialize NVML: Driver/library version mismatch"\n'
                         'exit 18\n')
        up = self.arc('up', os.path.join(paths.SCENARIOS_DIR, 'sentry_solo_headless.yaml'))
        self.assertEqual(up.returncode, 1)
        self.assertIn('until you reboot', up.stdout)
        self.assertFalse(os.path.exists(os.path.join(self.state, 'docker.log')))

    def _needs_sudo(self, cached=True, background_denied=False):
        for name, on in (('needs_sudo', True), ('sudo_cached', cached),
                         ('background_denied', background_denied)):
            if on:
                open(os.path.join(self.state, name), 'w').close()

    def test_sudo_docker_verified_then_started(self):
        self._needs_sudo()
        up = self.arc('up', os.path.join(paths.SCENARIOS_DIR, 'sentry_solo_headless.yaml'),
                      '--detach')
        self.assertEqual(up.returncode, 0, up.stdout)
        self.assertIn('sudo login verified for background use', up.stdout)
        self.assertIn('READY', up.stdout)
        with open(os.path.join(self.state, 'sudo.log')) as handle:
            calls = handle.read()
        self.assertRegex(calls, r'sudo -n env \S*fake-docker info')    # the background probe
        for line in calls.splitlines():                      # arc never lets sudo prompt
            self.assertRegex(line, r'^sudo (-n |-v$)', line)
        self.assertEqual(self.arc('down').returncode, 0)

    def test_sudo_that_would_fail_in_the_background_starts_nothing(self):
        self._needs_sudo(background_denied=True)
        up = self.arc('up', os.path.join(paths.SCENARIOS_DIR, 'sentry_solo_headless.yaml'),
                      '--detach')
        self.assertEqual(up.returncode, 1)
        self.assertIn('cannot ask for a password', up.stdout)
        self.assertIn('a terminal is required', up.stdout)
        self.assertIn('usermod -aG docker', up.stdout)
        self.assertIn('Nothing was started', up.stdout)
        self.assertFalse(os.path.exists(os.path.join(self.state, 'args')))     # no run-sim.sh sim
        self.assertFalse(os.path.exists(os.path.join(self.tmp, 'runs', 'current')))

    def test_sudo_without_a_terminal_or_login_stops_before_anything(self):
        self._needs_sudo(cached=False)
        up = self.arc('up', os.path.join(paths.SCENARIOS_DIR, 'sentry_solo_headless.yaml'))
        self.assertEqual(up.returncode, 1)
        self.assertIn('not running in a terminal', up.stdout)
        self.assertFalse(os.path.exists(os.path.join(self.state, 'args')))

    def test_invalid_scenario_starts_nothing(self):
        bad = os.path.join(self.tmp, 'bad.yaml')
        with open(bad, 'w') as handle:
            handle.write('schema: arc-scenario/1\nname: x\n')
        up = self.arc('up', bad)
        self.assertEqual(up.returncode, 1)
        self.assertIn('Invalid scenario', up.stdout)
        self.assertFalse(os.path.exists(os.path.join(self.state, 'docker.log')))


if __name__ == '__main__':
    unittest.main()
