"""Stand-ins for the host, shared by the lifecycle and launcher tests.

See test_lifecycle.py for what they guarantee: no real docker, sudo, nvidia-smi,
nvidia-ctk or xdg-open is ever called, and no git command touches a real
checkout; any attempt is recorded by a tripwire and fails the test.
"""
import json
import os
import re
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
      info) [[ "$*" == *Runtimes* ]] && echo '{"nvidia": {}}'; exit 0 ;;
      image) exit 0 ;;
      ps) [[ -f "$S/running" && "$*" == *"name=^arc-sim\\$"* ]] && echo c0ffee
          [[ -f "$S/legacy_running" && "$*" == *"name=^ultraviolet-sentry-sim\\$"* ]] && echo beef
          exit 0 ;;
      exec) [[ -f "$S/fail_gate" ]] && grep -q -- "$(cat "$S/fail_gate")" <<<"$*" && { echo "no data"; exit 1; }
            [[ -f "$S/hang_gate" ]] && grep -q -- "$(cat "$S/hang_gate")" <<<"$*" && { sleep 60; exit 1; }
            [[ "$*" == *smoke_check.py* ]] && echo "SMOKE PASS"
            [[ "$*" == *" -it "* || "$*" == "exec -it "* ]] && echo "controller: $*" >> "$S/controller"
            # ./arc up: the dashboard bridge.
            if [[ "$*" == *'$b.py'* ]]; then
              [[ -f "$S/bridge_fails" ]] && { echo "the dashboard bridge did not answer: boom"; exit 1; }
              echo "$*" > "$S/bridge"; echo started; exit 0
            fi
            # ./arc parity: the live checkers answer like the real ones, in PARITY_JSON.
            if [[ "$*" == *check_sensor_parity.py* ]]; then
              echo 'PASS  lidar'; echo 'PARITY_JSON {"sensors": {"pass": true, "checks": {"lidar": {"pass": true}, "imu": {"pass": true}, "odom": {"pass": true}}}}'; exit 0
            fi
            if [[ "$*" == *check_gimbal_parity.py* ]]; then
              echo 'PARITY_JSON {"gimbal": {"pass": true, "checks": {"commands": {"pass": true}}}}'; exit 0
            fi
            if [[ "$*" == *check_chassis_response.py* ]]; then
              echo "chassis $*" >> "$S/drove"
              echo 'PARITY_JSON {"chassis_response": {"pass": true, "cases": []}}'; exit 0
            fi
            # ./arc up: the hardware layer (fault relay, virtual MCU, production MCU adapter).
            for svc in '$r.py:fault_relay' '$v.py:virtual_mcu' '$a.py:mcu_velocity_adapter'; do
              if [[ "$*" == *"${svc%%:*}"* ]]; then
                [[ -f "$S/fail_${svc##*:}" ]] && { echo "${svc##*:} did not come up: boom"; exit 1; }
                echo "${svc##*:} $*" >> "$S/services"; echo "${svc##*:} up"; exit 0
              fi
            done
            # ./arc record: start (nohup + bag record) and stop (pkill -INT).
            if [[ "$*" == *"bag record"* || "$*" == *'$b record'* ]]; then
              if [[ "$*" == *"pkill -INT"* ]]; then
                [[ -f "$S/recording" ]] && { rm -f "$S/recording"; echo stopped; } || echo "not recording"
              elif [[ -f "$S/recording" ]]; then echo "already recording"; exit 3
              else echo "$*" > "$S/recording"; echo recording; fi
              exit 0
            fi
            # ./arc reset: the opponent's reset service, Gazebo's set_pose.
            if [[ "$*" == *"reset_target"* || "$*" == *"set_pose"* ]]; then
              echo "reset $*" >> "$S/resets"
              [[ "$*" == *"set_pose"* ]] && echo "Sentry back at its spawn"
              [[ "$*" == *"reset_target"* ]] && echo "opponent back at its spawn"
              exit 0
            fi
            # ./arc view: the view script starts the window with nohup; remember it.
            if [[ "$*" == *nohup* ]]; then
              which=rviz; [[ "$*" == *"gz sim"* || "$*" == *'$g sim -g'* ]] && which=gazebo
              if grep -qx "$which" "$S/views" 2>/dev/null; then echo "already open"; else echo "$which" >> "$S/views"; echo opened; fi
              exit 0
            fi
            # the dashboard asking which windows are open
            [[ "$*" == *"pgrep -f -- '[g]z sim -g'"* ]] && { cat "$S/views" 2>/dev/null; exit 0; }
            exit 0 ;;
      stop) rm -f "$S/running"; exit 0 ;;
      compose)
        args=" $* "
        if [[ "$args" == *" run "* && "$args" == *" ros2 launch "* ]]; then
          # The simulator: what ./arc up starts in the background.
          [[ -t 1 ]] && echo "has a terminal" || echo "NO TERMINAL"
          echo "domain=$ARC_ROS_DOMAIN_ID partition=$ARC_GZ_PARTITION args: ${args#* ros2 launch }" | tee "$S/args"
          for a in "$@"; do
            if [[ "$a" == log_dir:=/runs/* ]]; then
              dir="$ARC_RUNS/${a#log_dir:=/runs/}"; mkdir -p "$dir"
              { echo "t,t_target,command_yaw_deg,command_pitch_deg,plate_x,plate_y,plate_z,aim_error_deg,error_yaw_deg,error_pitch_deg,hit"
                for i in $(seq 30); do echo "$((i / 10)).$((i % 10)),0.1,0,0,0,0,0,0.0$((i % 5 + 1)),0,0,True"; done; } > "$dir/run_1_x.csv"
              # Node summary lines, in the nodes' own formats (copied from a real run).
              echo "[aim_truth_eval.py-18] [INFO] [1792514988.081663721] [aim_truth_eval]: truth eval samples=826, angle_deg_mean=0.01054, angle_deg_rms=0.01564, angle_deg_max=0.07878, miss_m_mean=0.0003257, miss_m_p95=0.0009609, range_error_m_mean=-1.5e-05, hit_pct=100.0"
              echo "[armor_tracker_node-13] [INFO] [1792515051.912382340] [armor_tracker_node]: Tracker timing mean over 300 frames: fps=99.3 tracking=0.06ms publish=0.04ms"
            fi
          done
          touch "$S/running"
          trap 'rm -f "$S/running"; exit 0' TERM INT
          while [[ -f "$S/running" ]]; do sleep 0.1; done
          echo "container stopped"
        fi
        exit 0 ;;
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
    if [[ "$1" == env ]]; then
      shift
      while [[ "${1:-}" == *=* ]]; do export "$1"; shift; done
    fi
    FAKE_ROOT=1 exec "$@"
''')



def free_port():
    import socket
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        return sock.getsockname()[1]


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


class StandIns(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix='arc_lifecycle_')
        self.state = os.path.join(self.tmp, 'state')
        fakes = os.path.join(self.tmp, 'fakes')
        tripwires = os.path.join(self.tmp, 'tripwires')
        deps = os.path.join(self.tmp, 'deps')
        workspace = os.path.join(self.tmp, 'workspace')
        self.tripwire_log = os.path.join(self.tmp, 'tripwire.log')
        for d in (self.state, fakes, tripwires,
                  os.path.join(workspace, 'install', 'sentry_autoaim_sim')):
            os.makedirs(d)
        open(self.tripwire_log, 'w').close()
        scripts = [(os.path.join(fakes, 'fake-docker'), FAKE_DOCKER),
                   (os.path.join(fakes, 'fake-sudo'), FAKE_SUDO),
                   (os.path.join(fakes, 'fake-nvidia-smi'),
                    '#!/usr/bin/env bash\necho "GPU 0: stand-in"\n'),
                   (os.path.join(fakes, 'fake-nvidia-ctk'), '#!/usr/bin/env bash\nexit 0\n'),
                   (os.path.join(fakes, 'fake-xdg-open'),
                    '#!/usr/bin/env bash\necho "$*" >> "$FAKE_STATE/opened"\n'),
                   (os.path.join(fakes, 'fake-xhost'),
                    '#!/usr/bin/env bash\necho "xhost $*" >> "$FAKE_STATE/xhost"\n'
                    '[[ $# -eq 0 ]] && echo "access control enabled, only authorized clients"\n'
                    'exit 0\n'),
                   (os.path.join(tripwires, 'git'), GIT_WATCH)]
        scripts += [(os.path.join(tripwires, name), TRIPWIRE)
                    for name in ('docker', 'sudo', 'nvidia-smi', 'nvidia-ctk', 'xdg-open',
                                 'xhost')]
        for path, text in scripts:
            with open(path, 'w') as handle:
                handle.write(text)
            os.chmod(path, 0o755)
        open(os.path.join(workspace, 'install', 'setup.bash'), 'w').close()
        open(os.path.join(workspace, '.arc-sim-source-built'), 'w').close()
        real_git = shutil.which('git')
        # Stand-in dependencies, pinned for this test only, so the run is "at
        # pin" and nothing reads the real arc.repos or the real checkouts.
        manifest = 'repositories:\n'
        heads = {}
        for name in ('controls_odin1_nav', 'CV_Detection'):
            repo = os.path.join(deps, name)
            subprocess.run([real_git, 'init', '-q', repo], check=True)
            subprocess.run([real_git, '-C', repo, '-c', 'user.name=test', '-c', 'user.email=t@t',
                            'commit', '-q', '--allow-empty', '-m', 'stand-in'], check=True)
            heads[name] = subprocess.run([real_git, '-C', repo, 'rev-parse', 'HEAD'], check=True,
                                         capture_output=True, text=True).stdout.strip()
            manifest += (f'  {name}:\n    type: git\n    url: file://{repo}\n'
                         f'    version: {{{name}}}\n')
        # The production adapter's source, read-only copy: chassis: mcu reads its parameter defaults.
        real_adapter = os.path.join(paths.dep('controls_odin1_nav'), 'ros_ws', 'src',
                                    'ultraviolet_odin1_nav', 'scripts', 'mcu_velocity_adapter.py')
        if os.path.isfile(real_adapter):
            scripts_dir = os.path.join(deps, 'controls_odin1_nav', 'ros_ws', 'src',
                                       'ultraviolet_odin1_nav', 'scripts')
            os.makedirs(scripts_dir)
            shutil.copy(real_adapter, scripts_dir)
        # Stable source selection requires clean, pinned package inputs.
        controls_repo = os.path.join(deps, 'controls_odin1_nav')
        for package in ('ultraviolet_odin1_nav', 'ultraviolet_mission_manager', 'ultraviolet_referee_sim', 'rm_decision_interfaces'):
            folder = os.path.join(controls_repo, 'ros_ws', 'src', package)
            os.makedirs(folder, exist_ok=True)
            with open(os.path.join(folder, 'package.xml'), 'w') as f:
                f.write('<package/>')
        subprocess.run([real_git, '-C', controls_repo, 'add', '.'], check=True)
        subprocess.run([real_git, '-C', controls_repo, '-c', 'user.name=test', '-c', 'user.email=t@t',
                        'commit', '-qm', 'package fixtures'], check=True)
        heads['controls_odin1_nav'] = subprocess.run(
            [real_git, '-C', controls_repo, 'rev-parse', 'HEAD'], check=True,
            capture_output=True, text=True).stdout.strip()
        from arc_sim import repos
        import json
        with open(os.path.join(workspace, 'controls-source.json'), 'w') as f:
            json.dump(dict(repos.controls_snapshot(controls_repo), pins=heads), f)
        pins = os.path.join(self.tmp, 'arc.repos')
        tracking = os.path.join(self.tmp, 'arc.tracking.repos')
        with open(pins, 'w') as handle:
            handle.write(manifest.format(**heads))
        with open(tracking, 'w') as handle:
            handle.write(manifest.format(**{k: 'main' for k in heads}))
        # No ARC_* from the caller, and no desktop display unless a test sets one.
        base = {k: v for k, v in os.environ.items() if not k.startswith('ARC_')
                and k not in ('DISPLAY', 'WAYLAND_DISPLAY')}
        self.env = dict(
            base, PATH=tripwires + os.pathsep + base['PATH'],
            FAKE_STATE=self.state, TRIPWIRE_LOG=self.tripwire_log,
            REAL_GIT=real_git, REAL_ROOTS=':'.join(REAL_ROOTS),
            ARC_DOCKER_BIN=os.path.join(fakes, 'fake-docker'),
            ARC_SUDO_BIN=os.path.join(fakes, 'fake-sudo'),
            ARC_NVIDIA_SMI_BIN=os.path.join(fakes, 'fake-nvidia-smi'),
            ARC_NVIDIA_CTK_BIN=os.path.join(fakes, 'fake-nvidia-ctk'),
            ARC_XHOST_BIN=os.path.join(fakes, 'fake-xhost'),
            # Never a real dashboard bridge: nothing listens here unless a test starts a stand-in.
            ARC_BRIDGE_PORT=str(free_port()),
            ARC_XDG_OPEN_BIN=os.path.join(fakes, 'fake-xdg-open'),
            # Same answers on every host: tests that want macOS or WSL set it themselves.
            ARC_HOST_KIND='linux',
            ARC_DEPS_DIR=deps, ARC_PINS_FILE=pins, ARC_TRACKING_FILE=tracking,
            ARC_WORKSPACE_DIR=workspace, ARC_RUNS_DIR=os.path.join(self.tmp, 'runs'))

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

