"""Gazebo backend: ArcSim's own simulator packages, in ArcSim's own container.

simulation/sentry_sim and simulation/sentry_autoaim_sim (imported with their
history from controls_odin1_nav@e496d03) are built, together with the
CV_Detection packages they need from deps/, into workspace/ inside the
arc-sim:humble image (docker/). This module turns a scenario into one
`ros2 launch`, waits until the world is really up, and runs the checkers.

Two launches, picked by the scenario:
  * one Sentry:                  sentry_sim sim.launch.py
  * one Sentry + the opponent:   sentry_autoaim_sim combined_sim.launch.py
    (the nav sim and the auto-aim sim on one Sentry: CV_Detection's real
    tracker, processor and solver, the virtual Type C board, ideal detections)

Names are ArcSim's own (image arc-sim:humble, container arc-sim, Gazebo
partition arc_<domain>), so nothing here touches the fallback in
controls_odin1_nav (robomaster-nav:* images, ultraviolet-sentry-sim).

What it can run today is enforced by capability_errors().
"""
import math
import os
import re
import shlex

from .. import hostgpu, contract, paths, savedmap

NAME = 'gazebo'
CONTAINER = 'arc-sim'
IMAGE = 'arc-sim:humble'
SERVICE = 'sim'
# The fallback's container (controls_odin1_nav scripts/run-sim.sh). It uses the
# same ROS domain, so arc refuses to start while it runs.
LEGACY_CONTAINERS = ('ultraviolet-sentry-sim',)
DOCKER_DIR = os.path.join(paths.REPO_ROOT, 'docker')
COMPOSE_FILE = os.path.join(DOCKER_DIR, 'compose.yaml')
VERSIONS_FILE = os.path.join(DOCKER_DIR, 'versions.env')
WORKSPACE = os.environ.get('ARC_WORKSPACE_DIR') or os.path.join(paths.REPO_ROOT, 'workspace')
BUILD_STAMP = '.arc-sim-source-built'
# Inside the container.
ENTRY = '/arc/docker/entry.sh'
RUNS_MOUNT = '/runs'
# The dependencies the container mounts, read-only, at /deps/<name>.
DEPS = {'CV_Detection': 'ARC_DEP_CV_DIR', 'controls_odin1_nav': 'ARC_DEP_CONTROLS_DIR'}
# Named spawns sim.launch.py knows as start:=red / start:=blue.
NAMED_STARTS = {('arc_2026_3v3', 'red_start'): 'red', ('arc_2026_3v3', 'blue_start'): 'blue',
                # WORLD_START_POSES in sim.launch.py: start:=red | blue follow the world.
                ('arc_2027_sentry_tournament', 'red_start'): 'red',
                ('arc_2027_sentry_tournament', 'blue_start'): 'blue',
                ('arc_2027_3v3', 'red_start'): 'red', ('arc_2027_3v3', 'blue_start'): 'blue'}
# autoaim_sim.launch.py's CAPTURE_POINT: the opponent's trajectory is laid out around it.
CAPTURE_POINT = (0.0, 0.0)
PLATE_TOPICS = [f'/aim_target/plate_{i}/pose' for i in range(4)]
# Production auto-aim nodes from CV_Detection. They must never subscribe to truth.
PRODUCTION_AIM_NODES = ('armor_tracker_node', 'armor_processor_node', 'aim_solver_node')
DEFAULT_MIN_RTF = 0.8
# A single ros2 CLI call (Python start-up plus discovery) takes 6-9 s in a
# loaded Mac Docker VM with the autonomy graph, and 27 s with Battle Practice in
# Match Autonomy (46 nodes, 8-CPU VM); probes bounded at 3-5 s never finish there.
MACOS_ROS_CLI_S = 45
# The production adapter's freshness limits are wall-clock time (time.monotonic).
# A Mac runs the world slower than real time and its Python nodes jitter, so it
# uses the largest value each limit accepts (the adapter rejects anything
# above): defaults 0.5 / 0.25 / 0.25 s. docs/MACOS.md lists this deviation.
MACOS_ADAPTER_TIMEOUTS = {'safety_cloud_timeout_s': 2.0, 'echo_timeout_s': 1.0,
                          'command_timeout_s': 0.5}


def ros_cli_s(seconds):
    """Timeout for one ros2 CLI call: unchanged on Linux, at least MACOS_ROS_CLI_S on a Mac."""
    return max(seconds, MACOS_ROS_CLI_S) if hostgpu.host_kind() == 'macos' else seconds
# A Mac's Docker VM has no GPU: sensors render on the CPU, and the auto-aim
# acceptance scenario measured 0.27 on a 6-CPU VM. There the floor only proves
# that simulation time advances; measure speed on a lab PC.
MACOS_MIN_RTF = 0.1


def default_min_rtf():
    return MACOS_MIN_RTF if hostgpu.host_kind() == 'macos' else DEFAULT_MIN_RTF


# ---------------------------------------------------------------- scenario shape

def sentry(scenario):
    return next(r for r in scenario['robots'] if r['type'] == 'sentry')


def opponent(scenario):
    return next((r for r in scenario['robots'] if r['type'] == 'opponent_4plate'), None)


def combined(scenario):
    """True when the scenario runs the combined (nav + auto-aim) launch."""
    return opponent(scenario) is not None


def capability_errors(scenario):
    errors = []
    if scenario['mode'] != 'free':
        errors.append(f'mode {scenario["mode"]} is not implemented yet; use mode: free')
    if 'gazebo_world' not in scenario['world_info']:
        errors.append(f'world {scenario["world"]} has no gazebo_world in scenarios/worlds.yaml')
    sentries = [r for r in scenario['robots'] if r['type'] == 'sentry']
    opponents = [r for r in scenario['robots'] if r['type'] == 'opponent_4plate']
    if len(sentries) != 1:
        errors.append(f'{len(sentries)} Sentries: the gazebo backend runs exactly one today '
                      '(multi-robot TF and Gazebo topic namespacing are not done)')
    if len(opponents) > 1:
        errors.append(f'{len(opponents)} opponents: the four-plate opponent\'s topics '
                      '(/aim_target/*) are global, so only one can exist today')
    for r in sentries:
        if r['control'] != 'stack':
            errors.append(f'{r["id"]}: control {r["control"]} is not supported for a Sentry; '
                          'use stack')
        if r['sensors']['aim_camera']:
            errors.append(f'{r["id"]}: aim_camera: no rendered camera follows the tracking '
                          'gimbal yet, and the real detector has no ROS image input (known gap)')
        if r['sensors']['odin1_lidar'] != r['sensors']['imu']:
            errors.append(f'{r["id"]}: odin1_lidar and imu are one device in this backend; '
                          'enable both or neither')
        if r['stack']['nav'] and (r['stack'].get('localization') != 'odin_emulated'
                or r['chassis'] != 'mcu' or not r['sensors']['odin1_lidar']
                or r.get('input') != 'nav'):
            errors.append('stack.nav requires odin_emulated, chassis mcu, Odin sensors, and input nav')
        if r['stack'].get('map'):
            if not r['stack']['nav']:
                errors.append('stack.map requires a navigation control mode')
            errors += savedmap.problems(r['stack']['map'])
            try:
                savedmap.container_path(r['stack']['map'])
            except savedmap.MapError as error:
                errors.append(str(error))
        if r.get('input') == 'nav' and not r['stack']['nav']:
            errors.append('input nav requires stack.nav and odin_emulated; select a navigation control mode')
        if r['stack']['detector'] != 'ground_truth':
            errors.append(f'{r["id"]}: detector: real is blocked on CV_Detection changes: a ROS '
                          'image camera backend (MR CV-1) and inference on the x86 simulator image '
                          '(CV-2 TensorRT 10, or CV-3); see docs/PARITY.md. Use detector: ground_truth')
        if r['stack'].get('localization', 'truth') not in ('truth', 'odin_emulated'):
            errors.append(f'{r["id"]}: localization: production is not built yet: it needs the '
                          'simulated TF tree restructured to the robot\'s (odom -> imu from Odin) '
                          'and an emulated Odin1 odometry; see docs/PARITY.md, "Production-shaped localization"')
        if r.get('input') == 'gamepad':
            errors.append(f'{r["id"]}: input: gamepad is blocked: the real operator path (DT7 '
                          'remote to the MCU) has no ROS mapping to reuse, and the image has no '
                          'joy package; see docs/PARITY.md, "Gamepad"')
        if r['stack']['autoaim'] and not opponents:
            errors.append(f'{r["id"]}: stack.autoaim needs a target: add an opponent_4plate')
        if r['stack']['autoaim'] and r['gimbal'] != 'tracking':
            errors.append(f'{r["id"]}: stack.autoaim with gimbal: fixed is not supported by '
                          'arc; use gimbal: tracking')
        if r['gimbal'] == 'tracking' and not r['stack']['autoaim']:
            errors.append(f'{r["id"]}: gimbal: tracking without stack.autoaim: nothing would '
                          'command the gimbal')
        if r.get('gimbal_transport') == 'serial' and r['gimbal'] != 'tracking':
            errors.append(f'{r["id"]}: gimbal_transport: serial requires gimbal: tracking')
        start = r['spawn'].get('launch_start')
        if start == 'auto' and not r['stack']['autoaim']:
            errors.append(f'{r["id"]}: spawn {r["spawn"]["name"]} is the auto-aim layout; '
                          'use it with stack.autoaim')
        if start == 'auto' and not r['spawn']['name'].startswith(r['team'] + '_'):
            errors.append(f'{r["id"]}: spawn {r["spawn"]["name"]} is the other team\'s layout')
    if scenario['run']['duration_s'] and not opponents:
        errors.append('run.duration_s is supported for Sentry + opponent scenarios only today '
                      '(the auto-aim launch ends the run); stop a lone Sentry with ./arc down')
    if scenario['run']['target_visibility'] != 'always' and not opponents:
        errors.append('run.target_visibility describes the opponent; this scenario has none')
    for r in sentries:
        if any(r['perception'].values()) and not r['stack']['autoaim']:
            errors.append(f'{r["id"]}: perception errors apply to the auto-aim detector; '
                          'enable stack.autoaim')
    faults = scenario.get('faults', {})
    if 'aim_command' in faults and not any(r['stack']['autoaim'] for r in sentries):
        errors.append('faults.aim_command delays aim_solution: it needs stack.autoaim')
    if 'camera' in faults and not any(r['sensors']['operator_camera'] for r in sentries):
        errors.append('faults.camera needs the camera on (sensors.operator_camera: true)')
    if any(k in faults for k in ('lidar', 'imu')) and not all(
            r['sensors']['odin1_lidar'] for r in sentries):
        errors.append('faults.lidar / faults.imu need the Odin1 on')
    for r in opponents:
        if abs(r['spawn']['yaw']) > 1e-9:
            errors.append(f'{r["id"]}: the opponent starts facing +X; its heading comes from '
                          'its motion, so spawn yaw must be 0')
    return errors


def _num(value):
    text = f'{value:.6f}'.rstrip('0').rstrip('.')
    return '0' if text in ('-0', '') else text


def _bool(value):
    return str(bool(value)).lower()


VIEWS_OF_A_RUN = ('visual', 'headless', 'gui')


def display(view='visual', foxglove=False):
    """(headless, rviz, foxglove) for the launch. How a run is watched is a
    launch option, never part of the scenario:

    visual:   Visual / Interactive, the default. Gazebo renders headless; the
              Gazebo GUI and RViz open on demand (./arc view, the dashboard).
    headless: Headless / Testing. Nothing can open a window (CI, SSH, the AGX).
    gui:      ./arc up --debug-gui: the Gazebo and RViz windows from the start.
    foxglove: a hidden developer option (./arc up --foxglove).
    """
    if view not in VIEWS_OF_A_RUN:
        raise ValueError(f'view must be one of {", ".join(VIEWS_OF_A_RUN)}, not {view!r}')
    if view == 'gui':
        return False, True, foxglove
    return True, False, foxglove


def needs_display(view):
    return view == 'gui'


def _start_args(scenario, robot):
    pose = robot['spawn']
    if pose.get('launch_start') == 'auto':
        return ['start:=auto']
    start = NAMED_STARTS.get((scenario['world'], pose.get('name')))
    if start:
        return [f'start:={start}']
    return ['start:=custom', f'x:={_num(pose["x"])}', f'y:={_num(pose["y"])}',
            f'yaw:={_num(pose["yaw"])}']


MOTION_ARGS = {'trajectory': 'trajectory', 'speed': 'speed', 'amplitude': 'amplitude',
               'frequency': 'frequency', 'spin_rate': 'spin_rate',
               'speed_scale': 'target_speed_scale', 'start_delay_s': 'start_delay_s'}


def launch(scenario, run_name='', view='visual', foxglove=False):
    """(package, launch file, arguments) for this scenario, arguments in a stable order."""
    robot = sentry(scenario)
    headless, rviz, foxglove = display(view, foxglove)
    args = [f'world:={scenario["world_info"]["gazebo_world"]}']
    if combined(scenario):
        args.append(f'team:={robot["team"]}')
    args += _start_args(scenario, robot)
    args += [f'headless:={_bool(headless)}', f'rviz:={_bool(rviz)}',
             f'foxglove:={_bool(foxglove)}',
             # enable_lidar is sim.launch.py's alias of with_odin1; both
             # launches pass it through.
             f'enable_lidar:={_bool(robot["sensors"]["odin1_lidar"])}']
    practice = robot['stack']['nav'] and scenario.get('autonomy_profile') == 'practice'
    camera = robot['sensors']['operator_camera'] and not practice
    if combined(scenario):
        args.append(f'with_camera:={_bool(camera)}')
    else:
        args.append(f'enable_camera:={_bool(camera)}')
    if robot['stack']['nav']:
        args.append('autonomy:=true')
        args.append('autonomy_profile:=' + scenario.get('autonomy_profile', 'validation'))
        if scenario.get('mapping_only'):
            args.append('profile_mapping_only:=true')
        if robot['stack'].get('map'):
            args.append('saved_map:=' + savedmap.container_path(robot['stack']['map']))
    # Opt-in, for every run started from this environment: the ROS /clock rate (sim.launch.py
    # ros_clock_hz). Unset: each launch's own default.
    clock_hz = os.environ.get('ARC_ROS_CLOCK_HZ', '').strip()
    if clock_hz:
        args.append(f'ros_clock_hz:={_num(float(clock_hz))}')
    # CAD mesh visuals on the Sentry (sim.launch.py cad_visuals; unset: auto). A Mac
    # renders sensors in software, where the ~900k-triangle CAD meshes slowed the
    # LiDAR world from 0.55 to 0.1 real time, so it defaults to the box visuals.
    # Collisions are boxes either way; ARC_CAD_VISUALS=true brings the meshes back.
    cad = os.environ.get('ARC_CAD_VISUALS', '').strip().lower()
    if not cad and hostgpu.host_kind() == 'macos':
        cad = 'false'
    if cad:
        if cad not in ('true', 'false', 'auto'):
            raise ValueError('ARC_CAD_VISUALS must be true, false or auto')
        args.append(f'cad_visuals:={cad}')
    if scenario['referee']['enabled']:
        args.append('referee_sim:=true')
    if scenario.get('control_mode') == 'full':
        args += ['behavior:=true', 'aim_gimbal:=true']
        if combined(scenario):
            # The production auto-aim chain already owns Type C and the gimbal.
            args.append('behavior_aim:=false')
    if robot.get('shooter'):
        args.append('shooter:=true')
    args.append(f'record:={_bool(scenario["metrics"]["bag"])}')
    if scenario['metrics']['bag'] and run_name:
        # A launch-time recording also goes into the run's folder.
        args.append(f'bag_dir:={RUNS_MOUNT}/{run_name}/bags/launch')
    # Only when it differs from the world's own 1.0, so a default scenario runs
    # exactly like a plain launch (no set_physics call at all).
    if scenario['time']['real_time_factor'] != 1.0:
        args.append(f'real_time_factor:={_num(scenario["time"]["real_time_factor"])}')
    if 'physics_hz' in scenario['time']:
        args.append(f'physics_step:={_num(1.0 / scenario["time"]["physics_hz"])}')
    if not combined(scenario):
        return 'sentry_sim', 'sim.launch.py', args + [
            a for a in hardware_launch_args(scenario) if not a.startswith('aim_command_topic')]
    target = opponent(scenario)
    args.append(f'gimbal_mode:={robot["gimbal"]}')
    if robot.get('gimbal_transport') == 'serial':
        args.append('gimbal_transport:=serial')
    for key, name in MOTION_ARGS.items():
        if key in target['motion']:
            value = target['motion'][key]
            args.append(f'{name}:={value if isinstance(value, str) else _num(value)}')
    offset = (target['spawn']['x'] - CAPTURE_POINT[0], target['spawn']['y'] - CAPTURE_POINT[1])
    if offset != (0.0, 0.0):
        args += [f'target_offset_x:={_num(offset[0])}', f'target_offset_y:={_num(offset[1])}']
    for key, value in robot['perception'].items():
        if value:
            args.append(f'{key}:={_num(value)}')
    args += hardware_launch_args(scenario)
    if scenario['run']['duration_s']:
        args.append(f'duration_s:={_num(scenario["run"]["duration_s"])}')
    if run_name:
        # The aim metrics CSVs go to this run's directory, not ~/sentry_autoaim_runs.
        args += [f'log_dir:={RUNS_MOUNT}/{run_name}/autoaim', f'run_label:={scenario["name"]}']
    return 'sentry_autoaim_sim', 'combined_sim.launch.py', args


def launch_args(scenario):
    return launch(scenario)[2]


# ---------------------------------------------------------------- Docker

def versions():
    out = {}
    with open(VERSIONS_FILE, encoding='utf-8') as handle:
        for line in handle:
            line = line.strip()
            if line and not line.startswith('#') and '=' in line:
                key, value = line.split('=', 1)
                out[key.strip()] = value.strip()
    return out


def partition(scenario):
    return f'arc_{scenario["ros"]["domain_id"]}' if scenario else 'arc_42'


def compose_env(scenario=None):
    """Every ${...} docker/compose.yaml reads. Absolute paths."""
    v = versions()
    env = {
        'ARC_BUILD_JOBS': hostgpu.build_jobs(),
        'ARC_UID': str(os.getuid()), 'ARC_GID': str(os.getgid()),
        'SIM_BASE_IMAGE': v['SIM_BASE_IMAGE'], 'ROS_GZ_VERSION': v['ROS_GZ_VERSION'],
        'ARC_WORKSPACE': os.path.abspath(WORKSPACE),
        'ARC_REPO': paths.REPO_ROOT, 'ARC_RUNS': os.path.abspath(paths.RUNS_DIR),
        'ARC_ROS_DOMAIN_ID': str(scenario['ros']['domain_id'] if scenario else 42),
        'ARC_GZ_PARTITION': partition(scenario),
    }
    for dep, var in DEPS.items():
        env[var] = os.path.abspath(paths.dep(dep))
    return env


def compose(dock_env, gpu_file=None):
    """argv prefix for `docker compose` with ArcSim's files. dock_env is the
    Docker argv prefix that already carries compose_env()."""
    argv = dock_env + ['compose', '-f', COMPOSE_FILE]
    if gpu_file:
        argv += ['-f', gpu_file]
    return argv


def built():
    """Whether compiled ArcSim packages match the current checkout.

    Python, launch and XML files use the symlink install directly. C/C++ and
    CMake changes need colcon again after a branch switch or local edit.
    """
    setup = os.path.join(WORKSPACE, 'install', 'setup.bash')
    package = os.path.join(WORKSPACE, 'install', 'sentry_autoaim_sim')
    stamp = os.path.join(WORKSPACE, BUILD_STAMP)
    if not (os.path.isfile(setup) and os.path.isdir(package) and os.path.isfile(stamp)):
        return False
    built_at = os.path.getmtime(stamp)
    compiled = {'.c', '.cc', '.cpp', '.cxx', '.h', '.hh', '.hpp', '.hxx'}
    for package_name in ('sentry_sim', 'sentry_autoaim_sim'):
        root = os.path.join(paths.SIMULATION_DIR, package_name)
        for directory, _subdirs, files in os.walk(root):
            for name in files:
                if (name in ('CMakeLists.txt', 'package.xml')
                        or os.path.splitext(name)[1] in compiled):
                    if os.path.getmtime(os.path.join(directory, name)) > built_at:
                        return False
    return True


def missing_deps():
    return [dep for dep in DEPS if not os.path.isdir(paths.dep(dep))]


def host_dirs():
    """Directories the container writes to; created first so they are the user's."""
    return [os.path.join(WORKSPACE, d) for d in ('build', 'install', 'log')] + [paths.RUNS_DIR]


def prepare_commands(dock_env, image_present, workspace_built, gpu_file=None, shooter=False):
    """Steps still needed before a run: build the image, then the workspace."""
    steps = []
    if not image_present:
        steps.append(compose(dock_env, gpu_file) + ['build', SERVICE])
    if not workspace_built or not image_present:
        steps.append(compose(dock_env, gpu_file) + ['run', '--rm', '--no-deps', SERVICE, 'build']
                     + (['--shooter'] if shooter else []))
    return steps


def test_command(dock_env, gpu_file=None):
    """Both simulator packages' unit tests, in the image (no Gazebo, no ROS graph)."""
    return compose(dock_env, gpu_file) + ['run', '--rm', '--no-deps', SERVICE, 'test']


X11_SOCKETS = '/tmp/.X11-unix'


def start_command(scenario, dock_env, gpu_file=None, run_name='', view='visual',
                  foxglove=False, display=None):
    """display: the host's DISPLAY (default: this process's). A visual run gets
    it, so windows can open later (./arc view gazebo|rviz) although Gazebo
    starts headless; nothing draws until one is asked for. A headless run never
    gets it, so no window can open."""
    package, launch_file, args = launch(scenario, run_name, view, foxglove)
    display = os.environ.get('DISPLAY', '') if display is None else display
    argv = compose(dock_env, gpu_file) + ['run', '--rm', '--name', CONTAINER]
    if hostgpu.host_kind() == 'macos':
        # XQuartz over TCP (hostgpu.container_display); there is no socket to share.
        inner = hostgpu.container_display(display)
        if inner and view != 'headless':
            argv += ['--env', f'DISPLAY={inner}']
    elif display and view != 'headless' and (needs_display(view) or os.path.isdir(X11_SOCKETS)):
        argv += ['--env', f'DISPLAY={display}',
                 '--volume', f'{X11_SOCKETS}:{X11_SOCKETS}:rw']
    return argv + [SERVICE, 'ros2', 'launch', package, launch_file] + args


VIEWS = ('gazebo', 'rviz')
# pgrep -f patterns. The bracket keeps a pattern from matching the shell that
# runs pgrep, whose own command line contains the script text.
VIEW_PATTERNS = {'gazebo': '[g]z sim -g', 'rviz': '[r]viz2 -d'}
SERVER_PATTERN = '[ ]-s .*[.]sdf'


# macOS: each window gets its own virtual display and VNC port in the container
# (stream_relay carries the port to the Mac). Fixed numbers: one run at a time.
VNC_DISPLAYS = {'rviz': (91, 5901), 'gazebo': (92, 5902)}
VNC_SCREEN = '1600x1000x24'


def vnc_display_shell(which, password):
    """Start (or restart) the virtual display, window manager and VNC server for a view.

    matchbox makes the window fill the display. x11vnc restarts on every call so
    the password always matches the one ./arc just generated. As in view_shell,
    program names go through variables so the script never matches its own pgrep."""
    number, port = VNC_DISPLAYS[which]
    display = f':{number}'
    xvfb, wm, vnc = (shlex.quote(p) for p in (f'[X]vfb {display} ',
                                              f'[m]atchbox-window-manager -display {display}',
                                              f'[x]11vnc -display {display} '))
    return ('X=Xvfb; M=matchbox-window-manager; V=x11vnc; '
            f'if ! pgrep -f -- {xvfb} >/dev/null; then '
            f'rm -f /tmp/.X{number}-lock /tmp/.X11-unix/X{number}; '
            f'nohup $X {display} -screen 0 {VNC_SCREEN} -nolisten tcp >/tmp/arc_xvfb{number}.log 2>&1 </dev/null & '
            f'for i in $(seq 50); do [[ -e /tmp/.X11-unix/X{number} ]] && break; sleep 0.1; done; fi; '
            f'if ! pgrep -f -- {wm} >/dev/null; then '
            f'nohup $M -display {display} -use_titlebar no >/tmp/arc_wm{number}.log 2>&1 </dev/null & fi; '
            f'pkill -f -- {vnc}; sleep 0.3; '
            f'$V -display {display} -rfbport {port} -localhost -passwd {shlex.quote(password)} '
            f'-forever -shared -noxdamage -quiet -bg -o /tmp/arc_vnc{number}.log >/dev/null 2>&1 '
            '|| { echo "the VNC server did not start"; exit 1; }; '
            f'export DISPLAY={display}; ')


def view_shell(scenario, which, log_path, vnc_password=None):
    """Open the Gazebo GUI or RViz on the running (possibly headless) world.

    Gazebo: a second `gz sim -g`, as sim.launch.py starts it, with the same
    GZ_SIM_RESOURCE_PATH as the running server, read from that process: the
    auto-aim launch adds a temporary directory for the opponent's models, so
    the value cannot be rebuilt here. RViz: the run's own config.
    The program names are spelled through variables so the script text never
    matches VIEW_PATTERNS itself.
    """
    if which == 'gazebo':
        command = (f'pid=$(pgrep -f -- {shlex.quote(SERVER_PATTERN)} | head -n 1); '
                   '[[ -n "$pid" ]] || { echo "no Gazebo server is running"; exit 1; }; '
                   'export "$(tr "\\0" "\\n" < /proc/$pid/environ | grep ^GZ_SIM_RESOURCE_PATH=)"; '
                   'g=gz; exec $g sim -g --gui-config '
                   '"$(ros2 pkg prefix sentry_sim)/share/sentry_sim/config/gui.config"')
    else:
        package, config = (('sentry_autoaim_sim', 'combined.rviz') if combined(scenario)
                           else ('sentry_sim', 'mapping.rviz' if scenario.get('mapping_only') else
                                 'navigation.rviz' if sentry(scenario)['stack']['nav'] else 'sentry.rviz'))
        # A copy: the workspace is a symlink install, so RViz saving its config
        # on close would otherwise write into the repository's source file.
        # Newly added layouts are immediately available through the source mount;
        # a symlink install only discovers new files during a workspace rebuild.
        layout_source = (f'/arc/simulation/{package}/rviz/{config}'
                         if config in ('navigation.rviz', 'mapping.rviz') else
                         f'$(ros2 pkg prefix {package})/share/{package}/rviz/{config}')
        command = (f'cp "{layout_source}" '
                   f'/tmp/arc_view_{config} || exit 1; '
                   + (f"sed -i 's/Fixed Frame: odom/Fixed Frame: map/' /tmp/arc_view_{config}; "
                      if sentry(scenario)['stack']['nav'] else '') +
                   f'r=rviz2; exec ros2 run $r $r -d /tmp/arc_view_{config} '
                   '--ros-args -p use_sim_time:=true')
    pattern = shlex.quote(VIEW_PATTERNS[which])
    # Wait until the window's process is up or its launcher has died: one ros2
    # CLI call alone takes several seconds in a Mac's Docker VM.
    return ((vnc_display_shell(which, vnc_password) if vnc_password else '') +
            f'if pgrep -f -- {pattern} >/dev/null; then echo "already open"; exit 0; fi; '
            f'nohup bash -c {shlex.quote(command)} >{shlex.quote(log_path)} 2>&1 </dev/null & '
            'launcher=$!; for i in $(seq 60); do sleep 0.5; '
            f'pgrep -f -- {pattern} >/dev/null && {{ echo opened; exit 0; }}; '
            'kill -0 $launcher 2>/dev/null || break; done; '
            'kill -0 $launcher 2>/dev/null && { echo opened; exit 0; }; '
            f'echo "it exited at once:"; tail -n 5 {shlex.quote(log_path)}; exit 1')


def views_open_shell():
    """Print the open views, one name per line."""
    return '; '.join(f'pgrep -f -- {shlex.quote(p)} >/dev/null && echo {name}'
                     for name, p in VIEW_PATTERNS.items()) + '; true'


def _string_constant(path, name):
    import ast
    with open(path, encoding='utf-8') as handle:
        tree = ast.parse(handle.read())
    for node in tree.body:
        if isinstance(node, ast.Assign) and any(
                isinstance(t, ast.Name) and t.id == name for t in node.targets):
            return ast.literal_eval(node.value)
    return None


def controller_help(scenario):
    """The controller's own key help, read from its source, so it lives in one
    place: control.py HELP for Sentry + opponent, drive_teleop.py's "Keys"
    block for a lone Sentry."""
    import ast
    if combined(scenario):
        text = _string_constant(os.path.join(paths.SIMULATION_DIR, 'sentry_autoaim_sim',
                                             'sentry_autoaim_sim', 'control.py'), 'HELP')
        return text.strip() if text else controller_keys(scenario)
    path = os.path.join(paths.SIMULATION_DIR, 'sentry_sim', 'scripts', 'drive_teleop.py')
    with open(path, encoding='utf-8') as handle:
        doc = ast.get_docstring(ast.parse(handle.read())) or ''
    if '\nKeys\n' not in doc:
        return controller_keys(scenario)
    block = doc.split('\nKeys\n', 1)[1].split('\n\n', 1)[0]
    return 'Keys (the Sentry)\n' + block


def required_topics(scenario):
    robot = sentry(scenario)
    names = ['/clock', '/robot/odometry', '/joint_states', '/tf']
    if robot['stack']['nav']:
        names += ['/odin1/odometry_highfreq', '/map']
        if not scenario.get('mapping_only'):
            names += ['/odin1/cloud_obstacles_host_time']
        else:
            names += ['/mapping/occupancy']
        if scenario.get('control_mode') == 'full' or scenario.get('autonomy_profile') != 'practice':
            names += ['/mission/state']
    if robot['sensors']['odin1_lidar']:
        names += ['/odin1/cloud_raw', '/odin1/imu']
    if robot['sensors']['operator_camera'] and not (
            robot['stack']['nav'] and scenario.get('autonomy_profile') == 'practice'):
        names += ['/camera/image']
    if combined(scenario):
        names += PLATE_TOPICS + ['/detector/armors', '/aim_solution', '/gimbal/attitude']
    if scenario['referee']['enabled']:
        names += ['/game_status', '/robot_status']
    return names


def _echo_once(topic, timeout, msg_type=None):
    return (f'timeout {timeout} ros2 topic echo --once {shlex.quote(topic)}'
            + (f' {msg_type}' if msg_type else '') + ' >/dev/null')


# Readiness gates are wall-clock budgets around Python ros2 CLI calls. In a Mac
# Docker VM each call takes 6-9 s and the world runs slower than real time, so
# the plates gate (four echoes in a row) missed its 60 s. macOS doubles every
# gate's budget and each `timeout N ros2 ...` inside it; other hosts are unchanged.
MACOS_GATE_SCALE = 2
_ROS_CALL_TIMEOUT = re.compile(r'\btimeout (\d+) ros2 ')


def gates(scenario):
    """Readiness gates, in order: (name, shell command run in the container, timeout s).

    Each must exit 0. They prove the world is up and data flows, not just that
    a process started.
    """
    out = _gates(scenario)
    if hostgpu.host_kind() != 'macos':
        return out
    scale = MACOS_GATE_SCALE
    return [(name, _ROS_CALL_TIMEOUT.sub(lambda m: f'timeout {int(m.group(1)) * scale} ros2 ', shell),
             timeout * scale) for name, shell, timeout in out]


def _gates(scenario):
    robot = sentry(scenario)
    topics = ' '.join(shlex.quote(t) for t in required_topics(scenario))
    out = [
        ('clock', _echo_once('/clock', 120, 'rosgraph_msgs/msg/Clock'), 150),
        ('topics', 'for i in $(seq 90); do list=$(ros2 topic list); '
                   f'ok=1; for t in {topics}; do grep -qx "$t" <<<"$list" || ok=0; done; '
                   '[[ $ok == 1 ]] && exit 0; sleep 1; done; '
                   f'for t in {topics}; do grep -qx "$t" <<<"$list" || echo "missing: $t"; '
                   'done; exit 1', 120),
        ('odometry', _echo_once('/robot/odometry', 30, 'nav_msgs/msg/Odometry'), 45),
    ]
    if robot.get('shooter'):
        # The same lookup as `ros2 pkg prefix`, without the ROS CLI: one Python ros2
        # call took longer than this gate's 10 s in a Mac Docker VM.
        out.append(('shooter_library',
                    'for p in ${AMENT_PREFIX_PATH//:/ }; do '
                    'test -f "$p/lib/libProjectileShooter.so" && exit 0; done; '
                    'echo "Optional shooter is not built: run ./arc check --hardware"; exit 1', 10))
    if robot['sensors']['odin1_lidar']:
        out.append(('lidar', 'timeout 30 ros2 topic echo --once --field header /odin1/cloud_raw '
                             'sensor_msgs/msg/PointCloud2 >/dev/null', 45))
    if robot['stack']['nav']:
        # One `ros2 lifecycle get` takes 6-9 s in a loaded Mac Docker VM (Python
        # start-up and discovery), so 5 s attempts never finish there.
        mac = hostgpu.host_kind() == 'macos'
        attempts, probe, budget = (5, ros_cli_s(5), 150) if mac else (12, 5, 90)
        if robot['stack'].get('map'):
            tries, wait = (6, 150) if mac else (30, 45)
            out.append(('Odin localized',
                        f'for i in $(seq {tries}); do timeout {ros_cli_s(2)} ros2 topic echo --once --field data '
                        '/odin1/localization_source std_msgs/msg/String 2>/dev/null | '
                        'grep -q "LOCALIZED:" && exit 0; sleep 1; done; exit 1', wait))
        out.append(('autonomy map', _echo_once('/map', 90, 'nav_msgs/msg/OccupancyGrid'), 100))
        if not scenario.get('mapping_only'):
            # A lost service response can leave ros2 lifecycle waiting forever.
            # Bound each attempt so discovery / transport failures can retry.
            out.append(('Nav2 active', f'for i in $(seq {attempts}); do timeout -k 1 {probe} ros2 lifecycle get /controller_server 2>/dev/null | grep -Fxq "active [3]" && exit 0; sleep 1; done; echo "controller_server did not report active"; exit 1', budget))
    if combined(scenario):
        visibility = scenario['run']['target_visibility']
        # The four echoes run at once: one after another, four Python ros2 CLI
        # start-ups (6-9 s each in a Mac VM) used up the whole budget.
        echoes = [_echo_once(t, 30, 'nav_msgs/msg/Odometry') for t in PLATE_TOPICS]
        out.append(('plates', ' '.join(f'{e} & p{i}=$!;' for i, e in enumerate(echoes))
                    + ' ' + ' && '.join(f'wait $p{i}' for i in range(len(echoes))), 60))
        # The pipeline's first output proves it runs end to end. An opponent that
        # hides takes longer to appear; one that is never visible produces none.
        if visibility != 'never':
            wait = 45 if visibility == 'always' else 120
            out += [('detections', _echo_once('/detector/armors', wait), wait + 15),
                    ('aim_solution',
                     f'timeout {wait} ros2 topic echo --once --filter "m.has_solution" '
                     '/aim_solution cv_auto_aim_interfaces/msg/AimSolution >/dev/null', wait + 15)]
        out.append(('gimbal', _echo_once('/gimbal/attitude', 30), 45))
    return out


def exec_command(docker, shell, interactive=False):
    """Run a shell command in the running container, in the built workspace."""
    return docker + ['exec'] + (['-it'] if interactive else []) + [
        CONTAINER, ENTRY, 'bash', '-c', shell]


def stop_command(docker):
    # Started with `compose run --rm`, so stopping it also removes it.
    return docker + ['stop', '--time', '10', CONTAINER]


def truth_topic_prefixes():
    """Namespaces of the simulator's global truth and validation topics, from
    the contract: /sim/, /aim_target/ and /aim/. Nothing in them is a real
    robot's output, so no production node may subscribe to any of them."""
    return sorted({'/' + topic['name'].split('/')[1] + '/'
                   for topic in contract.load()['topics']
                   if topic['role'] in ('truth', 'validation') and topic['scope'] == 'global'})


def production_nodes(scenario=None):
    """The production nodes this scenario runs (their subscriptions are checked)."""
    nodes = list(PRODUCTION_AIM_NODES) if scenario is None or combined(scenario) else []
    if scenario is not None and sentry(scenario).get('chassis') == 'mcu':
        nodes.append('mcu_velocity_adapter')
    if scenario is not None and sentry(scenario).get('gimbal_transport') == 'serial':
        nodes.append('stm32_serial_bridge_node')
    return nodes


def truth_isolation_shell(nodes=None):
    """Fail if a production node subscribes to a truth or validation topic."""
    prefixes = ' '.join(shlex.quote(p) for p in truth_topic_prefixes())
    nodes = ' '.join(PRODUCTION_AIM_NODES if nodes is None else nodes)
    return ('fail=0; for n in ' + nodes + '; do '
            'info=$(ros2 node info "/$n" 2>/dev/null) || { echo "FAIL $n is not running"; '
            'fail=1; continue; }; '
            'subs=$(sed -n "/Subscribers:/,/Publishers:/p" <<<"$info" | sed -n "s/^ *\\(\\/[^:]*\\):.*/\\1/p"); '
            'bad=""; for t in $subs; do for p in ' + prefixes + '; do '
            '[[ "$t" == "$p"* ]] && bad="$bad $t"; done; done; '
            'if [[ -n "$bad" ]]; then echo "FAIL $n subscribes to truth:$bad"; fail=1; '
            'else echo "PASS $n subscribes to no truth topic ($(wc -w <<<"$subs") subscriptions)"; fi; '
            'done; exit $fail')


# ---------------------------------------------------------------- hardware layer (P2)

# The production chassis adapter, run unchanged from the pinned controls checkout.
ADAPTER_DIR = '/deps/controls_odin1_nav/ros_ws/src/ultraviolet_odin1_nav/scripts'
MCU_LINK = '/tmp/arc_mcu_radar'
VMCU_OUT = '/arc/vmcu/cmd_vel'
FAULT_CMD_IN = '/arc/faults/cmd_vel'
# Fault channels whose source the simulator must publish under /arc/raw instead.
RAW_SENSOR_TOPICS = {'lidar': '/odin1/cloud_raw', 'imu': '/odin1/imu',
                     'odometry': '/robot/odometry', 'camera': '/camera/image'}
# Deviation of chassis: mcu from the robot, recorded in contract/parity.yaml.
ADAPTER_OVERRIDES = {'device': MCU_LINK, 'safety_cloud_topic': '/odin1/cloud_raw'}


def adapter_defaults():
    """The production adapter's declared parameter defaults, read from its source
    (the virtual MCU must use the same signs and scale the adapter uses)."""
    import ast
    path = os.path.join(paths.dep('controls_odin1_nav'), 'ros_ws', 'src', 'ultraviolet_odin1_nav',
                        'scripts', 'mcu_velocity_adapter.py')
    try:
        with open(path, encoding='utf-8') as handle:
            tree = ast.parse(handle.read())
    except OSError:
        raise RuntimeError(f'chassis: mcu needs the production adapter, which is not at {path}. '
                           'Run ./arc bootstrap (controls_odin1_nav at its pin).') from None
    out = {}
    for node in ast.walk(tree):
        if (isinstance(node, ast.Call) and getattr(node.func, 'attr', '') == 'declare_parameter'
                and len(node.args) == 2):
            try:
                out[ast.literal_eval(node.args[0])] = ast.literal_eval(node.args[1])
            except ValueError:
                pass
    return out


def hardware_launch_args(scenario):
    """Launch arguments for the chassis mode and the fault layer; none by default,
    so a scenario without them launches exactly as before."""
    robot, faults = sentry(scenario), scenario['faults']
    args = []
    if 'chassis_command' in faults:
        args.append(f'chassis_cmd_topic:={FAULT_CMD_IN}')
    elif robot['chassis'] == 'mcu':
        args.append(f'chassis_cmd_topic:={VMCU_OUT}')
    raw = [topic for channel, topic in RAW_SENSOR_TOPICS.items() if channel in faults]
    if raw:
        args.append('raw_sensor_topics:=' + ','.join(raw))
    if 'aim_command' in faults:
        args.append('aim_command_topic:=/arc/faults/aim_solution')
    return args


def _service_shell(name, pattern, command, log, probe=None, wait_s=30):
    """Start a long-running ArcSim/production process in the container (once) and
    wait until it is up (probe, or the process still running after 2 s)."""
    check = probe or f'pgrep -f -- {shlex.quote(pattern)} >/dev/null'
    return (f'if pgrep -f -- {shlex.quote(pattern)} >/dev/null; then echo "{name} already running"; exit 0; fi; '
            f'nohup bash -c {shlex.quote(command)} >{shlex.quote(log)} 2>&1 </dev/null & '
            f'for i in $(seq {int(wait_s * 4)}); do sleep 0.25; {check} && {{ echo "{name} up"; exit 0; }}; '
            f'pgrep -f -- {shlex.quote(pattern)} >/dev/null || break; done; '
            f'echo "{name} did not come up:"; tail -n 8 {shlex.quote(log)}; exit 1')


def services(scenario, run_name):
    """ArcSim hardware-layer processes for this scenario, as {'early': [...],
    'late': [...]} of (name, shell). early: right after the container is up (the
    fault relay carries sensor topics the readiness gates read). late: after the
    world is ready (the virtual MCU, then the unchanged production adapter)."""
    robot, faults = sentry(scenario), scenario['faults']
    out = {'early': [], 'late': []}
    log = lambda name: f'{RUNS_MOUNT}/{run_name}/{name}.log'  # noqa: E731
    if faults:
        source = VMCU_OUT if robot['chassis'] == 'mcu' else '/cmd_vel'
        command = ('r=fault_relay; exec python3 /arc/simulation/arc_hardware/$r.py '
                   f'--config {shlex.quote(json_dumps(faults))} --chassis-source {source}')
        out['early'].append(('fault relay', _service_shell(
            'fault relay', '[f]ault_relay[.]py', command, log('fault_relay'))))
    # Mapping is stationary on the physical robot. It needs the Odin output and
    # production map pipeline, but not the command/safety chain used to drive.
    if robot['chassis'] == 'mcu' and not scenario.get('mapping_only'):
        d = adapter_defaults()
        signs = lambda *keys: ','.join(_num(d[k]) for k in keys)  # noqa: E731
        vmcu = ('v=virtual_mcu; exec python3 /arc/simulation/arc_hardware/$v.py '
                f'--protocol-dir {ADAPTER_DIR} --link {MCU_LINK} --out {VMCU_OUT} '
                f'--wire-signs={signs("wire_vx_sign", "wire_vy_sign", "wire_wz_sign")} '
                f'--echo-signs={signs("echo_vx_sign", "echo_vy_sign", "echo_wz_sign")} '
                f'--angular-scale {_num(d["firmware_angular_command_scale"])}')
        out['late'].append(('virtual MCU', _service_shell(
            'virtual MCU', '[v]irtual_mcu[.]py', vmcu, log('virtual_mcu'),
            probe=f'test -e {MCU_LINK}')))
        settings = dict(ADAPTER_OVERRIDES)
        if os.environ.get('ARC_DEV_MAX_LINEAR_SPEED'):
            settings['max_linear_speed'] = float(os.environ['ARC_DEV_MAX_LINEAR_SPEED'])
        if robot['stack']['nav']:
            settings.update(safety_cloud_topic='/odin1/cloud_obstacles_host_time', use_sim_time='true')
        if hostgpu.host_kind() == 'macos':
            settings.update(MACOS_ADAPTER_TIMEOUTS)
        overrides = ' '.join(f'-p {k}:={v}' for k, v in settings.items())
        adapter = (f'a=mcu_velocity_adapter; exec python3 {ADAPTER_DIR}/$a.py --ros-args {overrides}')
        healthy = (f'timeout {ros_cli_s(3)} ros2 topic echo --once /mcu/bridge_healthy std_msgs/msg/Bool '
                   '2>/dev/null | grep -q "data: true"')
        out['late'].append(('production MCU adapter', _service_shell(
            'production MCU adapter', '[m]cu_velocity_adapter[.]py', adapter,
            log('mcu_velocity_adapter'), probe=healthy, wait_s=40)))
    return out


def json_dumps(value):
    import json
    return json.dumps(value, separators=(',', ':'), sort_keys=True)


# ---------------------------------------------------------------- dashboard bridge

# The ArcSim dashboard bridge (simulation/arc_dashboard): read-only, in the
# container, on 127.0.0.1 (host networking). ARC_BRIDGE_PORT is for tests.
BRIDGE_PORT = int(os.environ.get('ARC_BRIDGE_PORT', '8767'))
BRIDGE_PATTERN = '[d]ashboard_bridge[.]py'


def bridge_start_shell(run_name, port=None, shooter=False, autonomy=False, referee=False,
                       match_autonomy=False):
    """Start the dashboard bridge in the running container and wait until it
    answers. The script names the program through a variable so its own text
    never matches BRIDGE_PATTERN."""
    port = BRIDGE_PORT if port is None else port
    log = shlex.quote(f'{RUNS_MOUNT}/{run_name}/dashboard_bridge.log')
    probe = (f'python3 -c "import urllib.request; urllib.request.urlopen('
             f"'http://127.0.0.1:{port}/health', timeout=1)\"")
    return (f'if pgrep -f -- {shlex.quote(BRIDGE_PATTERN)} >/dev/null; then echo "already running"; '
            'exit 0; fi; '
            f'b=dashboard_bridge; nohup python3 /arc/simulation/arc_dashboard/$b.py --port {port} '
            f'--eval-csv {shlex.quote(f"{RUNS_MOUNT}/{run_name}/eval.csv")} '
            + ('--shooter ' if shooter else '') + ('--autonomy ' if autonomy else '')
            + ('--referee ' if referee else '') +
            ('--match-autonomy ' if match_autonomy else '') +
            f'>{log} 2>&1 </dev/null & '
            f'for i in $(seq 60); do {probe} 2>/dev/null && {{ echo started; exit 0; }}; sleep 0.25; done; '
            f'echo "the dashboard bridge did not answer:"; tail -n 5 {log}; exit 1')


TARGET_DRIVER = '/aim_target_driver'


def gt_detections_shell():
    """Projection regression with a still opponent, then resume its trajectory.

    The detector uses camera TF and panel poses at a shared source timestamp.
    Holding the target still retains the strict 0.01-pixel geometry baseline;
    the hardware verification's separate moving phase checks feedback timing.
    """
    check = ' '.join(shlex.quote(a) for a in [
        'ros2', 'run', 'sentry_autoaim_sim', 'check_gt_detections.py',
        '--plate-topics', ','.join(PLATE_TOPICS)])
    return (f'ros2 param set {TARGET_DRIVER} paused true >/dev/null || exit 1; '
            f"trap 'ros2 param set {TARGET_DRIVER} paused false >/dev/null' EXIT; "
            'echo "opponent paused for this check (it resumes afterwards)"; '
            f'{check}')


def check_commands(scenario, docker, run_dir=None, min_rtf=None):
    """The checkers, as (name, argv). Each passes on exit code 0."""
    import sys
    robot = sentry(scenario)
    data = contract.load()
    smoke = ['ros2', 'run', 'sentry_sim', 'smoke_check.py',
             '--min-rtf', _num(default_min_rtf() if min_rtf is None else min_rtf)]
    if not robot['sensors']['odin1_lidar']:
        # smoke_check.py's defaults assume the Odin1; give it the reduced set.
        for topic, hz in data['smoke_rates'].items():
            if not topic.startswith('/odin1/'):
                smoke += ['--rate', f'{topic}={_num(hz)}']
        for parent, child in data['smoke_tf_edges']:
            if 'odin1' not in parent + child and child not in ('lidar', 'imu'):
                smoke += ['--tf', f'{parent}:{child}']
    # With the Odin1 on, smoke_check picks its TF edges itself: the auto-aim
    # gimbal tree (gimbal_yaw_link) when it sees one, else the fixed one.

    def in_container(argv):
        return exec_command(docker, ' '.join(shlex.quote(a) for a in argv))

    out = [('smoke', in_container(smoke))]
    if robot['sensors']['odin1_lidar']:
        out += [('odin1_cloud', in_container(['ros2', 'run', 'sentry_sim', 'check_odin1_cloud.py'])),
                ('interfaces_stopped', in_container(['ros2', 'run', 'sentry_sim',
                                                     'check_part2_interfaces.py', '--mode', 'stopped']))]
    if combined(scenario):
        visibility = scenario['run']['target_visibility']
        skipped = dict(skipped_checks(scenario))
        target = ['ros2', 'run', 'sentry_autoaim_sim', 'check_robot_target.py']
        if not robot['sensors']['odin1_lidar']:
            target += ['--min-points', '0']
        if 'robot_target' not in skipped:
            out.append(('robot_target', in_container(target)))
        if visibility == 'never':
            # Occluded: the ideal detector must publish nothing at all.
            out.append(('gt_detections', in_container([
                'ros2', 'run', 'sentry_autoaim_sim', 'check_gt_detections.py', '--expect-none',
                '--plate-topics', ','.join(PLATE_TOPICS)])))
        elif 'gt_detections' not in skipped:
            out.append(('gt_detections', exec_command(docker, gt_detections_shell())))
        out.append(('truth_isolation', exec_command(docker, truth_isolation_shell(
            production_nodes(scenario)))))
        if run_dir and 'aim_metrics' not in skipped:
            out.append(('aim_metrics', [sys.executable, '-m', 'arc_sim.checks', 'aim-csv',
                                        os.path.join(run_dir, 'autoaim')]))
    return out


def skipped_checks(scenario):
    """(check, reason) for checks this scenario cannot pass by design. They are
    reported as skipped, never run with a looser limit."""
    if not combined(scenario):
        return []
    out = []
    visibility = scenario['run']['target_visibility']
    perception = sentry(scenario)['perception']
    if visibility == 'intermittent':
        reason = ('the opponent hides by design (target_visibility: intermittent); a fixed '
                  'window can land while it is hidden')
        out += [('robot_target', reason), ('gt_detections', reason)]
    elif visibility == 'never':
        out += [('robot_target', 'the opponent is occluded by design; gt_detections '
                                 '--expect-none checks that instead'),
                ('aim_metrics', 'no aim solutions are expected while the opponent is occluded')]
    elif perception['position_noise_m'] or perception['angle_noise_deg']:
        out.append(('gt_detections', 'perception noise is injected on purpose; the 0.01 px '
                                     'comparison holds only for ideal detections'))
    return out


# ---------------------------------------------------------------- resets

def world_name(scenario):
    """The <world name=...> in the scenario's world file (Gazebo service paths use it)."""
    import xml.etree.ElementTree as ET
    path = os.path.join(paths.SIMULATION_DIR, 'sentry_sim', 'worlds',
                        scenario['world_info']['gazebo_world'] + '.sdf')
    return ET.parse(path).getroot().find('world').get('name')


TARGET_RESET = (f'timeout {ros_cli_s(15)} ros2 service call {TARGET_DRIVER}/reset_target '
                'std_srvs/srv/Trigger | grep -q "success=True" && echo "opponent back at its spawn"')
STOP_SENTRY = (f"timeout {ros_cli_s(5)} ros2 topic pub --times 10 --rate 20 /cmd_vel geometry_msgs/msg/Twist '{{}}' "
               '>/dev/null')
# Spawn height, as sim.launch.py's spawn_sentry (-z 0.05): it settles onto the floor.
SPAWN_Z = 0.05


def reset_target_shell(scenario):
    """The opponent back to its spawn pose and trajectory phase 0, through its
    own driver's service (what the controller's R key does)."""
    if not combined(scenario):
        return None
    return TARGET_RESET


def reset_robots_shell(scenario):
    """The Sentry back to its spawn pose, and the opponent too.

    Not a Gazebo world reset: that also resets simulation time, which desyncs
    the aim stack and its scoring (Veer's controller help). Instead: command
    the Sentry to stop, teleport it with Gazebo's set_pose service, command
    stop again, and reset the opponent through its driver. Simulation time
    keeps running; the aim stack sees one jump in the Sentry's pose.
    """
    robot = sentry(scenario)
    pose = robot['spawn']
    qz, qw = math.sin(pose['yaw'] / 2.0), math.cos(pose['yaw'] / 2.0)
    request = (f'name: "{robot.get("namespace") or "sentry"}", '
               f'position: {{x: {pose["x"]:.4f}, y: {pose["y"]:.4f}, z: {SPAWN_Z}}}, '
               f'orientation: {{x: 0, y: 0, z: {qz:.6f}, w: {qw:.6f}}}')
    steps = [f'{STOP_SENTRY} || {{ echo "could not command the Sentry to stop"; exit 1; }}',
             'sleep 1',
             f'gz service -s /world/{world_name(scenario)}/set_pose --reqtype gz.msgs.Pose '
             f'--reptype gz.msgs.Boolean --timeout 3000 --req {shlex.quote(request)} '
             '| grep -q "data: true" || { echo "Gazebo refused set_pose"; exit 1; }',
             f'{STOP_SENTRY} || {{ echo "could not command the Sentry to stop"; exit 1; }}',
             'echo "Sentry back at its spawn"']
    if combined(scenario):
        steps.append(f'{TARGET_RESET} || {{ echo "the opponent driver did not answer"; exit 1; }}')
    return '; '.join(steps)


# ---------------------------------------------------------------- recording

BAG_PATTERN = '[r]os2 bag record'
# Added to sim.launch.py's own BAG_TOPICS when the run has auto-aim.
AIM_BAG_TOPICS = ['/aim_solution', '/gimbal/attitude', '/detector/armors', '/sim/armor_truth',
                  '/aim/error', '/aim/hit', '/aim/truth_error', '/aim/markers', '/aim/plate_visible',
                  '/tracker/target', '/processor/target', '/suggest_fire', '/aim_target/joint_states'
                  ] + PLATE_TOPICS


def bag_topics(scenario, with_cloud=False):
    """What a recording captures: sim.launch.py's BAG_TOPICS (the same list as a
    launch-time record:=true), plus the aim topics with an opponent. The Odin1
    cloud (~7 MB/s) only when asked for."""
    path = os.path.join(paths.SIMULATION_DIR, 'sentry_sim', 'launch', 'sim.launch.py')
    import ast
    with open(path, encoding='utf-8') as handle:
        tree = ast.parse(handle.read())
    topics = next(ast.literal_eval(n.value) for n in tree.body if isinstance(n, ast.Assign)
                  and any(isinstance(t, ast.Name) and t.id == 'BAG_TOPICS' for t in n.targets))
    if not with_cloud:
        topics = [t for t in topics if t != '/odin1/cloud_raw']
    if combined(scenario):
        topics += AIM_BAG_TOPICS
    if sentry(scenario)['sensors']['operator_camera']:
        topics += ['/camera/image', '/camera/camera_info']
    return topics


def record_start_shell(scenario, bag_path, with_cloud=False):
    topics = ' '.join(shlex.quote(t) for t in bag_topics(scenario, with_cloud))
    command = f'b=bag; exec ros2 $b record --use-sim-time -o {shlex.quote(bag_path)} {topics}'
    return (f'if pgrep -f -- {shlex.quote(BAG_PATTERN)} >/dev/null; then echo "already recording"; '
            'exit 3; fi; '
            f'nohup bash -c {shlex.quote(command)} >{shlex.quote(bag_path)}.log 2>&1 </dev/null & '
            'sleep 2; '
            f'pgrep -f -- {shlex.quote(BAG_PATTERN)} >/dev/null && echo recording && exit 0; '
            f'echo "the recorder exited at once:"; tail -n 5 {shlex.quote(bag_path)}.log; exit 1')


def record_stop_shell():
    """SIGINT, so rosbag2 closes the bag and writes metadata.yaml; wait for it."""
    pattern = shlex.quote(BAG_PATTERN)
    return (f'pgrep -f -- {pattern} >/dev/null || {{ echo "not recording"; exit 0; }}; '
            f'pkill -INT -f -- {pattern}; '
            f'for i in $(seq 50); do pgrep -f -- {pattern} >/dev/null || {{ echo stopped; exit 0; }}; '
            'sleep 0.2; done; echo "the recorder did not stop within 10 s"; exit 1')


def drive_command(scenario, docker):
    """The one controller, in this terminal.

    One Sentry: sentry_sim's drive_teleop.py on /cmd_vel.
    Sentry + opponent: sentry_autoaim_sim's autoaim_control.py, which drives
    both at once (W/A/S/D Q/E the Sentry, I/J/K/L U/O and the arrows the
    opponent, 1-5 its trajectory, H help, Esc quit).
    """
    if sentry(scenario)['stack']['nav']:
        raise ValueError('Nav2 owns driving; use the dashboard goal control and Stop.')
    if combined(scenario):
        command = 'exec ros2 run sentry_autoaim_sim autoaim_control.py'
        if sentry(scenario).get('shooter'):
            command += ' --shooter'
    else:
        command = 'exec ros2 run sentry_sim drive_teleop.py'
    return exec_command(docker, command, interactive=True)


def controller_keys(scenario):
    if combined(scenario):
        return ('Controller: W/A/S/D + Q/E the Sentry; I/J/K/L + U/O the opponent; arrows spin it; '
                '1-5 its trajectory, P pause, M manual, R reset; Space stops both; H help; Esc quits.')
    return 'Keyboard drive on /cmd_vel: W/S, A/D, Q/E; Space stops; Esc quits.'


def summary(scenario):
    robot = sentry(scenario)
    pose = robot['spawn']
    text = (f'Gazebo, {scenario["world_info"]["gazebo_world"]}, {robot["id"]} at '
            f'({pose["x"]:.2f}, {pose["y"]:.2f}, {math.degrees(pose["yaw"]):.0f} deg)')
    target = opponent(scenario)
    if target:
        text += (f', auto-aim on, {target["id"]} ({target["motion"]["trajectory"]}) at '
                 f'({target["spawn"]["x"]:.2f}, {target["spawn"]["y"]:.2f})')
    if robot['stack'].get('map'):
        text += f', saved map {os.path.relpath(robot["stack"]["map"], paths.REPO_ROOT)}'
    return text + f', domain {scenario["ros"]["domain_id"]}'
