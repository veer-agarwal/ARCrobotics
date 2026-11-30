"""`./arc`: one command for the ARC simulator.

    ./arc                      the ArcSim dashboard in your browser: pick a scenario, start,
                               stop, check, watch metrics, open Gazebo/RViz; the controller
                               runs in this terminal
    ./arc bootstrap            fetch the pinned repositories, build the image and workspace
    ./arc up [SCENARIO]        start one world; Ctrl+C stops everything
                               --drive: the controller in this terminal
                               --headless: no windows (testing); --debug-gui: windows at start
    ./arc control              the controller, for a world started elsewhere
    ./arc view gazebo|rviz     open the Gazebo or RViz window on the running world
    ./arc reset target|robots|scenario   put things back (see docs/SCENARIOS.md, "Resets")
    ./arc record start|stop    record a ROS bag into the run's folder; ./arc mark TEXT bookmarks
    ./arc runs [show RUN|last] saved runs and their summaries
    ./arc match start|pause|reset|status|set   the placeholder game state (not a referee)
    ./arc parity [--drive]     real-vs-simulated interface report, saved with the run
    ./arc down                 stop the current run, from any terminal
    ./arc status               what is running, and whether the deps are at their pins
    ./arc check [--live]       offline checks; --live also runs the simulator checks
    ./arc check --hardware     build, verify production serial paths and camera, save logs, stop
    ./arc test                 the simulator packages' own unit tests, in the image
    ./arc scenario validate F  check a scenario file
    ./arc contract doc|check   regenerate or verify contract/CONTRACT.md
    ./arc deps status|propose  pins versus the branches they track
    ./arc bench ...            AGX benchmark scaffolding (see docs/BENCHMARK.md)

Every command that would start, stop or build something accepts --dry-run,
which prints the exact commands instead of running them.
"""
import argparse
import os
import signal
import subprocess
import sys
import time

from . import (contract, docker, hostgpu, paths, repos, runs, runsummary, savedmap,
               scenario as scenario_mod)
from .backends import gazebo, get as get_backend


class Abort(Exception):
    pass


def say(text=''):
    print(text, flush=True)


def _quote(argv):
    import shlex
    return ' '.join(shlex.quote(str(a)) for a in argv)


def _run(argv, dry_run, env=None, **kwargs):
    shown = ' '.join(f'{k}={v}' for k, v in (env or {}).items())
    say(f'  $ {shown + " " if shown else ""}{_quote(argv)}')
    if dry_run:
        return 0
    return subprocess.run(argv, env=dict(os.environ, **(env or {})), **kwargs).returncode


# ---------------------------------------------------------------- bootstrap

def cmd_bootstrap(args):
    say('Fetching pinned repositories into deps/ ...')
    if args.dry_run:
        for name, entry in repos.pins().items():
            if not args.only or name in args.only:
                say(f'  {name}: {entry["url"]} @ {entry["version"][:7]} -> {paths.dep(name)}')
        failures = []
    else:
        failures = repos.bootstrap(only=set(args.only) if args.only else None,
                                   log=lambda m: say('  ' + m))
    for failure in failures:
        say(f'  FAILED {failure}')
    if args.fetch_only:
        return 1 if failures else 0
    backend = get_backend('gazebo')
    missing = backend.missing_deps()
    if missing and not args.dry_run:
        say(f'{", ".join(missing)} must be checked out to build the simulator; stopping here.')
        return 1
    say('\nPreparing the Gazebo backend (image arc-sim:humble, workspace/) ...')
    if not args.dry_run:
        problem = docker.gpu_problem()
        if problem:
            say(f'ERROR: {problem}')
            return 1
        if not docker.ensure_access(say):
            return 1
        for directory in backend.host_dirs():
            os.makedirs(directory, exist_ok=True)
    dock_env, gpu_file = _docker_for(backend, None, args.dry_run)
    # The image build and the workspace build always run. Docker reuses every
    # unchanged layer, so an unchanged image takes seconds, and a `git pull`
    # that changes docker/Dockerfile is picked up (skipping the build when the
    # image existed left new packages out). colcon is incremental too: an
    # unchanged workspace takes about a minute; checking only that install/
    # existed left stale packages behind (a new module failed to import).
    steps = backend.prepare_commands(dock_env, image_present=False,
                                     workspace_built=False, gpu_file=gpu_file, shooter=args.shooter)
    for step in steps:
        if _run(step, args.dry_run) != 0:
            say(f'FAILED: {_quote(step)}')
            return 1
    say('\nBootstrap finished.' if not failures else
        '\nBootstrap finished with failures above; runs that need those repositories '
        'will not work.')
    return 1 if failures else 0


# ---------------------------------------------------------------- up / down

def _load_scenario(path, control_mode=None, saved_map=None):
    try:
        loaded = scenario_mod.with_saved_map(scenario_mod.load(path, control_mode), saved_map)
    except scenario_mod.ScenarioError as error:
        raise Abort(f'Invalid scenario {error.path}:\n  ' + '\n  '.join(error.problems))
    backend = get_backend(loaded['backend'])
    problems = backend.capability_errors(loaded)
    if problems:
        raise Abort(f'{loaded["name"]}: the {loaded["backend"]} backend cannot run this '
                    'scenario yet:\n  ' + '\n  '.join(problems))
    return loaded, backend


def _run_scenario(state):
    """Reload the exact scenario configuration recorded for a running world."""
    loaded, backend = _load_scenario(state['scenario'], state.get('control_mode'))
    loaded['mapping_only'] = state.get('mapping_only', False)
    try:
        return scenario_mod.with_saved_map(loaded, state.get('saved_map')), backend
    except scenario_mod.ScenarioError as error:
        raise Abort('; '.join(error.problems))


def _check_deps(backend):
    pins = repos.pins()
    for name in backend.DEPS:
        state = repos.describe(name, pins[name])
        if not state['present']:
            raise Abort(f'{name} is not checked out. Run: ./arc bootstrap')
        if not state['at_pin'] and not state['overridden']:
            where = state['head'][:7] if state['head'] else 'no commit'
            say(f'WARNING: {name} is at {where}, not the pin {state["pin"][:7]}. '
                'Run ./arc bootstrap to return to the pin.')


def _docker_for(backend, loaded, dry_run):
    """(Docker argv prefix carrying the compose variables, GPU overlay file)."""
    env = backend.compose_env(loaded)
    if dry_run:
        return ['env'] + [f'{k}={v}' for k, v in sorted(env.items())] + ['docker'], None
    mode = hostgpu.gpu_mode(docker.command())
    if hostgpu.host_kind() == 'jetson' and mode == 'none':
        raise Abort('Jetson GPU access is unavailable. Configure the NVIDIA Container Toolkit runtime or CDI; CPU rendering is not an AGX acceptance path.')
    if mode == 'macos':
        say('macOS: the Docker VM (Docker or Rancher Desktop) gives containers no GPU, so Gazebo renders the camera and '
            'LiDAR on the CPU (Mesa llvmpipe). Expect a lower real-time factor than a lab '
            'PC. See docs/MACOS.md.')
    if mode == 'none':
        say('WARNING: No Docker GPU runtime or CDI device detected. Gazebo camera and '
            'GPU LiDAR may use slow CPU software rendering. Install/configure NVIDIA '
            'Container Toolkit on NVIDIA hosts, then restart the launcher. '
            'See docs/LAB_PERFORMANCE_AUDIT.md.')
    return docker.command(env), hostgpu.compose_file(mode)


def _running(backend, strict=True):
    """Is the backend's container running? With strict, an unanswerable
    question aborts; otherwise it returns None, meaning "could not tell"."""
    try:
        return docker.container_running(backend.CONTAINER)
    except docker.DockerQueryError as error:
        if strict:
            raise Abort(str(error))
        return None


def _tail(path, lines=25):
    try:
        with open(path, encoding='utf-8', errors='replace') as handle:
            return handle.readlines()[-lines:]
    except FileNotFoundError:
        return []


def _run_services(backend, loaded, run_dir, stage, dry_run):
    """The ArcSim hardware layer (fault relay, virtual MCU, production adapter).
    Any failure aborts the start: the scenario asked for it."""
    if not hasattr(backend, 'services'):
        return
    dock = ['docker'] if dry_run else docker.command()
    for name, shell in backend.services(loaded, os.path.basename(run_dir))[stage]:
        argv = backend.exec_command(dock, shell)
        if dry_run:
            say(f'  {name:<12} $ {_quote(argv)}')
            continue
        try:
            result = subprocess.run(argv, capture_output=True, text=True, timeout=90)
        except subprocess.TimeoutExpired:
            raise Abort(f'{name} did not start within 90 s')
        if result.returncode != 0:
            raise Abort(f'{name} did not start:\n    ' + '\n    '.join(
                (result.stdout + result.stderr).strip().splitlines()[-8:]))
        runs.event(run_dir, name.replace(' ', '_'))
        say(f'  {name:<12} up')


def _wait_gates(backend, loaded, run_dir, process, dry_run):
    dock = ['docker'] if dry_run else docker.command()
    say('Waiting for the world (readiness gates):')
    deadline = time.time() + 300
    if not dry_run:
        while not _running(backend):
            if process.poll() is not None:
                raise Abort('the simulator exited while starting')
            if time.time() > deadline:
                raise Abort('the simulator container did not start within 300 s')
            time.sleep(1)
    runs.event(run_dir, 'container') if not dry_run else None
    say('  container    up')
    _run_services(backend, loaded, run_dir, 'early', dry_run)
    for name, shell, timeout in backend.gates(loaded):
        argv = backend.exec_command(dock, shell)
        if dry_run:
            say(f'  {name:<12} $ {_quote(argv)}')
            continue
        try:
            result = subprocess.run(argv, capture_output=True, text=True, timeout=timeout)
        except subprocess.TimeoutExpired:
            raise Abort(f'gate {name} did not pass within {timeout} s')
        if result.returncode != 0:
            detail = (result.stdout + result.stderr).strip().splitlines()[-5:]
            raise Abort(f'gate {name} failed:\n    ' + '\n    '.join(detail))
        runs.event(run_dir, name)
        say(f'  {name:<12} ok ({runs.read(run_dir)["events"][name]:.0f} s after start)')


def _stop(backend, run_dir, process=None, dry_run=False):
    say('Stopping ...')
    dock = ['docker'] if dry_run else docker.command()
    argv = backend.stop_command(dock)
    if dry_run:
        say(f'  $ {_quote(argv)}')
        return
    docker.refresh_access()
    state = runs.read(run_dir) or {}
    if state.get('recording') and hasattr(backend, 'record_stop_shell'):
        # Close the bag cleanly (metadata.yaml) before the container goes away.
        try:
            subprocess.run(backend.exec_command(docker.command(), backend.record_stop_shell()),
                           capture_output=True, timeout=20)
        except subprocess.TimeoutExpired:
            pass
        _close_recording(run_dir)
    argv = backend.stop_command(docker.command())
    # If Docker cannot be asked, try the stop anyway: stopping a container that
    # is not there fails harmlessly.
    if _running(backend, strict=False) is not False:
        try:
            result = subprocess.run(argv, capture_output=True, text=True, timeout=30)
        except subprocess.TimeoutExpired:
            raise Abort('Docker stop timed out; simulator shutdown is not confirmed')
        if _running(backend, strict=False) is not False:
            detail = (result.stderr or result.stdout).strip()
            raise Abort('Simulator shutdown is not confirmed; run remains active' +
                        (f': {detail}' if detail else ''))
    state = runs.read(run_dir) or {}
    pgid = state.get('pgid')
    if process is not None and process.poll() is None:
        pgid = os.getpgid(process.pid)
    if pgid:
        # macOS answers EPERM, not ESRCH, for a group whose members have all
        # exited but are not reaped yet, so both mean "nothing left to stop".
        # Reap our own child while waiting, so it does not linger as a zombie.
        gone = (ProcessLookupError, PermissionError)
        for sig, wait in ((signal.SIGTERM, 10), (signal.SIGKILL, 0)):
            try:
                os.killpg(pgid, sig)
            except gone:
                break
            for _ in range(wait * 10):
                if process is not None:
                    process.poll()
                try:
                    os.killpg(pgid, 0)
                except gone:
                    break
                time.sleep(0.1)
    if state.get('display_granted'):
        hostgpu.revoke_display(state['display_granted'])
    for pid in (state.get('vnc_relays') or {}).values():
        try:
            os.killpg(pid, signal.SIGTERM)
        except (ProcessLookupError, PermissionError):
            pass
    runs.write(run_dir, state='stopped', stopped_at=time.time())
    try:
        runsummary.write(run_dir)
    except Exception as error:      # a summary must never stop a shutdown
        say(f'(run summary not written: {error})')
    say('Stopped.')


def _view_of(args):
    """How this run is watched: an explicit args.view, else the up flags."""
    if getattr(args, 'view', None):
        return args.view
    if getattr(args, 'debug_gui', False):
        return 'gui'
    if getattr(args, 'headless', False):
        return 'headless'
    return 'visual'


def _start_bridge(backend, run_dir, loaded=None):
    """The dashboard bridge: best effort. Without it the simulation still runs;
    the dashboard says why its live view is missing."""
    argv = backend.exec_command(docker.command(),
                                backend.bridge_start_shell(os.path.basename(run_dir),
                                    shooter=bool(loaded and backend.sentry(loaded).get('shooter')),
                                    autonomy=bool(loaded and backend.sentry(loaded)['stack']['nav']),
                                    referee=bool(loaded and loaded['referee']['enabled']),
                                    match_autonomy=bool(loaded and loaded.get('control_mode') == 'full')))
    try:
        result = subprocess.run(argv, capture_output=True, text=True, timeout=40)
        ok, text = result.returncode == 0, (result.stdout + result.stderr).strip()
    except subprocess.TimeoutExpired:
        ok, text = False, 'did not answer within 40 s'
    runs.write(run_dir, bridge={'port': backend.BRIDGE_PORT, 'ok': ok,
                                'error': None if ok else text[-500:]})
    say('  dashboard    ok (live map and camera)' if ok else
        f'  WARNING: the dashboard bridge did not start, so the dashboard has no live map: {text}')


def _configure_sources(backend, args):
    mode = getattr(args, 'source_mode', None)
    if mode is None:
        return None  # preserve existing CLI/environment compatibility
    import hashlib
    for dep in backend.DEPS:
        os.environ.pop(paths.env_name(dep), None)
    base_workspace = os.environ.get('ARC_WORKSPACE_DIR') or os.path.join(paths.REPO_ROOT, 'workspace')
    if mode == 'local':
        root = getattr(args, 'controls_checkout', '')
        if not root:
            raise Abort('Choose an existing Controls checkout for Local Development mode')
        snapshot = repos.controls_snapshot(root)
        os.environ[paths.env_name('controls_odin1_nav')] = snapshot['path']
        key = hashlib.sha256(snapshot['path'].encode()).hexdigest()[:16]
        backend.WORKSPACE = os.path.join(base_workspace, 'local', key)
    else:
        backend.WORKSPACE = base_workspace
        snapshot = repos.controls_snapshot(paths.dep('controls_odin1_nav'))
    for dep, pin in repos.pins().items():
        if mode == 'local' and dep == 'controls_odin1_nav':
            continue
        state = repos.describe(dep, pin)
        untracked = repos._git('ls-files', '--others', '--exclude-standard',
                              cwd=state['path'], check=False).stdout.strip()
        if not state.get('at_pin') or state.get('dirty') or untracked:
            raise Abort(f'Stable dependency {dep} must be clean and at its pin; checkout left untouched')
    speed = getattr(args, 'dev_max_linear_speed', None)
    os.environ.pop('ARC_DEV_MAX_LINEAR_SPEED', None)
    if speed is not None:
        import math
        if mode != 'local' or not math.isfinite(speed) or not 0 < speed <= .2:
            raise Abort('Local demonstration speed must be greater than zero and at most 0.2 m/s')
        os.environ['ARC_DEV_MAX_LINEAR_SPEED'] = str(speed)
    snapshot.update(mode=mode, workspace=backend.WORKSPACE, max_linear_speed=speed,
                    pins={name: entry['version'] for name, entry in repos.pins().items()})
    return snapshot


def _build_selected_sources(backend, loaded, args, snapshot):
    import json
    if snapshot is None:
        return
    stamp = os.path.join(backend.WORKSPACE, 'controls-source.json')
    try:
        with open(stamp) as f:
            previous = json.load(f)
    except (OSError, ValueError):
        previous = None
    selected = repos.controls_build_plan(snapshot, previous) if backend.built() else None
    if (previous or {}).get('pins') != snapshot['pins']:
        selected = None
    shooter = backend.sentry(loaded).get('shooter', False)
    if shooter and not (previous or {}).get('shooter_built'):
        selected = None
    snapshot['shooter_built'] = shooter or (previous or {}).get('shooter_built', False)
    dock_env, gpu = _docker_for(backend, loaded, args.dry_run)
    if selected is None:
        commands = backend.prepare_commands(dock_env, image_present=True, workspace_built=False,
                                            gpu_file=gpu, shooter=snapshot['shooter_built'])
    elif selected:
        commands = [backend.compose(dock_env, gpu) + ['run', '--rm', '--no-deps', backend.SERVICE,
                                                     'build-controls'] + selected]
    else:
        commands = []
    say(f"Controls {snapshot['mode']}: {snapshot['path']} at {snapshot['head'][:12]}; "
        f"rebuild: {selected if selected is not None else 'initial complete workspace'}")
    if not args.dry_run:
        for directory in backend.host_dirs():
            os.makedirs(directory, exist_ok=True)
    for command in commands:
        if _run(command, args.dry_run):
            raise Abort('Selected-source build failed; simulator not started')
    if not args.dry_run:
        after = repos.controls_snapshot(snapshot['path'])
        if after['packages'] != snapshot['packages']:
            raise Abort('Controls changed during build; start again to build a consistent revision')
        with open(stamp, 'w') as f:
            json.dump(snapshot, f, indent=2)


def start(loaded, backend, args):
    """Start the world and wait for the gates. Returns (run_dir, process)."""
    power = hostgpu.macos_power_warning()
    if power:
        say('WARNING: ' + power)
    loaded['autonomy_profile'] = getattr(args, 'autonomy_profile', 'validation')
    if loaded['autonomy_profile'] == 'practice' and not backend.sentry(loaded)['stack']['nav']:
        raise Abort('Autonomy Practice requires a navigation scenario')
    if loaded['autonomy_profile'] == 'practice' and backend.sentry(loaded)['stack']['nav']:
        backend.sentry(loaded)['sensors']['operator_camera'] = False
    saved_map = backend.sentry(loaded)['stack'].get('map')
    if saved_map:
        problems = savedmap.problems(saved_map)
        if problems:
            raise Abort('Cannot localize on the saved map:\n  ' + '\n  '.join(problems))
    source = _configure_sources(backend, args)
    _check_deps(backend)
    view = _view_of(args)
    foxglove = bool(getattr(args, 'foxglove', False))
    granted = None
    if args.dry_run:
        _build_selected_sources(backend, loaded, args, source)
        run_dir = os.path.join(paths.RUNS_DIR, '<timestamp>-' + loaded['name'])
    else:
        problem = docker.gpu_problem()
        if problem:
            raise Abort(problem)
        if not docker.ensure_access(say):
            raise Abort('Docker is not available.')
        if _running(backend):
            raise Abort(f'A simulation is already running ({backend.CONTAINER}). '
                        'Stop it first: ./arc down')
        for legacy in backend.LEGACY_CONTAINERS:
            if docker.container_running(legacy):
                raise Abort(f'The controls_odin1_nav simulator ({legacy}) is running on the same '
                            'ROS domain. Stop it first (Ctrl+C in its terminal, or '
                            f'docker stop {legacy}).')
        if not docker.image_exists(backend.IMAGE):
            raise Abort('The ArcSim image is not built. Run: ./arc bootstrap')
        _build_selected_sources(backend, loaded, args, source)
        if not backend.built():
            raise Abort('The ArcSim workspace is not built. Run: ./arc bootstrap')
        if backend.needs_display(view):
            if not os.environ.get('DISPLAY'):
                raise Abort('--debug-gui opens windows, but there is no desktop display here '
                            '(DISPLAY is not set). Start without it, or with --headless.')
            user = __import__('getpass').getuser()
            granted = user if hostgpu.grant_display(user) else None
        # The simulator calls `sudo docker` from the background. Prove that
        # works, started the same way, before launching anything.
        problem = docker.background_access_problem()
        if problem:
            raise Abort('Docker needs sudo here, and the simulator would call it from a '
                        f'background process where it cannot ask for a password.\n  {problem}\n'
                        'Nothing was started. Authenticate in the launch terminal:\n'
                        '  sudo -v, then run ./arc from that same terminal.')
        if docker.needs_sudo():
            say('Docker: sudo login verified for background use.')
        for directory in backend.host_dirs():
            os.makedirs(directory, exist_ok=True)
        run_dir = runs.create(loaded)
        os.makedirs(os.path.join(run_dir, 'autoaim'), exist_ok=True)
    say(f'Starting {loaded["name"]}: {backend.summary(loaded)}')
    dock_env, gpu_file = _docker_for(backend, loaded, args.dry_run)
    argv = backend.start_command(loaded, dock_env, gpu_file, os.path.basename(run_dir), view,
                                 foxglove)
    say(f'  $ {_quote(argv)}')
    if args.dry_run:
        _wait_gates(backend, loaded, run_dir, None, True)
        _run_services(backend, loaded, run_dir, 'late', True)
        if not getattr(args, 'no_bridge', False) and hasattr(backend, 'bridge_start_shell'):
            say(f'  dashboard    $ {_quote(backend.exec_command(["docker"], backend.bridge_start_shell("<run>", shooter=backend.sentry(loaded).get("shooter", False), autonomy=backend.sentry(loaded)["stack"]["nav"])))}')
        return run_dir, None
    if source:
        runs.write(run_dir, controls_source=source)
    log_path = os.path.join(run_dir, 'backend.log')
    # Started exactly as background_access_problem() just tested: on a
    # pseudo-terminal, in arc's session, in its own process group.
    process = docker.spawn_background(argv, log_path)
    runs.write(run_dir, state='starting', started_at=time.time(), backend=loaded['backend'],
               scenario=loaded['path'], control_mode=loaded.get('control_mode'), container=backend.CONTAINER, pid=process.pid,
               pgid=os.getpgid(process.pid), argv=[str(a) for a in argv],
               gpu_file=gpu_file, display_granted=granted, view=view, foxglove=foxglove,
               autonomy_profile=loaded['autonomy_profile'], saved_map=saved_map,
               mapping_only=loaded.get('mapping_only', False),
               chassis=backend.sentry(loaded).get('chassis', 'direct') if hasattr(backend, 'sentry') else None,
               faults=loaded.get('faults', {}),
               debug_gui=view == 'gui',
               display=next((a.split('=', 1)[1] for a in argv if a.startswith('DISPLAY=')), None))
    say(f'  log: {log_path}')
    try:
        _wait_gates(backend, loaded, run_dir, process, False)
        _run_services(backend, loaded, run_dir, 'late', False)
    except Abort:
        for line in _tail(log_path):
            say('  | ' + line.rstrip())
        _stop(backend, run_dir, process)
        raise
    except KeyboardInterrupt:
        # Ctrl+C, or the terminal closing, while the world is still starting:
        # stop what was started instead of leaving it running unattended.
        say('')
        _stop(backend, run_dir, process)
        raise
    runs.write(run_dir, state='ready')
    if not getattr(args, 'no_bridge', False) and hasattr(backend, 'bridge_start_shell'):
        _start_bridge(backend, run_dir, loaded)
    return run_dir, process


def run_checks(loaded, backend, dry_run, run_dir=None, min_rtf=None):
    say('\nLive checks:')
    failed = []
    dock = ['docker'] if dry_run else docker.command()
    for name, argv in backend.check_commands(loaded, dock, run_dir, min_rtf=min_rtf):
        say(f'\n=== {name} ===')
        code = _run(argv, dry_run, cwd=paths.REPO_ROOT)
        if code != 0:
            failed.append(name)
    for name, reason in getattr(backend, 'skipped_checks', lambda _: [])(loaded):
        say(f'\n=== {name} ===\n  SKIPPED: {reason}')
    say('')
    say('LIVE CHECKS PASSED' if not failed else f'LIVE CHECKS FAILED: {", ".join(failed)}')
    return not failed


def _interrupt_on_signals():
    """SIGTERM and SIGHUP (the terminal closed) act like Ctrl+C, so every way
    of ending ./arc stops the world it started."""
    def on_signal(signum, frame):
        raise KeyboardInterrupt
    for sig in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, on_signal)


def cmd_up(args):
    loaded, backend = _load_scenario(args.scenario, getattr(args, 'control_mode', None),
                                     getattr(args, 'saved_map', None))
    if getattr(args, 'verify_controls', False):
        if args.source_mode != 'local' or not backend.sentry(loaded)['stack']['nav']:
            raise Abort('Controls verification requires Local Development and an autonomy scenario')
        args.detach = False
        args.autonomy_profile = 'validation'
    if not args.dry_run:
        _interrupt_on_signals()
    run_dir, process = start(loaded, backend, args)
    if args.dry_run:
        if args.check:
            run_checks(loaded, backend, True, run_dir)
        if args.drive:
            say(f'  controller: $ {_quote(backend.drive_command(loaded, ["docker"]))}')
        say('\n(dry run: nothing was started)')
        return 0
    say(f'\nREADY. {backend.summary(loaded)}')
    try:
        _say_how_to_watch(backend, _view_of(args), bool(getattr(args, 'foxglove', False)))
        if getattr(args, 'verify_controls', False):
            import json, shlex
            source = runs.read(run_dir)['controls_source']
            inspection = subprocess.run(docker.command() + ['inspect', '--format', '{{json .Mounts}}',
                                        backend.CONTAINER], capture_output=True, text=True, check=True)
            mounts = json.loads(inspection.stdout)
            mount = next(m for m in mounts if m['Destination'] == '/deps/controls_odin1_nav')
            if os.path.realpath(mount['Source']) != source['path'] or mount['RW']:
                raise Abort('Controls source mount does not match selected read-only checkout')
            shell = ('python3 /arc/simulation/arc_checks/check_autonomy.py --output-dir ' +
                     shlex.quote('/runs/' + os.path.basename(run_dir) + '/navigation') +
                     ' --profile validation --controls-sha ' + source['adapter_sha256'])
            if source['max_linear_speed'] is not None:
                shell += ' --max-linear-speed ' + str(source['max_linear_speed'])
            with open(os.path.join(run_dir, 'local-controls-verification.log'), 'w') as log:
                code = _run(backend.exec_command(docker.command(), shell), False, stdout=log,
                            stderr=subprocess.STDOUT, timeout=420)
            runs.write(run_dir, controls_verification={'passed': code == 0, 'mount': mount})
            say('Local Controls verification: ' + ('PASS' if code == 0 else 'FAIL') + ' — ' + run_dir)
            return code
        if args.check:
            run_checks(loaded, backend, False, run_dir)
        if args.detach:
            say('Running in the background. Drive it: ./arc control   Stop it: ./arc down')
            return 0
        if args.drive:
            say(backend.controller_keys(loaded) + ' Esc also stops the simulation.')
            subprocess.run(backend.drive_command(loaded, docker.command()))
        else:
            say('Press Ctrl+C to stop everything. Log: '
                + os.path.join(run_dir, 'backend.log'))
            while process.poll() is None:
                time.sleep(1)
            say(f'The simulator exited (code {process.returncode}). Last log lines:')
            for line in _tail(os.path.join(run_dir, 'backend.log'), 15):
                say('  | ' + line.rstrip())
    except KeyboardInterrupt:
        say('')
    finally:
        if not args.detach:
            _stop(backend, run_dir, process)
    return 0


def _say_how_to_watch(backend, view, foxglove):
    if view == 'gui':
        say('Gazebo and RViz windows are open on your desktop.')
    elif view == 'visual':
        say('Visual mode: Gazebo runs headless. Watch it in the ArcSim dashboard (./arc), or open '
            'a window: ./arc view gazebo   ./arc view rviz')
    else:
        say('Headless / Testing mode: no windows can open in this run.')
    if foxglove:
        say('Developer option: Foxglove bridge on ws://localhost:8765.')


def _current_run_scenario():
    run_dir = runs.current()
    state = runs.read(run_dir) if run_dir else None
    if not state or state.get('state') not in ('starting', 'ready'):
        raise Abort('No ./arc run is active. Start one: ./arc up SCENARIO --detach')
    return run_dir, state


def cmd_view(args):
    """Open the Gazebo GUI or RViz on the running world, also a headless one."""
    run_dir, state = _current_run_scenario()
    loaded, backend = _run_scenario(state)
    log = f'{backend.RUNS_MOUNT}/{os.path.basename(run_dir)}/{args.which}_window.log'
    # A Mac shows the window over VNC (no XQuartz): see _open_vnc_view.
    vnc = hostgpu.host_kind() == 'macos'
    password = (state.get('vnc_password') or __import__('secrets').token_hex(4)) if vnc else None
    argv = backend.exec_command(['docker'] if args.dry_run else docker.command(),
                                backend.view_shell(loaded, args.which, log, vnc_password=password))
    if args.dry_run:
        say(f'  $ {_quote(argv)}')
        return 0
    if not vnc and not os.environ.get('DISPLAY'):
        raise Abort('There is no desktop display here (DISPLAY is not set), so no window can open.')
    if state.get('state') != 'ready':
        raise Abort(f'The run {os.path.basename(run_dir)} is {state.get("state")}, not ready yet.')
    if state.get('view') == 'headless':
        raise Abort('This run is in Headless / Testing mode, so no window can open. Start it '
                    'in Visual mode to use Gazebo or RViz.')
    if not vnc and not state.get('display'):
        raise Abort('This run was started without a desktop display, so it cannot open windows. '
                    'Stop it and start it again from your desktop session.')
    if not docker.ensure_access(say):
        return 1
    if vnc:
        runs.write(run_dir, vnc_password=password)
    else:
        user = __import__('getpass').getuser()
        if not state.get('display_granted') and hostgpu.grant_display(user):
            runs.write(run_dir, display_granted=user)
    result = subprocess.run(argv, capture_output=True, text=True, timeout=90)
    text = (result.stdout + result.stderr).strip()
    if result.returncode != 0:
        raise Abort(f'{args.which} did not open: {text or f"exit code {result.returncode}"}')
    name = {'gazebo': 'Gazebo', 'rviz': 'RViz'}[args.which]
    if vnc:
        _open_vnc_view(run_dir, backend, args.which, password)
    say(f'{name} is already open.' if 'already open' in text else f'{name} opened.')
    return 0


def _open_vnc_view(run_dir, backend, which, password):
    """macOS: forward the view's VNC port to 127.0.0.1 and open it in Screen Sharing.

    One stream_relay process per port, kept until the run stops (_stop ends it)."""
    import socket
    from . import stream_relay
    port = backend.VNC_DISPLAYS[which][1]
    with socket.socket() as probe:
        listening = probe.connect_ex(('127.0.0.1', port)) == 0
    if not listening:
        relay = subprocess.Popen(
            [sys.executable, '-m', 'arc_sim.stream_relay', '--listen', str(port), '--']
            + docker.command() + ['exec', '-i', backend.CONTAINER, 'python3', stream_relay.SCRIPT,
                                  '--connect', str(port)],
            cwd=paths.REPO_ROOT, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL, start_new_session=True)
        pids = dict(runs.read(run_dir).get('vnc_relays') or {})
        pids[which] = relay.pid
        runs.write(run_dir, vnc_relays=pids)
        for _ in range(50):
            with socket.socket() as probe:
                if probe.connect_ex(('127.0.0.1', port)) == 0:
                    break
            time.sleep(0.1)
    url = f'vnc://:{password}@127.0.0.1:{port}'
    subprocess.run([os.environ.get('ARC_XDG_OPEN_BIN') or 'open', url], check=False)
    say(f'Showing it in Screen Sharing (vnc://127.0.0.1:{port}, password {password}).')


def _ready_run():
    run_dir, state = _current_run_scenario()
    if state.get('state') != 'ready':
        raise Abort(f'The run {os.path.basename(run_dir)} is {state.get("state")}, not ready yet.')
    loaded, backend = _run_scenario(state)
    return run_dir, state, loaded, backend


def _in_container(backend, shell, dry_run, timeout=60):
    argv = backend.exec_command(['docker'] if dry_run else docker.command(), shell)
    if dry_run:
        say(f'  $ {_quote(argv)}')
        return 0, ''
    if not docker.ensure_access(say):
        raise Abort('Docker is not available.')
    result = subprocess.run(argv, capture_output=True, text=True, timeout=timeout)
    return result.returncode, (result.stdout + result.stderr).strip()


def _save_map(name, dry_run=False, timeout=180):
    """Save the running production OctoMap projection and seal its frame pair."""
    if not savedmap.valid_name(name):
        raise Abort(f'Map name {name!r}: use letters, digits, dot, underscore or dash')
    run_dir, state, loaded, backend = _ready_run()
    robot = backend.sentry(loaded)
    if not robot['stack']['nav']:
        raise Abort('This run has no navigation stack or mapping output.')
    if robot['stack'].get('map'):
        raise Abort('This run is already localizing on a saved map; start a live mapping run.')
    free, occupied = savedmap.thresholds()
    host = savedmap.map_dir(run_dir, name)
    if os.path.exists(host):
        raise Abort(f'{os.path.relpath(host, paths.REPO_ROOT)} already exists')
    shell = savedmap.save_shell(savedmap.container_path(host), free, occupied)
    say(f'Saving the production OctoMap projection to {os.path.relpath(host, paths.REPO_ROOT)}')
    if dry_run:
        _in_container(backend, shell, True)
        return host
    os.makedirs(host)
    try:
        code, text = _in_container(backend, shell, False, timeout=timeout)
        if code:
            raise Abort(f'Map save failed: {text[-800:] or f"exit code {code}"}')
        savedmap.write_simulated_odin_map(host, robot['spawn'])
        savedmap.write_manifest(host, savedmap.manifest(
            name, run_dir, state, free, occupied, robot['spawn']))
        path = os.path.join(host, savedmap.MAP_FILE)
        problems = savedmap.problems(path)
        if problems:
            raise Abort('The saved map pair is unusable: ' + '; '.join(problems))
    except Exception:
        import shutil
        shutil.rmtree(host, ignore_errors=True)
        raise
    runsummary.add_bookmark(run_dir, f'map saved: {name}')
    say(f'Saved paired map: {os.path.relpath(path, paths.REPO_ROOT)}')
    return host


def cmd_map(args):
    if args.action == 'save':
        _save_map(args.name, args.dry_run)
        return 0
    found = savedmap.list_maps()
    if args.json:
        import json
        say(json.dumps(found, indent=2))
        return 0
    if not found:
        say('No saved ArcSim maps. Start Navigate mode, then run: ./arc map save NAME')
    for item in found:
        note = '' if not item['problems'] else ' (unusable: ' + '; '.join(item['problems']) + ')'
        say(f'{os.path.relpath(item["path"], paths.REPO_ROOT)}{note}')
    return 0


def cmd_reset(args):
    """Put things back, without a Gazebo world reset (which also resets
    simulation time and desyncs the aim stack)."""
    if args.what == 'scenario':
        run_dir, state = _current_run_scenario()
        loaded, backend = _run_scenario(state)
        say(f'Reset scenario: stopping {os.path.basename(run_dir)}, then starting '
            f'{loaded["name"]} again in a fresh world.')
        if not args.dry_run:
            _interrupt_on_signals()
            if not docker.ensure_access(say):
                return 1
            _stop(backend, run_dir)
        else:
            _stop(backend, run_dir, dry_run=True)
        source = state.get('controls_source') or {}
        args.source_mode = source.get('mode')
        args.controls_checkout = source.get('path', '')
        args.dev_max_linear_speed = source.get('max_linear_speed')
        args.detach = True
        args.view = state.get('view') or ('gui' if state.get('debug_gui') else 'visual')
        args.autonomy_profile = state.get('autonomy_profile', 'validation')
        args.foxglove = bool(state.get('foxglove'))
        start(loaded, backend, args)
        if not args.dry_run:
            say(f'\nREADY. {backend.summary(loaded)}')
        return 0
    run_dir, state, loaded, backend = _ready_run()
    shell = (backend.reset_target_shell(loaded) if args.what == 'target'
             else backend.reset_robots_shell(loaded))
    if shell is None:
        raise Abort(f'{loaded["name"]} has no opponent to reset.')
    code, text = _in_container(backend, shell, args.dry_run)
    if args.dry_run:
        return 0
    if code != 0:
        raise Abort(f'reset {args.what} failed: {text or f"exit code {code}"}')
    say(text)
    runsummary.add_bookmark(run_dir, f'reset {args.what}')
    return 0


def _close_recording(run_dir):
    state = runs.read(run_dir) or {}
    recordings = state.get('recordings', [])
    for item in recordings:
        if item['name'] == state.get('recording') and not item.get('stopped_at'):
            item['stopped_at'] = time.time()
    runs.write(run_dir, recording=None, recordings=recordings)


def cmd_record(args):
    if args.action == 'status':
        run_dir, state = _current_run_scenario()
        say(f'recording {state["recording"]}' if state.get('recording') else 'not recording')
        for item in state.get('recordings', []):
            say(f'  {item["name"]}: bags/{item["name"]} ({len(item["topics"])} topics)')
        return 0
    run_dir, state, loaded, backend = _ready_run()
    if args.action == 'stop':
        code, text = _in_container(backend, backend.record_stop_shell(), args.dry_run)
        if args.dry_run:
            return 0
        if code != 0:
            raise Abort(f'could not stop the recording: {text}')
        _close_recording(run_dir)
        say('Recording stopped.' if 'stopped' in text else 'Nothing was recording.')
        return 0
    if state.get('recording'):
        raise Abort(f'already recording ({state["recording"]}); ./arc record stop first')
    name = time.strftime('rec-%H%M%S')
    os.makedirs(os.path.join(run_dir, 'bags'), exist_ok=True)
    bag = f'{backend.RUNS_MOUNT}/{os.path.basename(run_dir)}/bags/{name}'
    code, text = _in_container(backend, backend.record_start_shell(loaded, bag, args.with_cloud),
                               args.dry_run)
    if args.dry_run:
        return 0
    if code != 0:
        raise Abort(f'recording did not start: {text}')
    recordings = state.get('recordings', []) + [{
        'name': name, 'started_at': time.time(), 'stopped_at': None, 'path': f'bags/{name}',
        'with_cloud': bool(args.with_cloud),
        'topics': backend.bag_topics(loaded, args.with_cloud)}]
    runs.write(run_dir, recording=name, recordings=recordings)
    runsummary.add_bookmark(run_dir, f'recording {name} started')
    say(f'Recording to {os.path.join(run_dir, "bags", name)}. Stop with: ./arc record stop')
    return 0


def cmd_mark(args):
    run_dir, state = _current_run_scenario()
    from . import metrics
    sim = (metrics.RunMetrics().read(run_dir).get('aim') or {}).get('sim_time_s')
    entry = runsummary.add_bookmark(run_dir, ' '.join(args.text), sim)
    say(f'Bookmarked in {os.path.basename(run_dir)}: {entry["text"]}')
    return 0


def _fmt(value, digits=3, unit=''):
    return '-' if value is None else f'{value:.{digits}f}{unit}'


def cmd_runs(args):
    import json
    if args.action == 'list':
        items = runsummary.list_runs(args.limit)
        if args.json:
            print(json.dumps(items, indent=2))
            return 0
        for item in items:
            aim = item.get('aim') or {}
            say(f'{item["run"]:<48} {item.get("state") or "?":<9} '
                f'p95 {_fmt(aim.get("aim_error_p95_deg"), 3, " deg"):<12} '
                f'hit {_fmt((aim.get("hit_rate") or 0) * 100 if aim.get("hit_rate") is not None else None, 0, "%")}')
        return 0
    if args.run in (None, 'last'):
        items = runsummary.list_runs(1)
        if not items:
            raise Abort('No runs yet.')
        run = items[0]['run']
    else:
        run = os.path.basename(args.run.rstrip('/'))
    run_dir = os.path.join(paths.RUNS_DIR, run)
    if not os.path.isdir(run_dir):
        raise Abort(f'No run {run} in {paths.RUNS_DIR}')
    summary = runsummary.summarize(run_dir)
    if args.json:
        print(json.dumps(summary, indent=2, default=str))
        return 0
    aim = summary['aim'] or {}
    say(f'{summary["title"]} ({summary["run"]}), {summary["state"]}')
    say(f'  solutions {aim.get("solutions", 0)}, {_fmt(aim.get("solutions_per_s"), 0, "/s")}; '
        f'aim error mean {_fmt(aim.get("aim_error_mean_deg"), 4, " deg")}, '
        f'p95 {_fmt(aim.get("aim_error_p95_deg"), 4, " deg")}; '
        f'hit {_fmt(aim.get("hit_rate") * 100 if aim.get("hit_rate") is not None else None, 1, "%")}; '
        f'lock {_fmt(aim.get("time_to_lock_s"), 2, " s")}')
    say(f'  tracker {_fmt(summary["tracker_fps"], 0, " fps")}, visible plates (last) '
        f'{summary["visible_plates_last"] if summary["visible_plates_last"] is not None else "-"}, '
        f'processor {summary["processor_mode"] or "-"}')
    for item in summary['recordings']:
        say(f'  recording {item["path"]}')
    for mark in summary['bookmarks']:
        say(f'  mark {_fmt(mark.get("sim_time_s"), 1, " s")}: {mark["text"]}')
    say(f'  folder {run_dir}')
    return 0


def cmd_parity(args):
    """The real-vs-simulated interface report (arc_sim/parity.py)."""
    from . import parity
    run_dir = runs.current()
    state = runs.read(run_dir) if run_dir else None
    ready = bool(state and state.get('state') == 'ready')
    if args.static or not ready:
        if not args.static:
            say('No simulation is ready: static parity only (start one for the live checks).\n')
        say(parity.render_text(parity.report(None, {})))
        return 0
    loaded, backend = _run_scenario(state)
    if not args.dry_run and not docker.ensure_access(say):
        return 1
    if args.drive:
        say('Driving the Sentry for the chassis checks (about 45 s): do not drive it meanwhile.')
    live = {}
    for name, shell in parity.live_commands(loaded, backend, drive=args.drive):
        argv = backend.exec_command(['docker'] if args.dry_run else docker.command(), shell)
        if args.dry_run:
            say(f'  $ {_quote(argv)}')
            continue
        say(f'\n=== {name} ===')
        try:
            result = subprocess.run(argv, capture_output=True, text=True, timeout=180)
            text = result.stdout + result.stderr
            if result.returncode and not text.strip():
                text = f'checker exited {result.returncode} without output: {_quote(argv)}'
        except subprocess.TimeoutExpired:
            text = 'did not finish within 180 s'
        for line in text.splitlines():
            if not line.startswith('PARITY_JSON '):
                say('  ' + line)
        parsed = parity.parse_live(text)
        live.update(parsed or {name: {'pass': False, 'error': text.strip()[-300:]}})
    isolation = None
    nodes = backend.production_nodes(loaded)
    if nodes and not args.dry_run:
        result = subprocess.run(backend.exec_command(docker.command(),
                                                     backend.truth_isolation_shell(nodes)),
                                capture_output=True, text=True, timeout=60)
        isolation = {'pass': result.returncode == 0, 'detail': result.stdout.strip()}
    if args.dry_run:
        return 0
    data = parity.report(loaded, live, isolation, os.path.basename(run_dir))
    parity.save(run_dir, data)
    runsummary.add_bookmark(run_dir, 'parity report' + (' (with --drive)' if args.drive else ''))
    say('\n' + parity.render_text(data))
    say(f'\nSaved: {os.path.join(run_dir, "parity.md")}')
    return 1 if any(r['verdict'] == 'FAIL' for r in data['rows']) else 0


def cmd_match(args):
    """The dashboard's game-state panel from the CLI. A placeholder: see arc_sim/match.py."""
    from . import match
    run_dir, state = _current_run_scenario()
    loaded = scenario_mod.load(state['scenario'], state.get('control_mode'))
    if any(r['stack']['nav'] for r in loaded['robots']):
        raise Abort('Use the dashboard Match controls for production ROS referee test inputs; '
                    './arc match only edits the manual placeholder.')
    try:
        if args.action == 'set':
            if len(args.values) != 3:
                raise Abort('usage: ./arc match set ROBOT_ID hp|ammo|heat|alive VALUE')
            match.set_value(run_dir, *args.values)
            runsummary.add_bookmark(run_dir, f'match: {" ".join(args.values)} (manual)')
        elif args.action != 'status':
            match.act(run_dir, args.action)
            runsummary.add_bookmark(run_dir, f'match {args.action}')
    except match.MatchError as error:
        raise Abort(str(error))
    loaded = scenario_mod.load(state['scenario'])
    status = match.status(run_dir, loaded)
    timer = (f'{status["remaining_s"]:.0f} s left' if status['remaining_s'] is not None
             else f'{status["elapsed_s"]:.0f} s elapsed (no match length in rules/arc2026.yaml)')
    say(f'match {status["state"]}, {timer}   [PLACEHOLDER: not a referee]')
    for robot in status['robots']:
        def show(field):
            item = robot[field]
            value = '?' if item['value'] is None else item['value']
            return f'{field} {value}' + (' (manual)' if item['source'] == 'manual' else '')
        say(f'  {robot["id"]:<16} {robot["team"]:<5} {show("hp")}, {show("ammo")}, {show("heat")}, '
            f'{"alive" if robot["alive"]["value"] else "DEAD"}')
    return 0


def cmd_control(args):
    """The scenario's controller, attached to the run that is already up."""
    run_dir, state = _current_run_scenario()
    loaded, backend = _run_scenario(state)
    if backend.sentry(loaded)['stack']['nav']:
        raise Abort('Nav2 owns driving in autonomy mode. Use an RViz Nav2 goal; stop with ./arc down.')
    if args.dry_run:
        say(f'  $ {_quote(backend.drive_command(loaded, ["docker"]))}')
        return 0
    if not docker.ensure_access(say):
        return 1
    if not _running(backend):
        raise Abort(f'The run {os.path.basename(run_dir)} is recorded as {state["state"]}, '
                    f'but {backend.CONTAINER} is not running. Start again: ./arc up')
    say(backend.controller_keys(loaded))
    command = backend.drive_command(loaded, docker.command())
    os.execvp(command[0], command)


def _package_tests(dry_run, log_skip=True):
    """The simulator packages' own unit tests in the image. None if skipped."""
    backend = get_backend('gazebo')
    if dry_run:
        dock_env, gpu_file = _docker_for(backend, None, True)
        return _run(backend.test_command(dock_env, gpu_file), True) == 0
    if not docker.installed() or backend.missing_deps():
        return None
    if docker.needs_sudo() and not docker._sudo_cached():
        return None
    if not docker.image_exists(backend.IMAGE) or not backend.built():
        return None
    dock_env, gpu_file = _docker_for(backend, None, False)
    return _run(backend.test_command(dock_env, gpu_file), False) == 0


def cmd_test(args):
    if not args.dry_run and not docker.ensure_access(say):
        return 1
    result = _package_tests(args.dry_run)
    if result is None:
        say('The image or workspace is not built, or a dependency is missing. Run: ./arc bootstrap')
        return 1
    say('\nSIMULATOR PACKAGE TESTS PASSED' if result else '\nSIMULATOR PACKAGE TESTS FAILED')
    return 0 if result else 1


def cmd_down(args):
    run_dir = runs.current()
    state = runs.read(run_dir) if run_dir else None
    backend = get_backend(state['backend'] if state else 'gazebo')
    if args.dry_run:
        _stop(backend, run_dir or '', dry_run=True)
        return 0
    if not docker.ensure_access(say):
        return 1
    running = _running(backend, strict=False)
    if running is None:
        say(f'Could not ask Docker whether {backend.CONTAINER} is running; stopping anyway.')
    elif not running and not (state and state.get('state') != 'stopped'):
        say(f'Nothing is running (no running container named {backend.CONTAINER}).')
        return 0
    _stop(backend, run_dir)
    return 0


def status_data(deps=True, probe=True):
    """Dependencies and the current run, as data. `./arc status --json` prints
    it. probe=False reads lifecycle files only for dashboard hot paths.
    Never asks for a password: with sudo it uses a cached login only,
    else container_running is None."""
    out = {'deps': [], 'run': None}
    if deps:
        for name, entry in repos.pins().items():
            s = repos.describe(name, entry)
            out['deps'].append({k: s.get(k) for k in (
                'present', 'at_pin', 'head', 'pin', 'dirty', 'overridden', 'path')}
                | {'name': name})
    run_dir = runs.current()
    state = runs.read(run_dir) if run_dir else None
    if state:
        alive = None
        if probe and (not docker.needs_sudo() or docker._sudo_cached()):
            alive = _running(get_backend(state['backend']), strict=False)
        out['run'] = {
            'id': os.path.basename(run_dir), 'dir': run_dir, 'state': state.get('state'),
            'scenario': state.get('scenario'), 'backend': state.get('backend'),
            'controls_source': state.get('controls_source'), 'control_mode': state.get('control_mode'),
            'autonomy_profile': state.get('autonomy_profile', 'validation'),
            'saved_map': state.get('saved_map'),
            'events': state.get('events', {}), 'debug_gui': bool(state.get('debug_gui')),
            'view': state.get('view') or ('gui' if state.get('debug_gui') else 'visual'),
            'container_running': alive, 'log': os.path.join(run_dir, 'backend.log')}
    return out


def cmd_status(args):
    if getattr(args, 'json', False):
        import json
        print(json.dumps(status_data(), indent=2))
        return 0
    say('Dependencies:')
    for name, entry in repos.pins().items():
        s = repos.describe(name, entry)
        if not s['present']:
            say(f'  {name:<26} not checked out ({s["path"]})')
            continue
        where = 'your checkout ' + s['path'] if s['overridden'] else 'deps/'
        pin = 'at pin' if s['at_pin'] else \
            f'at {(s["head"] or "no commit")[:9]}, pin is {s["pin"][:7]}'
        say(f'  {name:<26} {pin}{", uncommitted changes" if s["dirty"] else ""} ({where})')
    run_dir = runs.current()
    state = runs.read(run_dir) if run_dir else None
    say('\nRun:')
    if not state:
        say('  none started yet')
        return 0
    backend = get_backend(state['backend'])
    # Status never asks for a password; with sudo it uses a cached login only.
    alive = _running(backend, strict=False) if (
        not docker.needs_sudo() or docker._sudo_cached()) else None
    say(f'  {os.path.basename(run_dir)}: {state.get("state")}'
        + {True: ', container running', False: ', container not running',
           None: ''}[alive])
    for name, seconds in state.get('events', {}).items():
        say(f'    {name:<12} ready {seconds:.0f} s after start')
    if alive is None:
        say('  (container state not checked: Docker needs sudo; run ./arc down or '
            'any sudo command first to log in)')
    return 0


# ---------------------------------------------------------------- checks

def offline_checks():
    say('=== unit and contract tests ===')
    code = subprocess.run([sys.executable, '-m', 'unittest', 'discover', '-s', 'tests/unit',
                           '-t', '.'], cwd=paths.REPO_ROOT).returncode
    ok = code == 0
    say('=== scenarios ===')
    for name in sorted(os.listdir(paths.SCENARIOS_DIR)):
        if name.endswith('.yaml') and name != 'worlds.yaml':
            try:
                loaded = scenario_mod.load(os.path.join(paths.SCENARIOS_DIR, name))
                runnable = get_backend(loaded['backend']).capability_errors(loaded)
                say(f'  {name}: valid' + ('' if not runnable else
                                         f' (not runnable on {loaded["backend"]} yet)'))
            except scenario_mod.ScenarioError as error:
                ok = False
                say(f'  {name}: INVALID\n    ' + '\n    '.join(error.problems))
    say('=== planned scenarios (scenarios/planned: written, blocked) ===')
    for name in sorted(os.listdir(paths.PLANNED_DIR)):
        if name.endswith('.yaml'):
            try:
                loaded = scenario_mod.load(os.path.join(paths.PLANNED_DIR, name))
                blockers = get_backend(loaded['backend']).capability_errors(loaded)
                if not blockers:
                    ok = False
                    say(f'  {name}: runs now; move it to scenarios/')
                else:
                    say(f'  {name}: valid, blocked: {blockers[0]}')
            except scenario_mod.ScenarioError as error:
                ok = False
                say(f'  {name}: INVALID\n    ' + '\n    '.join(error.problems))
    say('=== simulator package tests (sentry_sim, sentry_autoaim_sim; in the image) ===')
    result = _package_tests(False)
    if result is None:
        say('  SKIPPED: needs the built image and Docker without a password prompt. '
            'Run them with: ./arc test')
    elif not result:
        ok = False
    say('=== dependency pins ===')
    for name, entry in repos.pins().items():
        s = repos.describe(name, entry)
        if not s['present']:
            say(f'  {name}: not checked out (run ./arc bootstrap)')
        else:
            say(f'  {name}: ' + ('at pin' if s['at_pin'] else
                                 f'NOT at pin ({(s["head"] or "no commit")[:9]} '
                                 f'vs {s["pin"][:7]})'))
    return ok


def _check_hardware(args):
    """One foreground verification session, reusing the existing build/start/check/stop paths.

    Authentication stays in the caller's terminal. No new Docker permissions,
    dependency checkout changes, background authentication service or dashboard.
    """
    import contextlib
    import json
    import shlex
    from . import parity

    if args.live or args.live_only:
        raise Abort('--hardware already owns the live run; use it without --live or --live-only')
    loaded, backend = _load_scenario(os.path.join(paths.SCENARIOS_DIR, 'hardware_parity_smoke.yaml'))
    robot = backend.sentry(loaded)
    if (robot['chassis'] != 'mcu' or robot.get('gimbal_transport') != 'serial'
            or not robot['sensors']['operator_camera']):
        raise Abort('hardware_parity_smoke must enable chassis: mcu, gimbal_transport: serial '
                    'and operator_camera for hardware verification')
    _check_deps(backend)
    if not args.dry_run:
        if not docker.ensure_access(say):
            return 1
        _interrupt_on_signals()
    dock_env, gpu_file = _docker_for(backend, loaded, args.dry_run)
    # Let Docker's build cache refresh changed image dependencies too (e.g. the
    # Harmonic plugin headers), then incrementally refresh the symlink install.
    steps = backend.prepare_commands(dock_env, image_present=False,
                                     workspace_built=False, gpu_file=gpu_file, shooter=True)
    timing = backend.exec_command(['docker'] if args.dry_run else docker.command(),
        f'python3 {parity.CHECKS}/check_gimbal_parity.py --serial --timing-only --window 8')
    shooting = backend.exec_command(['docker'] if args.dry_run else docker.command(),
        f'python3 {parity.CHECKS}/check_shooter.py')
    if args.dry_run:
        say('Hardware verification: restart the managed ArcSim run, incremental build, '
            'package tests, moving gimbal timing, settled gimbal/camera/chassis checks, shutdown.')
        for command in steps + [backend.test_command(dock_env, gpu_file)]:
            _run(command, True)
        args.view, args.no_bridge = 'headless', False
        start(loaded, backend, args)
        _run(timing, True)
        for name, shell in parity.live_commands(loaded, backend, drive=True):
            say(f'  {name}: {_quote(backend.exec_command(["docker"], shell))}')
        _run(shooting, True)
        say(f'  isolation: {backend.truth_isolation_shell(backend.production_nodes(loaded))}')
        _stop(backend, '<verification run>', dry_run=True)
        return 0

    os.makedirs(paths.RUNS_DIR, exist_ok=True)
    # mkdtemp prevents two invocations in the same second from merging results.
    import tempfile
    report_dir = tempfile.mkdtemp(prefix=time.strftime('%Y%m%d-%H%M%S-') + 'hardware-verification-',
                                  dir=paths.RUNS_DIR)
    data = {'scenario': loaded['path'], 'started_at': time.time(), 'checks': {},
            'status': 'running', 'simulation_run': None}
    run_dir = process = None
    previous = runs.current()
    say(f'Verification logs: {report_dir}')

    def phase(name, action):
        filename = os.path.join(report_dir, name + '.log')
        say(f'  {name} ...')
        with open(filename, 'w', encoding='utf-8') as log:
            with contextlib.redirect_stdout(log), contextlib.redirect_stderr(log):
                try:
                    code = action(log)
                except (Abort, RuntimeError, OSError, subprocess.TimeoutExpired) as error:
                    print(f'ERROR: {error}', flush=True)
                    code = 1
        data['checks'][name] = {'returncode': code, 'log': os.path.basename(filename)}
        say(f'  {name}: {"PASS" if code == 0 else "FAIL"} ({filename})')
        return code == 0

    def build(log):
        for directory in backend.host_dirs():
            os.makedirs(directory, exist_ok=True)
        for command in steps:
            code = _run(command, False, stdout=log, stderr=subprocess.STDOUT, timeout=1800)
            if code:
                return code
        return 0

    def launch(log):
        nonlocal run_dir, process
        args.view, args.no_bridge = 'headless', False
        run_dir, process = start(loaded, backend, args)
        data['simulation_run'] = run_dir
        return 0

    def stop_previous(log):
        _stop(backend, previous)
        return 1 if _running(backend) else 0

    def shutdown(log):
        candidate = run_dir
        # start() may create a run before failing a readiness gate. Its own
        # cleanup normally handles that; still account for an unexpected error.
        if candidate is None and runs.current() != previous:
            candidate = runs.current()
        if candidate:
            state = runs.read(candidate) or {}
            if state.get('state') != 'stopped' or _running(backend):
                _stop(backend, candidate, process)
            return 1 if _running(backend) else 0
        return 0

    try:
        # Only restart an ArcSim-owned run; never stop the controls fallback or
        # an unrecorded container sharing the reserved name.
        if _running(backend):
            active = runs.read(previous) or {}
            if active.get('container') != backend.CONTAINER or active.get('state') == 'stopped':
                raise Abort('arc-sim is running without an active ArcSim run record; '
                            'refusing to stop an unowned container')
            if not phase('stop_previous', stop_previous):
                return 1
        if not phase('build', build):
            return 1
        # Continue live checks even if a package test fails, so one authenticated
        # execution collects all useful evidence instead of requiring another.
        phase('package_tests', lambda log: _run(backend.test_command(dock_env, gpu_file), False,
              stdout=log, stderr=subprocess.STDOUT, timeout=600))
        if not phase('start', launch):
            return 1
        diagnostics = (
            'set -e; '
            'test -L /tmp/arc_typec && test -c /tmp/arc_typec; '
            'test -L /tmp/arc_mcu_radar && test -c /tmp/arc_mcu_radar; '
            'transport=$(ros2 param get /typec_gimbal_emulator transport); '
            'echo "$transport"; [[ "${transport##* }" == serial ]]; '
            'for binary in stm32_serial_bridge armor_tracker_node armor_processor_node aim_solver_node; '
            'do pgrep -af "[/]yolo_cpp/$binary([ ]|$)"; done; '
            'pgrep -af "[m]cu_velocity_adapter[.]py"; '
            'gz topic -l; '
            'ros2 topic info /camera/camera_info --verbose; '
            'ros2 param get /stm32_serial_bridge_node attitude_receive_delay_s; '
            'ros2 node info /typec_gimbal_emulator; '
            'ros2 node info /stm32_serial_bridge_node')
        view_check = """import json,time,urllib.request
last = None
for _ in range(50):
    try:
        s = json.load(urllib.request.urlopen('http://127.0.0.1:8767/state', timeout=1))
        assert s['truth']['sentry'] and s['truth']['opponent'] and s['gimbal'], s
        assert s['camera_frames'] > 0 and s['shooting']['enabled'], s
        image = urllib.request.urlopen('http://127.0.0.1:8767/camera.jpg', timeout=1).read()
        assert image[:2] == bytes([255,216]) and len(image) > 1000
        print('PASS live tactical-map state, robot/gimbal TF, POV JPEG and practice controls')
        break
    except Exception as error:
        last = error
        time.sleep(0.2)
else:
    raise RuntimeError(str(last))
"""
        phase('operator_views', lambda log: _run(backend.exec_command(docker.command(),
              'python3 -c ' + shlex.quote(view_check)), False, stdout=log,
              stderr=subprocess.STDOUT, timeout=20))
        phase('interfaces', lambda log: _run(backend.exec_command(docker.command(), diagnostics),
              False, stdout=log, stderr=subprocess.STDOUT, timeout=60))
        # Run while the target is still spinning and before the chassis moves.
        # A stationary target cannot validate the configured timing correction.
        phase('gimbal_timing', lambda log: _run(timing, False, stdout=log,
              stderr=subprocess.STDOUT, timeout=60))
        phase('parity', lambda log: cmd_parity(argparse.Namespace(
            static=False, dry_run=False, drive=True)))
        phase('shooting', lambda log: _run(shooting, False, stdout=log,
              stderr=subprocess.STDOUT, timeout=60))
    finally:
        try:
            phase('shutdown', shutdown)
        finally:
            data['finished_at'] = time.time()
            required = {'build', 'package_tests', 'start', 'interfaces', 'gimbal_timing',
                        'parity', 'shooting', 'operator_views', 'shutdown'}
            passed = required <= data['checks'].keys() and all(
                check['returncode'] == 0 for check in data['checks'].values())
            data['status'] = 'pass' if passed else 'fail'
            with open(os.path.join(report_dir, 'verification.json'), 'w', encoding='utf-8') as handle:
                json.dump(data, handle, indent=2)
                handle.write('\n')
            say(f'Hardware verification: {data["status"].upper()}. Results: {report_dir}')
    return 0 if data['status'] == 'pass' else 1


# A Mac's Docker VM renders sensors on the CPU and can run far below real
# time (0.05-0.5 measured). The autonomy check's waits are simulation time
# there, and every wall-clock ceiling is this many times longer.
MACOS_CHECK_WALL_SCALE = 6


def _check_autonomy(args):
    """One authenticated build/start/acceptance/stop operation for the autonomy scenario."""
    import json
    import tempfile
    loaded, backend = _load_scenario(
        os.path.join(paths.SCENARIOS_DIR, 'jetson_autonomy.yaml'), 'full')
    _check_deps(backend)
    if not args.dry_run and not docker.ensure_access(say):
        return 1
    dock_env, gpu_file = _docker_for(backend, loaded, args.dry_run)
    commands = backend.prepare_commands(dock_env, image_present=False,
        workspace_built=False, gpu_file=gpu_file)
    check = backend.exec_command(['docker'] if args.dry_run else docker.command(),
        'set -e; ros2 node list; ros2 topic list; '
        'pgrep -af "[/](ultraviolet_odin1_nav|nav2_[^/]+)/"; '
        'python3 /arc/simulation/arc_checks/check_autonomy.py --behavior'
        + (f' --wall-scale {MACOS_CHECK_WALL_SCALE:g}' if hostgpu.host_kind() == 'macos' else ''))
    args.view, args.no_bridge = 'headless', False
    if args.dry_run:
        for command in commands:
            _run(command, True)
        start(loaded, backend, args)
        _run(check, True)
        _stop(backend, '<autonomy verification>', dry_run=True)
        return 0
    _interrupt_on_signals()
    os.makedirs(paths.RUNS_DIR, exist_ok=True)
    folder = tempfile.mkdtemp(prefix=time.strftime('%Y%m%d-%H%M%S-') + 'autonomy-verification-', dir=paths.RUNS_DIR)
    import shlex
    check[-1] += ' --output-dir ' + shlex.quote('/runs/' + os.path.basename(folder) + '/navigation')
    report = {'status': 'running', 'checks': {}, 'simulation_run': None,
              'host': hostgpu.environment_report(), 'gpu_overlay': gpu_file}
    run_dir = process = None
    previous = runs.current()
    def phase(name, command, timeout):
        say(f'{name}: log {folder}/{name}.log')
        with open(os.path.join(folder, name + '.log'), 'w') as log:
            code = _run(command, False, stdout=log, stderr=subprocess.STDOUT, timeout=timeout)
        report['checks'][name] = code
        if code:
            raise Abort(f'{name} failed; logs saved in {folder}')
    try:
        if _running(backend):
            old = runs.read(previous) or {}
            if old.get('container') != backend.CONTAINER or old.get('state') == 'stopped':
                raise Abort('Refusing to stop an unowned container')
            _stop(backend, previous)
        for directory in backend.host_dirs():
            os.makedirs(directory, exist_ok=True)
        phase('docker_version', docker.command() + ['version'], 30)
        phase('compose_version', docker.command() + ['compose', 'version'], 30)
        phase('docker_runtime', docker.command() + ['info', '--format', '{{json .}}'], 30)
        for i, command in enumerate(commands):
            phase(f'build_{i}', command, 14400 if report['host']['architecture'] in ('aarch64', 'arm64') else 2400)
        run_dir, process = start(loaded, backend, args)
        report['simulation_run'] = run_dir
        phase('container_environment', backend.exec_command(docker.command(),
            'set -e; uname -m; cat /etc/os-release; gz sim --version; '
            'dpkg-query -W; printenv ROS_DISTRO GZ_PARTITION ROS_DOMAIN_ID'), 60)
        phase('autonomy', check, 420 * (MACOS_CHECK_WALL_SCALE if hostgpu.host_kind() == 'macos' else 1))
        report['status'] = 'pass'
    except (Abort, RuntimeError, OSError, subprocess.TimeoutExpired, KeyboardInterrupt) as error:
        report['status'], report['error'] = 'fail', str(error) or 'Interrupted'
        say(str(error))
    finally:
        candidate = run_dir or (runs.current() if runs.current() != previous else None)
        report['simulation_run'] = candidate
        try:
            if candidate:
                _stop(backend, candidate, process)
            if _running(backend):
                report['status'] = 'fail'
                report['shutdown_error'] = 'Container remains running'
        finally:
            with open(os.path.join(folder, 'verification.json'), 'w') as f:
                json.dump(report, f, indent=2)
            say(f'Autonomy verification: {report["status"].upper()}. Results: {folder}')
    return 0 if report['status'] == 'pass' else 1


def _check_saved_map(args):
    """Map, seal, restart elsewhere, relocalize, navigate, and reject bad origin."""
    import copy
    import json
    import shlex
    import shutil
    import tempfile

    scenario_path = os.path.join(paths.SCENARIOS_DIR, 'jetson_autonomy.yaml')
    mapping, backend = _load_scenario(scenario_path, 'nav')
    mapping['mapping_only'] = True
    _check_deps(backend)
    if not args.dry_run and not docker.ensure_access(say):
        return 1
    dock_env, gpu_file = _docker_for(backend, mapping, args.dry_run)
    commands = backend.prepare_commands(dock_env, image_present=False,
        workspace_built=False, gpu_file=gpu_file)
    # Saved-map acceptance targets the production ROS action directly. It does
    # not need the operator bridge or its fixed host port.
    args.view, args.no_bridge, args.autonomy_profile = 'headless', True, 'practice'
    args.source_mode, args.controls_checkout = None, ''
    args.dev_max_linear_speed, args.verify_controls = None, False
    dock = ['docker'] if args.dry_run else docker.command()

    def navigation_acceptance(output, saved_map, start):
        shell = ('set -e; python3 /arc/simulation/arc_checks/check_autonomy.py '
                 '--profile practice --output-dir ' + shlex.quote(output) +
                 f' --expected-start-x {start[0]:g} --expected-start-y {start[1]:g}')
        if hostgpu.host_kind() == 'macos':
            shell += f' --wall-scale {MACOS_CHECK_WALL_SCALE:g}'
        shell += ' --saved-map ' + shlex.quote(savedmap.container_path(saved_map))
        return backend.exec_command(dock, shell)

    mapping_acceptance = backend.exec_command(dock,
        'set -e; nodes=$(ros2 node list); echo "$nodes"; '
        'grep -qx /octomap_server <<<"$nodes"; '
        'grep -qx /mapping_cloud_filter <<<"$nodes"; '
        '! grep -qx /controller_server <<<"$nodes"; '
        '! grep -qx /planner_server <<<"$nodes"; '
        + ''.join(f'timeout {gazebo.ros_cli_s(60)} ros2 topic echo --once {topic} {kind} >/dev/null '
                  f'|| {{ echo "no message on {topic}"; exit 1; }}; '
                  for topic, kind in (('/mapping/cloud_filtered', 'sensor_msgs/msg/PointCloud2'),
                                      ('/mapping/occupancy', 'nav_msgs/msg/OccupancyGrid'),
                                      ('/map', 'nav_msgs/msg/OccupancyGrid')))
        + f'source=$(timeout {gazebo.ros_cli_s(10)} ros2 topic echo --once --field data '
        '/odin1/localization_source std_msgs/msg/String) || '
        '{ echo "no message on /odin1/localization_source"; exit 1; }; '
        'grep -q "MAPPING OUTPUT" <<<"$source" || '
        '{ echo "localization source is not MAPPING OUTPUT: $source"; exit 1; }')

    if args.dry_run:
        for command in commands:
            _run(command, True)
        start(mapping, backend, args)
        _run(mapping_acceptance, True)
        free, occupied = savedmap.thresholds()
        _run(backend.exec_command(dock, savedmap.save_shell(
            '/runs/<mapping run>/maps/' + savedmap.DEFAULT_NAME, free, occupied)), True)
        say('then restart at (-1.2, -1.5), localize on the paired map, and navigate')
        return 0

    _interrupt_on_signals()
    os.makedirs(paths.RUNS_DIR, exist_ok=True)
    folder = tempfile.mkdtemp(prefix=time.strftime('%Y%m%d-%H%M%S-') +
                              'saved-map-verification-', dir=paths.RUNS_DIR)
    inside = '/runs/' + os.path.basename(folder)
    report = {'status': 'running', 'checks': {}, 'mapping_run': None,
              'navigation_run': None, 'saved_map': None,
              'mapping_spawn': [-1.8, -1.5], 'navigation_spawn': [-1.2, -1.5],
              'host': hostgpu.environment_report(), 'gpu_overlay': gpu_file}
    run_dir = process = None
    previous = runs.current()

    def phase(name, command, timeout):
        say(f'{name}: log {folder}/{name}.log')
        with open(os.path.join(folder, name + '.log'), 'w') as log:
            code = _run(command, False, stdout=log, stderr=subprocess.STDOUT, timeout=timeout)
        report['checks'][name] = code
        if code:
            raise Abort(f'{name} failed; logs saved in {folder}')

    def stop_current():
        nonlocal run_dir, process
        candidate = run_dir or (runs.current() if runs.current() != previous else None)
        if candidate:
            _stop(backend, candidate, process)
        run_dir = process = None

    try:
        if _running(backend):
            old = runs.read(previous) or {}
            if old.get('container') != backend.CONTAINER or old.get('state') == 'stopped':
                raise Abort('Refusing to stop an unowned container')
            _stop(backend, previous)
        for directory in backend.host_dirs():
            os.makedirs(directory, exist_ok=True)
        for index, command in enumerate(commands):
            timeout = 14400 if report['host']['architecture'] in ('aarch64', 'arm64') else 2400
            phase(f'build_{index}', command, timeout)

        # 1. Production cloud filter + calibrated OctoMap + 2D projection.
        run_dir, process = start(mapping, backend, args)
        report['mapping_run'] = run_dir
        phase('mapping', mapping_acceptance, 120)

        # 2. Save the Nav2 grid, OctoMap, and an explicit simulated-Odin frame pair.
        host = _save_map(savedmap.DEFAULT_NAME)
        saved = os.path.join(host, savedmap.MAP_FILE)
        report['saved_map'], report['checks']['save'] = saved, 0
        stop_current()
        if _running(backend):
            raise Abort('The mapping run did not stop')

        # 3. A different spawn gives the new Odin odom frame a different origin.
        navigation, backend = _load_scenario(scenario_path, 'nav', saved)
        navigation = copy.deepcopy(navigation)
        robot = backend.sentry(navigation)
        robot['spawn'].update(x=-1.2, y=-1.5, yaw=0.0, name=None)
        run_dir, process = start(navigation, backend, args)
        report['navigation_run'] = run_dir
        phase('saved_map_relocalization', navigation_acceptance(
            inside + '/navigation', saved, (-1.2, -1.5)),
            420 * (MACOS_CHECK_WALL_SCALE if hostgpu.host_kind() == 'macos' else 1))
        stop_current()

        # 4. Break only the Nav2 origin. Pair validation must reject it.
        bad_dir = os.path.join(folder, 'wrong-origin-map')
        shutil.copytree(host, bad_dir)
        bad_map = os.path.join(bad_dir, savedmap.MAP_FILE)
        import yaml
        with open(bad_map, encoding='utf-8') as handle:
            bad_data = yaml.safe_load(handle)
        bad_data['origin'][0] = float(bad_data['origin'][0]) + 1.0
        with open(bad_map, 'w', encoding='utf-8') as handle:
            yaml.safe_dump(bad_data, handle, sort_keys=False)
        problems = savedmap.problems(bad_map)
        if not any('origin' in problem for problem in problems):
            raise Abort('Wrong-origin map was not rejected')
        report['checks']['wrong_origin_rejected'] = 0
        report['wrong_origin_error'] = problems
        report['status'] = 'pass'
    except (Abort, RuntimeError, OSError, subprocess.TimeoutExpired, KeyboardInterrupt) as error:
        report['status'], report['error'] = 'fail', str(error) or 'Interrupted'
        say(str(error))
    finally:
        try:
            stop_current()
            if _running(backend):
                report['status'] = 'fail'
                report['shutdown_error'] = 'Container remains running'
        finally:
            with open(os.path.join(folder, 'verification.json'), 'w') as handle:
                json.dump(report, handle, indent=2)
            say(f'Saved-map verification: {report["status"].upper()}. Results: {folder}')
    return 0 if report['status'] == 'pass' else 1


def _check_mapping(args):
    """Start a mapping-only fixture sim, check/save it, and leave it for RViz."""
    import argparse
    import shlex

    loaded, backend = _load_scenario(
        os.path.join(paths.SCENARIOS_DIR, 'check_mapping.yaml'), 'configured')
    loaded['mapping_only'] = True
    args.autonomy_profile, args.no_bridge = 'practice', True
    args.source_mode = 'local'
    args.controls_checkout = paths.dep('controls_odin1_nav')
    args.dev_max_linear_speed, args.verify_controls = None, False
    args.view = 'headless' if args.headless else 'visual'
    _interrupt_on_signals()
    if not args.dry_run:
        if not docker.ensure_access(say):
            return 1
        if _running(backend):
            raise Abort('A simulator is already running. Stop it with ./arc down before this check.')
    run_dir = process = None
    try:
        run_dir, process = start(loaded, backend, args)
        inside = '/runs/' + os.path.basename(run_dir)
        command = backend.exec_command(['docker'] if args.dry_run else docker.command(),
            'python3 /arc/simulation/arc_checks/check_mapping.py --output-dir ' + shlex.quote(inside))
        if _run(command, args.dry_run, timeout=260):
            raise Abort('Mapping check failed; see ' + str(run_dir))
        if args.dry_run:
            free, occupied = savedmap.thresholds()
            _run(backend.exec_command(['docker'], savedmap.save_shell(
                inside + '/maps/' + savedmap.DEFAULT_NAME, free, occupied)), True)
            say('then open RViz; leave mapping running for inspection; ./arc down stops it')
            return 0
        host = _save_map(savedmap.DEFAULT_NAME)
        say('Mapping check PASS. OctoMap and Nav2 map: ' + host)
        if not args.headless and os.environ.get('DISPLAY'):
            if cmd_view(argparse.Namespace(which='rviz', dry_run=False)):
                raise Abort('RViz did not open; the saved maps remain in ' + host)
        elif not args.headless:
            say('No DISPLAY: RViz cannot open here. Use --headless on SSH or run from a desktop.')
        if args.headless:
            _stop(backend, run_dir, process)
        else:
            say('Mapping-only test instance remains open. Stop it with ./arc down.')
        return 0
    except (Exception, KeyboardInterrupt):
        if run_dir and not args.dry_run:
            _stop(backend, run_dir, process)
        raise


def cmd_check(args):
    if getattr(args, 'mapping', False):
        return _check_mapping(args)
    if getattr(args, 'saved_map', False):
        return _check_saved_map(args)
    if getattr(args, 'autonomy', False):
        return _check_autonomy(args)
    if getattr(args, 'hardware', False):
        return _check_hardware(args)
    ok = True if args.live_only else offline_checks()
    if args.live or args.live_only:
        loaded, backend = _load_scenario(args.scenario)
        if not args.dry_run:
            _interrupt_on_signals()
        dock = docker.command() if not args.dry_run else ['docker']
        already = (not args.dry_run and docker.ensure_access(say)
                   and _running(backend))
        if already:
            # Check the active run as it was actually configured. Battle
            # Practice may be manual, Nav2, or Match Autonomy without changing
            # scenario files.
            active = runs.read(runs.current()) or {}
            if active.get('scenario'):
                loaded, backend = _run_scenario(active)
                loaded['autonomy_profile'] = active.get('autonomy_profile', 'validation')
        process = run_dir = None
        try:
            if not already:
                say('\nNo simulation running; starting one, headless, for the live checks.')
                args.view, args.no_bridge = 'headless', True
                run_dir, process = start(loaded, backend, args)
            ok = run_checks(loaded, backend, args.dry_run,
                            run_dir or (runs.current() if already else None),
                            args.min_rtf) and ok
        finally:
            if run_dir and not already:
                _stop(backend, run_dir, process, args.dry_run)
        del dock
    say('\nALL CHECKS PASSED' if ok else '\nCHECKS FAILED')
    return 0 if ok else 1


# ---------------------------------------------------------------- small commands

def cmd_scenario(args):
    ok = True
    for path in args.files:
        try:
            loaded = scenario_mod.load(path, control_mode)
            say(scenario_mod.describe(loaded))
            problems = get_backend(loaded['backend']).capability_errors(loaded)
            for p in problems:
                say(f'  not runnable yet: {p}')
        except scenario_mod.ScenarioError as error:
            ok = False
            say(f'{path}: INVALID\n  ' + '\n  '.join(error.problems))
    return 0 if ok else 1


def cmd_contract(args):
    text = contract.render_markdown()
    if args.action == 'doc':
        with open(contract.CONTRACT_MD, 'w', encoding='utf-8') as handle:
            handle.write(text)
        say(f'wrote {contract.CONTRACT_MD}')
        return 0
    with open(contract.CONTRACT_MD, encoding='utf-8') as handle:
        current = handle.read()
    if current != text:
        say('contract/CONTRACT.md is out of date. Run: ./arc contract doc')
        return 1
    say('contract/CONTRACT.md matches contract/interfaces.yaml')
    return 0


def cmd_deps(args):
    if args.action == 'status':
        return cmd_status(argparse.Namespace())
    unreachable = []
    moved = repos.propose(write=args.write, log=say, unreachable=unreachable)
    if not moved:
        if unreachable:
            say(f'The reachable pins are current; NOT checked: {", ".join(unreachable)}.')
            return 1
        say('Every pin is at the head of the branch it tracks.')
        return 0
    for name, (old, new) in moved.items():
        say(f'{name}: {old[:7]} -> {new[:7]}')
    say('arc.repos updated; review and commit it in a merge request.' if args.write else
        'Run with --write to update arc.repos.')
    if unreachable:
        say(f'NOT checked: {", ".join(unreachable)}.')
        return 1
    return 0


def cmd_launcher(args):
    from . import launcher
    return launcher.main(args.port, open_browser=not args.no_browser)


def cmd_bench(args):
    bench = os.path.join(paths.REPO_ROOT, 'bench')
    if args.action == 'gate1':
        script = os.path.join(bench, 'installability', f'check_{args.backend}.sh')
        return _run(['bash', script], args.dry_run)
    if args.action == 'summarize':
        return _run([sys.executable, os.path.join(bench, 'summarize.py')], args.dry_run)
    say('See docs/BENCHMARK.md.')
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(prog='arc', description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest='command', required=True)

    p = sub.add_parser('bootstrap', help='fetch pinned repositories and build what runs need')
    p.add_argument('--only', nargs='+', metavar='REPO', help='fetch only these repositories')
    p.add_argument('--fetch-only', action='store_true', help='do not build the image or workspace')
    p.add_argument('--rebuild', action='store_true',
                   help='kept for old scripts: bootstrap always updates the image and workspace')
    p.add_argument('--dry-run', action='store_true')
    p.add_argument('--shooter', action='store_true', help='build the optional native RMOSS practice shooter')
    p.set_defaults(func=cmd_bootstrap)

    p = sub.add_parser('up', help='start one world in this terminal; Ctrl+C stops it')
    p.add_argument('scenario', nargs='?', default=scenario_mod.DEFAULT_SCENARIO)
    mode = p.add_mutually_exclusive_group()
    mode.add_argument('--drive', action='store_true',
                      help='after start, drive from the keyboard in this terminal')
    mode.add_argument('--detach', action='store_true', help='return once the world is ready')
    p.add_argument('--check', action='store_true', help='run the live checks once ready')
    view = p.add_mutually_exclusive_group()
    view.add_argument('--headless', action='store_true',
                      help='Headless / Testing: no windows can open (CI, SSH, the AGX). '
                           'Default: Visual, where Gazebo and RViz open on demand')
    view.add_argument('--debug-gui', action='store_true',
                      help='the Gazebo and RViz windows from the start (physics debugging)')
    p.add_argument('--foxglove', action='store_true', help=argparse.SUPPRESS)
    p.add_argument('--autonomy-profile', choices=['practice', 'validation'], default='validation',
                   help='practice: no POV camera or wheel diagnostic, 100 Hz ROS clock '
                        '(XML strategy retained for Match Autonomy); validation: full configuration')
    p.add_argument('--no-bridge', action='store_true',
                   help='do not start the dashboard bridge (benchmarks; the live map needs it)')
    p.add_argument('--dry-run', action='store_true')
    p.add_argument('--control-mode', choices=['manual', 'nav', 'aim', 'full', 'configured'])
    p.add_argument('--saved-map', metavar='NAV2_MAP_YAML',
                   help='localize and navigate on a paired map saved by ./arc map save')
    p.add_argument('--source-mode', choices=['stable', 'local'])
    p.add_argument('--controls-checkout', default='')
    p.add_argument('--dev-max-linear-speed', type=float)
    p.add_argument('--verify-controls', action='store_true')
    p.set_defaults(func=cmd_up)

    p = sub.add_parser('control', help='the controller for the running world, in this terminal')
    p.add_argument('--dry-run', action='store_true')
    p.set_defaults(func=cmd_control)

    p = sub.add_parser('view', help='open the Gazebo GUI or RViz on the running world')
    p.add_argument('which', choices=['gazebo', 'rviz'])
    p.add_argument('--dry-run', action='store_true')
    p.set_defaults(func=cmd_view)

    p = sub.add_parser('reset', help='put the target, the robots or the whole scenario back')
    p.add_argument('what', choices=['target', 'robots', 'scenario'])
    p.add_argument('--dry-run', action='store_true')
    p.set_defaults(func=cmd_reset)

    p = sub.add_parser('record', help="record a ROS bag into the current run's folder")
    p.add_argument('action', choices=['start', 'stop', 'status'])
    p.add_argument('--with-cloud', action='store_true', help='also the Odin1 cloud (~7 MB/s)')
    p.add_argument('--dry-run', action='store_true')
    p.set_defaults(func=cmd_record)

    p = sub.add_parser('mark', help='bookmark the current run, e.g. ./arc mark lost lock here')
    p.add_argument('text', nargs='+')
    p.set_defaults(func=cmd_mark)

    p = sub.add_parser('parity', help='real-vs-simulated interface report (saved with the run)')
    p.add_argument('--drive', action='store_true',
                   help='also the chassis command-response checks: MOVES the robot')
    p.add_argument('--static', action='store_true', help='the matrix only, no live checks')
    p.add_argument('--dry-run', action='store_true')
    p.set_defaults(func=cmd_parity)

    p = sub.add_parser('match', help='the placeholder game state of the current run')
    p.add_argument('action', choices=['start', 'pause', 'reset', 'status', 'set'])
    p.add_argument('values', nargs='*', help='set: ROBOT_ID hp|ammo|heat|alive VALUE')
    p.set_defaults(func=cmd_match)

    p = sub.add_parser('runs', help='saved runs and their summaries')
    p.add_argument('action', nargs='?', choices=['list', 'show'], default='list')
    p.add_argument('run', nargs='?', help='show: a run folder name, or last')
    p.add_argument('--limit', type=int, default=20)
    p.add_argument('--json', action='store_true')
    p.set_defaults(func=cmd_runs)

    p = sub.add_parser('map', help='save or list paired simulation maps')
    p.add_argument('action', choices=['save', 'list'])
    p.add_argument('name', nargs='?', default=savedmap.DEFAULT_NAME)
    p.add_argument('--json', action='store_true')
    p.add_argument('--dry-run', action='store_true')
    p.set_defaults(func=cmd_map)

    p = sub.add_parser('test', help="the simulator packages' unit tests, in the image")
    p.add_argument('--dry-run', action='store_true')
    p.set_defaults(func=cmd_test)

    p = sub.add_parser('down', help='stop the current run')
    p.add_argument('--dry-run', action='store_true')
    p.set_defaults(func=cmd_down)

    p = sub.add_parser('status', help='dependencies and the current run')
    p.add_argument('--json', action='store_true', help='machine-readable')
    p.set_defaults(func=cmd_status)

    p = sub.add_parser('launcher', help='the launcher page (also: ./arc with no command)')
    p.add_argument('--port', type=int, default=8766, help='0 picks a free port')
    p.add_argument('--no-browser', action='store_true', help='print the address, open nothing')
    p.set_defaults(func=cmd_launcher)

    p = sub.add_parser('check', help='offline checks; --live also checks a running world')
    p.add_argument('--mapping', action='store_true',
                   help='check the OctoMap floor tolerance in a dedicated mapping-only sim; open RViz and retain it')
    p.add_argument('--headless', action='store_true',
                   help='mapping check: no windows; stop the test instance after saving')
    p.add_argument('--autonomy', action='store_true',
                   help='build, run production autonomy around an obstacle, save logs, shut down')
    p.add_argument('--saved-map', action='store_true',
                   help='map, save, relocalize from a different spawn, navigate, and reject a bad origin')
    p.add_argument('--hardware', action='store_true',
                   help='incremental build, production serial and camera verification, logs, clean shutdown')
    p.add_argument('--live', action='store_true',
                   help='also run the simulator checks, starting a world if none is running')
    p.add_argument('scenario', nargs='?', default=os.path.join(
        paths.SCENARIOS_DIR, 'check_opponent_spin.yaml'))
    p.add_argument('--live-only', action='store_true',
                   help='only the live checks (no unit tests); implies --live')
    p.add_argument('--min-rtf', type=float, default=None)
    p.add_argument('--dry-run', action='store_true')
    p.set_defaults(func=cmd_check)

    p = sub.add_parser('scenario', help='scenario files')
    p.add_argument('action', choices=['validate'])
    p.add_argument('files', nargs='+')
    p.set_defaults(func=cmd_scenario)

    p = sub.add_parser('contract', help='the simulator-to-stack contract')
    p.add_argument('action', choices=['doc', 'check'])
    p.set_defaults(func=cmd_contract)

    p = sub.add_parser('deps', help='dependency pins')
    p.add_argument('action', choices=['status', 'propose'])
    p.add_argument('--write', action='store_true', help='propose: write new pins to arc.repos')
    p.set_defaults(func=cmd_deps)

    p = sub.add_parser('bench', help='AGX benchmark scaffolding')
    p.add_argument('action', choices=['gate1', 'summarize', 'help'])
    p.add_argument('backend', nargs='?', choices=['gazebo'], default='gazebo')
    p.add_argument('--dry-run', action='store_true')
    p.set_defaults(func=cmd_bench)

    argv = sys.argv[1:] if argv is None else argv
    args = parser.parse_args(argv or ['launcher'])
    try:
        return args.func(args)
    except Abort as error:
        say(f'\nERROR: {error}')
        return 1
    except KeyboardInterrupt:
        say('Interrupted.')
        return 130
    except (repos.ManifestError, RuntimeError) as error:
        say(f'\nERROR: {error}')
        return 1


if __name__ == '__main__':
    sys.exit(main())
