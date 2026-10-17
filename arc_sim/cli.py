"""`./arc`: one command for the ARC simulator.

    ./arc bootstrap            fetch the pinned repositories, build what a run needs
    ./arc up [SCENARIO]        start one world; Ctrl+C stops everything
    ./arc down                 stop the current run, from any terminal
    ./arc status               what is running, and whether the deps are at their pins
    ./arc check [--live]       offline checks; --live also runs the simulator checks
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

from . import contract, docker, paths, repos, runs, scenario as scenario_mod
from .backends import get as get_backend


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
    if failures and any(f.startswith('controls_odin1_nav') for f in failures):
        say('controls_odin1_nav is needed to run anything; stopping here.')
        return 1
    say('\nPreparing the Gazebo backend (image and workspace) ...')
    backend = get_backend('gazebo')
    if not args.dry_run:
        problem = docker.gpu_problem()
        if problem:
            say(f'ERROR: {problem}')
            return 1
        if not docker.ensure_access(say):
            return 1
    image = True if args.dry_run else docker.image_exists(backend.IMAGE)
    steps = backend.prepare_commands(image_present=image and not args.rebuild,
                                     workspace_built=backend.built() and not args.rebuild)
    if not steps:
        say('  image and workspace already built (use --rebuild to force)')
    for step in steps:
        if _run(step, args.dry_run) != 0:
            say(f'FAILED: {_quote(step)}')
            return 1
    say('\nBootstrap finished.' if not failures else
        '\nBootstrap finished with failures above; runs that need those repositories '
        'will not work.')
    return 1 if failures else 0


# ---------------------------------------------------------------- up / down

def _load_scenario(path):
    try:
        loaded = scenario_mod.load(path)
    except scenario_mod.ScenarioError as error:
        raise Abort(f'Invalid scenario {error.path}:\n  ' + '\n  '.join(error.problems))
    backend = get_backend(loaded['backend'])
    problems = backend.capability_errors(loaded)
    if problems:
        raise Abort(f'{loaded["name"]}: the {loaded["backend"]} backend cannot run this '
                    'scenario yet:\n  ' + '\n  '.join(problems))
    return loaded, backend


def _check_deps():
    state = repos.describe('controls_odin1_nav', repos.pins()['controls_odin1_nav'])
    if not state['present']:
        raise Abort('controls_odin1_nav is not checked out. Run: ./arc bootstrap')
    if not state['at_pin']:
        where = state['head'][:7] if state['head'] else 'no commit'
        say(f'WARNING: controls_odin1_nav is at {where}, not the pin '
            f'{state["pin"][:7]}. Run ./arc bootstrap to return to the pin.')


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
    argv = backend.stop_command(docker.command())
    # If Docker cannot be asked, try the stop anyway: stopping a container that
    # is not there fails harmlessly.
    if _running(backend, strict=False) is not False:
        subprocess.run(argv, capture_output=True)
    state = runs.read(run_dir) or {}
    pgid = state.get('pgid')
    if process is not None and process.poll() is None:
        pgid = os.getpgid(process.pid)
    if pgid:
        for sig, wait in ((signal.SIGTERM, 10), (signal.SIGKILL, 0)):
            try:
                os.killpg(pgid, sig)
            except ProcessLookupError:
                break
            for _ in range(wait * 10):
                try:
                    os.killpg(pgid, 0)
                except ProcessLookupError:
                    break
                time.sleep(0.1)
    runs.write(run_dir, state='stopped', stopped_at=time.time())
    say('Stopped.')


def start(loaded, backend, args):
    """Start the world and wait for the gates. Returns (run_dir, process)."""
    _check_deps()
    if args.dry_run:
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
        missing = backend.prepare_commands(docker.image_exists(backend.IMAGE), backend.built())
        if missing:
            raise Abort('The Gazebo image or workspace is not built. Run: ./arc bootstrap')
        # run-sim.sh will call `sudo docker` itself, from the background. Prove
        # that works, started the same way, before launching anything.
        problem = docker.background_access_problem()
        if problem:
            raise Abort('Docker needs sudo here, and the simulator would call it from a '
                        f'background process where it cannot ask for a password.\n  {problem}\n'
                        'Nothing was started. Fix it for good (recommended):\n'
                        f'  {docker.GROUP_FIX}')
        if docker.needs_sudo():
            say('Docker: sudo login verified for background use.')
        run_dir = runs.create(loaded)
    say(f'Starting {loaded["name"]}: {backend.summary(loaded)}')
    argv = backend.start_command(loaded)
    env = backend.env(loaded)
    say(f'  $ {" ".join(f"{k}={v}" for k, v in env.items())} {_quote(argv)}')
    if args.dry_run:
        _wait_gates(backend, loaded, run_dir, None, True)
        return run_dir, None
    log_path = os.path.join(run_dir, 'backend.log')
    # Started exactly as background_access_problem() just tested: on a
    # pseudo-terminal, in arc's session, in its own process group.
    process = docker.spawn_background(argv, log_path, env)
    runs.write(run_dir, state='starting', started_at=time.time(), backend=loaded['backend'],
               scenario=loaded['path'], container=backend.CONTAINER, pid=process.pid,
               pgid=os.getpgid(process.pid), argv=[str(a) for a in argv])
    say(f'  log: {log_path}')
    try:
        _wait_gates(backend, loaded, run_dir, process, False)
    except Abort:
        for line in _tail(log_path):
            say('  | ' + line.rstrip())
        _stop(backend, run_dir, process)
        raise
    runs.write(run_dir, state='ready')
    return run_dir, process


def run_checks(loaded, backend, dry_run, min_rtf=None):
    say('\nChecks (the existing checkers, unchanged):')
    failed = []
    for name, argv in backend.check_commands(loaded, min_rtf=min_rtf):
        say(f'\n=== {name} ===')
        code = _run(argv, dry_run, env=backend.env(loaded))
        if code != 0:
            failed.append(name)
    say('')
    say('LIVE CHECKS PASSED' if not failed else f'LIVE CHECKS FAILED: {", ".join(failed)}')
    return not failed


def cmd_up(args):
    loaded, backend = _load_scenario(args.scenario)
    run_dir, process = start(loaded, backend, args)
    if args.dry_run:
        if args.check:
            run_checks(loaded, backend, True)
        say('\n(dry run: nothing was started)')
        return 0
    stopping = {'flag': False}

    def on_signal(signum, frame):
        stopping['flag'] = True
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, on_signal)
    say(f'\nREADY. {backend.summary(loaded)}')
    try:
        if args.check:
            run_checks(loaded, backend, False)
        if args.detach:
            say('Running in the background. Stop it with: ./arc down')
            return 0
        if args.drive:
            say('Keyboard drive on /cmd_vel (W/S, A/D, Q/E; Esc quits and stops the sim).')
            subprocess.run(backend.drive_command(), env=dict(os.environ, **backend.env(loaded)))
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


def cmd_status(args):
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


def cmd_check(args):
    ok = offline_checks()
    if args.live:
        loaded, backend = _load_scenario(args.scenario)
        dock = docker.command() if not args.dry_run else ['docker']
        already = (not args.dry_run and docker.ensure_access(say)
                   and _running(backend))
        process = run_dir = None
        try:
            if not already:
                say('\nNo simulation running; starting one for the live checks.')
                run_dir, process = start(loaded, backend, args)
            ok = run_checks(loaded, backend, args.dry_run, args.min_rtf) and ok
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
            loaded = scenario_mod.load(path)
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
    p.add_argument('--fetch-only', action='store_true', help='do not build the Gazebo image')
    p.add_argument('--rebuild', action='store_true', help='rebuild the image and workspace')
    p.add_argument('--dry-run', action='store_true')
    p.set_defaults(func=cmd_bootstrap)

    p = sub.add_parser('up', help='start one world in this terminal; Ctrl+C stops it')
    p.add_argument('scenario', nargs='?', default=scenario_mod.DEFAULT_SCENARIO)
    mode = p.add_mutually_exclusive_group()
    mode.add_argument('--drive', action='store_true',
                      help='after start, drive from the keyboard in this terminal')
    mode.add_argument('--detach', action='store_true', help='return once the world is ready')
    p.add_argument('--check', action='store_true', help='run the live checks once ready')
    p.add_argument('--dry-run', action='store_true')
    p.set_defaults(func=cmd_up)

    p = sub.add_parser('down', help='stop the current run')
    p.add_argument('--dry-run', action='store_true')
    p.set_defaults(func=cmd_down)

    p = sub.add_parser('status', help='dependencies and the current run')
    p.set_defaults(func=cmd_status)

    p = sub.add_parser('check', help='offline checks; --live also checks a running world')
    p.add_argument('--live', action='store_true',
                   help='also run the simulator checks, starting a world if none is running')
    p.add_argument('scenario', nargs='?', default=os.path.join(
        paths.SCENARIOS_DIR, 'sentry_solo_headless.yaml'))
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
    p.add_argument('backend', nargs='?', choices=['gazebo', 'maniskill'], default='gazebo')
    p.add_argument('--dry-run', action='store_true')
    p.set_defaults(func=cmd_bench)

    args = parser.parse_args(argv)
    try:
        return args.func(args)
    except Abort as error:
        say(f'\nERROR: {error}')
        return 1
    except (repos.ManifestError, RuntimeError) as error:
        say(f'\nERROR: {error}')
        return 1


if __name__ == '__main__':
    sys.exit(main())
