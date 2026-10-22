#!/usr/bin/env python3
"""Run one benchmark configuration and write one JSON result per repeat.

    python3 bench/run.py D                      # config D on the gazebo backend
    python3 bench/run.py B --repeats 1 --duration 120
    python3 bench/run.py D --dry-run

For each repeat: start the world with `./arc up --detach`, take the startup
times from its readiness gates, let it warm up, then for DURATION seconds
sample system load (bench/collect.sh) while the EXISTING smoke check measures
the real-time factor and every topic rate against /clock. Then `./arc down`.

Results go to bench/results/<time>-<host>-<backend>-<config>-r<n>.json;
`./arc bench summarize` turns them into bench/RESULTS.md.
"""
import argparse
import csv
import json
import os
import platform
import re
import shlex
import socket
import statistics
import subprocess
import sys
import threading
import time

import yaml

REPO = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
sys.path.insert(0, REPO)
from arc_sim import docker, repos, runs, scenario  # noqa: E402
from arc_sim.backends import get as get_backend  # noqa: E402

ARC = os.path.join(REPO, 'arc')
RESULTS = os.path.join(REPO, 'bench', 'results')

RATE_LINE = re.compile(r'^(PASS|FAIL)\s+(/\S+)\s+([0-9.]+) Hz sim time')
RTF_LINE = re.compile(r'^(PASS|FAIL)\s+real-time factor\s+([0-9.]+) \(minimum [0-9.]+; '
                      r'([0-9.]+) sim s in ([0-9.]+) wall s\)')
LOG_ERRORS = re.compile(r'\[ERROR\]|Traceback|process has died|Segmentation fault')


def parse_smoke(text):
    """Rates and RTF from smoke_check.py's PASS/FAIL lines."""
    out = {'rates_hz': {}, 'rtf': None, 'smoke_passed': 'SMOKE TEST PASSED' in text}
    for line in text.splitlines():
        line = line.strip()
        m = RATE_LINE.match(line)
        if m:
            out['rates_hz'][m.group(2)] = float(m.group(3))
        m = RTF_LINE.match(line)
        if m:
            out['rtf'] = float(m.group(2))
            out['rtf_window'] = {'sim_s': float(m.group(3)), 'wall_s': float(m.group(4))}
    return out


def parse_samples(path):
    """Summary statistics from collect.sh's CSV."""
    with open(path, newline='', encoding='utf-8') as handle:
        rows = list(csv.DictReader(handle))

    def values(column):
        out = []
        for row in rows:
            try:
                out.append(float(row[column]))
            except (TypeError, ValueError):
                pass
        return out

    def stat(column, how):
        v = values(column)
        return round(how(v), 2) if v else None
    return {
        'samples': len(rows),
        'cpu_pct_mean': stat('cpu_pct', statistics.mean),
        'cpu_pct_max': stat('cpu_pct', max),
        'ram_used_mb_max': stat('ram_used_mb', max),
        'ram_total_mb': stat('ram_total_mb', max),
        'gpu_pct_mean': stat('gpu_pct', statistics.mean),
        'gpu_mem_mb_max': stat('gpu_mem_mb', max),
        'power_mw_mean': stat('power_mw', statistics.mean),
        'temp_c_max': stat('temp_c', max),
    }


def smoke_command(backend, loaded, duration, dock=('docker',)):
    """smoke_check.py in the running container, measuring every enabled sensor."""
    robot = backend.sentry(loaded)
    rates = {'/robot/odometry': 50, '/joint_states': 100}
    if robot['sensors']['odin1_lidar']:
        rates.update({'/odin1/cloud_raw': 15, '/odin1/imu': 200})
    if robot['sensors']['operator_camera']:
        rates['/camera/image'] = 30
    check = ['ros2', 'run', 'sentry_sim', 'smoke_check.py',
             '--duration', str(duration), '--warmup', '5', '--min-rtf', '0']
    for topic, hz in rates.items():
        check += ['--rate', f'{topic}={hz}']
    return backend.exec_command(list(dock), ' '.join(shlex.quote(a) for a in check))


def host_info():
    def first(cmd):
        try:
            return subprocess.run(cmd, capture_output=True, text=True, shell=True,
                                  timeout=10).stdout.strip().splitlines()[0]
        except (IndexError, subprocess.SubprocessError):
            return None
    return {'hostname': socket.gethostname(), 'arch': platform.machine(),
            'kernel': platform.release(), 'l4t': first('head -n 1 /etc/nv_tegra_release'),
            'power_mode': first('nvpmodel -q 2>/dev/null | tail -n 1'),
            'gpu': first('nvidia-smi --query-gpu=name,driver_version --format=csv,noheader')}


def run_once(config, backend_name, path, duration, warmup, repeat, dry_run):
    loaded = scenario.load(path)
    backend = get_backend(backend_name)
    smoke = smoke_command(backend, loaded, duration)
    collect = [os.path.join(REPO, 'bench', 'collect.sh'), '<samples.csv>', str(duration),
               backend.CONTAINER]
    if dry_run:
        for argv in ([ARC, 'up', path, '--detach', '--headless', '--no-bridge'], ['sleep', str(warmup)], collect, smoke,
                     [ARC, 'down']):
            print('  $ ' + ' '.join(argv))
        return None
    stamp = time.strftime('%Y%m%d-%H%M%S')
    started = time.time()
    up = subprocess.run([ARC, 'up', path, '--detach', '--headless', '--no-bridge'], capture_output=True, text=True)
    run_dir = runs.current()
    result = {'config': config, 'backend': backend_name, 'repeat': repeat, 'scenario': path,
              'started': stamp, 'host': host_info(),
              'pins': {n: e['version'] for n, e in repos.pins().items()},
              'up_ok': up.returncode == 0, 'duration_s': duration, 'warmup_s': warmup}
    state = runs.read(run_dir) or {}
    result['startup_s'] = dict(state.get('events', {}), arc_up_wall=round(time.time() - started, 2))
    if up.returncode != 0:
        result['error'] = up.stdout[-2000:]
    else:
        time.sleep(warmup)
        samples = os.path.join(run_dir, 'samples.csv')
        env = dict(os.environ, DOCKER=' '.join(docker.command()))
        collector = threading.Thread(target=subprocess.run, args=(
            [collect[0], samples, str(duration), backend.CONTAINER],), kwargs={'env': env})
        collector.start()
        check = subprocess.run(smoke_command(backend, loaded, duration, docker.command()),
                               capture_output=True, text=True)
        collector.join()
        result.update(parse_smoke(check.stdout))
        result['system'] = parse_samples(samples)
        try:
            result['still_running'] = docker.container_running(backend.CONTAINER)
        except docker.DockerQueryError:
            result['still_running'] = None
    subprocess.run([ARC, 'down'], capture_output=True)
    log = os.path.join(run_dir, 'backend.log') if run_dir else None
    if log and os.path.exists(log):
        with open(log, encoding='utf-8', errors='replace') as handle:
            result['log_errors'] = sum(1 for line in handle if LOG_ERRORS.search(line))
    os.makedirs(RESULTS, exist_ok=True)
    out = os.path.join(RESULTS, f'{stamp}-{socket.gethostname()}-{backend_name}-'
                                f'{config}-r{repeat}.json')
    with open(out, 'w', encoding='utf-8') as handle:
        json.dump(result, handle, indent=2, sort_keys=True)
    print(f'  wrote {out}')
    return result


def main():
    with open(os.path.join(REPO, 'bench', 'configs.yaml'), encoding='utf-8') as handle:
        configs = yaml.safe_load(handle)
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('config', choices=sorted(configs['configs']))
    parser.add_argument('--backend', default='gazebo', choices=['gazebo'])
    parser.add_argument('--duration', type=int, default=configs['duration_s'])
    parser.add_argument('--warmup', type=int, default=configs['warmup_s'])
    parser.add_argument('--repeats', type=int, default=configs['repeats'])
    parser.add_argument('--dry-run', action='store_true')
    args = parser.parse_args()
    entry = configs['configs'][args.config]
    path = entry['scenario'].get(args.backend)
    if not path:
        print(f'Config {args.config} is not runnable on {args.backend} yet: '
              f'{entry.get("blocked_by", "no scenario for this backend")}')
        return 2
    path = os.path.join(REPO, path)
    print(f'Config {args.config} ({entry["what"]}) on {args.backend}: {args.repeats} x '
          f'{args.duration} s after {args.warmup} s warm-up')
    for repeat in range(1, args.repeats + 1):
        print(f'repeat {repeat}:')
        run_once(args.config, args.backend, path, args.duration, args.warmup, repeat,
                 args.dry_run)
    return 0


if __name__ == '__main__':
    sys.exit(main())
