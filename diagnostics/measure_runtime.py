#!/usr/bin/env python3
"""Record a 20-second ready Jetson-autonomy CPU/RTF sample.

Run on the Jetson: python3 diagnostics/measure_runtime.py UNIQUE_LABEL
Uses existing sudo access. Does not start, stop, or send goals to the simulator.
"""
import argparse
import json
import os
from pathlib import Path
import re
import subprocess
import time

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('label', help='Unique output filename prefix')
args = parser.parse_args()
if not re.fullmatch(r'[A-Za-z0-9_-]+', args.label):
    parser.error('label must contain only letters, digits, underscores and hyphens')
output = Path(__file__).resolve().parent
repo = output.parent
if (output / (args.label + '.json')).exists():
    parser.error('that measurement already exists; choose a new label')


def command(*argv):
    return subprocess.check_output(argv, text=True)


def identity():
    directory = (repo / 'runs/current').resolve()
    state = json.loads((directory / 'run.json').read_text())
    if state.get('state') != 'ready' or Path(state['scenario']).stem != 'jetson_autonomy':
        raise RuntimeError('A ready jetson_autonomy run is required')
    container = command('sudo', '-n', 'docker', 'inspect', '--format', '{{.Id}}', 'arc-sim').strip()
    return directory.name, container, state


def processes():
    rows = command('sudo', '-n', 'docker', 'top', 'arc-sim', '-eo', 'pid,ppid,args').splitlines()[1:]
    result = {}
    for row in rows:
        pid, ppid, argv = row.split(None, 2)
        try:
            fields = Path('/proc', pid, 'stat').read_text().split(') ', 1)[1].split()
            result[pid] = dict(ppid=ppid, args=argv, ticks=int(fields[11]) + int(fields[12]))
        except FileNotFoundError:
            pass  # A transient process exited during collection.
    return result


def seconds(block, field):
    match = re.search(field + r' \{([^}]+)\}', block)
    if not match:
        raise RuntimeError('Missing Gazebo ' + field)
    sec = re.search(r'\bsec: (\d+)', match[1])
    nsec = re.search(r'nsec: (\d+)', match[1])
    return (int(sec[1]) if sec else 0) + (int(nsec[1]) * 1e-9 if nsec else 0)


run_id, container_id, state = identity()
start = processes()
started = time.monotonic()
stats = subprocess.run(['sudo', '-n', 'docker', 'exec', 'arc-sim', 'bash', '-lc',
    'GZ_PARTITION=arc_42 timeout 20 gz topic -e -t /world/test_arena/stats'],
    capture_output=True, text=True)
elapsed = time.monotonic() - started
end = processes()
if identity()[:2] != (run_id, container_id):
    raise RuntimeError('Run changed during measurement; sample rejected')
blocks = re.split(r'\n\n(?=sim_time)', stats.stdout.strip())
if stats.returncode not in (0, 124) or len(blocks) < 2:
    raise RuntimeError('Gazebo statistics unavailable: ' + stats.stderr)
real_delta = seconds(blocks[-1], 'real_time') - seconds(blocks[0], 'real_time')
if real_delta <= 0:
    raise RuntimeError('Gazebo real time did not advance')
rtf = (seconds(blocks[-1], 'sim_time') - seconds(blocks[0], 'sim_time')) / real_delta
rows = []
for pid, process in end.items():
    if pid in start:
        cpu = (process['ticks'] - start[pid]['ticks']) / os.sysconf('SC_CLK_TCK') / elapsed * 100
        rows.append(dict(pid=pid, ppid=process['ppid'], cpu_percent=round(cpu, 2), args=process['args']))
rows.sort(key=lambda row: -row['cpu_percent'])
data = dict(label=args.label, run_id=run_id, container_id=container_id,
    autonomy_profile=state.get('autonomy_profile', 'validation'), argv=state['argv'],
    wall_seconds=elapsed, rtf=rtf, cpu_percent=sum(row['cpu_percent'] for row in rows),
    cpu_definition='ArcSim container process CPU deltas; 100%=one core', processes=rows)
(output / (args.label + '.json')).write_text(json.dumps(data, indent=2))
(output / (args.label + '-gz-stats.txt')).write_text(stats.stdout.rstrip() + '\n')
print(json.dumps({key: data[key] for key in ('label', 'cpu_percent', 'rtf')}, indent=2))
