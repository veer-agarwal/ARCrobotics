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
        rates.update({'/odin1/cloud_raw': 10, '/odin1/imu': 400})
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


def investigate(duration, warmup):
    """One staged, read-only host diagnostic using this benchmark runner and ArcSim."""
    from pathlib import Path
    from concurrent.futures import ThreadPoolExecutor
    from arc_sim import cli, hostgpu
    from arc_sim.launcher import Launcher, _keep_sudo_alive
    backend = get_backend('gazebo')
    if not docker.ensure_access(print):
        return 1
    if docker.container_running(backend.CONTAINER):
        raise RuntimeError('Stop the current simulation before profiling; existing runs are not stopped automatically.')
    if not backend.built():
        raise RuntimeError('Build with ./arc bootstrap before profiling.')
    folder = Path(REPO, 'runs', time.strftime('%Y%m%d-%H%M%S') + '-performance')
    folder.mkdir(parents=True, exist_ok=False)
    report = {'host': hostgpu.environment_report(), 'duration_s': duration,
              'warmup_s': warmup, 'stages': {}, 'observer':
              '1 Hz /proc thread deltas + tegrastats; ROS raw subscriptions add observer cost. '
              'B/C include baseline drivetrain and ROS transport, not bare Gazebo physics. '
              'C retains solo sensor noise; D-F use the existing noise-free autonomy baseline. '}
    (folder / 'report.json').write_text(json.dumps(report, indent=2))
    print(f'Performance evidence: {folder}', flush=True)
    # One raw subscriber per topic measures serialized payload bytes, not guessed ROS bandwidth.
    ros_probe = '''import json,time,rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from rosgraph_msgs.msg import Clock
from rosidl_runtime_py.utilities import get_message
rclpy.init(); n=rclpy.create_node('arc_performance_observer')
counts={}; sizes={}; clocks=[]; subscriptions=[]
def receive(name,data):
 counts[name]=counts.get(name,0)+1; sizes[name]=sizes.get(name,0)+len(data)
 if name=='/clock':
  c=deserialize_message(data,Clock).clock; clocks.append((time.monotonic(),c.sec+c.nanosec*1e-9))
limit=time.monotonic()+5
while time.monotonic()<limit:rclpy.spin_once(n,timeout_sec=.1)
wanted={'/clock','/tf','/joint_states','/robot/odometry','/odin1/cloud_raw','/odin1/cloud_obstacles','/odin1/cloud_clearing','/mapping/cloud_filtered','/map','/camera/image','/odin1/imu'}
for name,types in n.get_topic_names_and_types():
 if name in wanted:subscriptions.append(n.create_subscription(get_message(types[0]),name,lambda data,t=name:receive(t,data),qos_profile_sensor_data,raw=True))
start=time.monotonic()
while time.monotonic()-start<DURATION:rclpy.spin_once(n,timeout_sec=.1)
elapsed=time.monotonic()-start
print(json.dumps({'wall_s':elapsed,'hz_wall':{t:v/elapsed for t,v in counts.items()},'payload_bytes_s':{t:v/elapsed for t,v in sizes.items()},'rtf':(clocks[-1][1]-clocks[0][1])/(clocks[-1][0]-clocks[0][0]) if len(clocks)>1 else None}))
n.destroy_node();rclpy.shutdown()
'''.replace('DURATION', str(duration))

    def sample(stage, active, dashboard=None):
        out = folder / stage
        out.mkdir()
        print(stage, flush=True)
        stop = threading.Event()
        def dashboard_load():
            # Match the page's existing endpoint cadence, without a second dashboard.
            pool = ThreadPoolExecutor(max_workers=4)
            def worker(name, period, function):
                with (out / (name + '-latency.jsonl')).open('w') as log:
                    while not stop.is_set():
                        began = time.monotonic()
                        try:
                            value = function()
                            ok = value.get('available', True) if isinstance(value, dict) else True
                            result = {'ok': ok}
                        except Exception as e:
                            result = {'error': str(e)}
                        result['seconds'] = time.monotonic()-began
                        log.write(json.dumps(result)+'\n');log.flush()
                        stop.wait(max(0, period-result['seconds']))
            for name,period,fn in [('status',1.5,dashboard.status),('map',.2,dashboard.live_state),
                                   ('camera',.16,dashboard.live_camera)]:
                pool.submit(worker,name,period,fn)
            stop.wait();pool.shutdown()
        load = threading.Thread(target=dashboard_load) if dashboard else None
        if load:load.start()
        with (out/'ros.json').open('w') as roslog:
            system = subprocess.Popen([str(Path(REPO,'bench/collect.sh')),str(out/'system.csv'),str(duration)])
            observer = subprocess.Popen(backend.exec_command(docker.command(),
                'python3 -c '+shlex.quote(ros_probe)),stdout=roslog,stderr=subprocess.STDOUT) if active else None
            previous={}; previous_at=time.monotonic(); start=previous_at
            ticks=os.sysconf('SC_CLK_TCK'); page=os.sysconf('SC_PAGE_SIZE')
            try:
                with (out/'threads.jsonl').open('w') as log:
                    while time.monotonic()-start<duration:
                        now=time.monotonic(); current={}
                        for process in Path('/proc').glob('[0-9]*'):
                            try:
                                cmd=(process/'cmdline').read_bytes().replace(b'\0',b' ').decode(errors='replace')
                                for task in (process/'task').glob('[0-9]*'):
                                    raw=(task/'stat').read_text(); fields=raw[raw.rfind(')')+2:].split()
                                    # stat fields 14/15 are user/system ticks; 22 is process start time.
                                    key=(process.name,task.name,fields[19]); cpu=int(fields[11])+int(fields[12])
                                    current[key]=cpu
                                    if key in previous:
                                        log.write(json.dumps({'t':now-start,'pid':int(process.name),'tid':int(task.name),
                                            'command':cmd,'name':raw[raw.find('(')+1:raw.rfind(')')],
                                            'cpu_core_pct':100*(cpu-previous[key])/ticks/(now-previous_at),
                                            'process_rss_bytes':int(fields[21])*page})+'\n')
                            except (OSError,ValueError,IndexError):continue
                        log.flush();previous=current;previous_at=now;time.sleep(1)
                if observer:observer.wait(timeout=20)
                system.wait(timeout=20)
            finally:
                stop.set()
                if load:load.join(timeout=5)
                for child in (observer,system):
                    if child and child.poll() is None:child.terminate();child.wait(timeout=5)
        report['stages'][stage]={'system':parse_samples(str(out/'system.csv'))}
        report['stages'][stage]['ros']= (out/'ros.json').read_text()
        totals = {}
        with (out/'threads.jsonl').open() as log:
            for line in log:
                row = json.loads(line)
                key = (row['pid'], row['tid'])
                entry = totals.setdefault(key, {'pid': key[0], 'tid': key[1], 'name': row['name'],
                    'command': row['command'], 'sum': 0, 'samples': 0})
                entry['sum'] += row['cpu_core_pct']; entry['samples'] += 1
        top = [dict(e, cpu_core_pct_mean=e['sum']/e['samples']) for e in totals.values()]
        report['stages'][stage]['top_threads'] = sorted(top, key=lambda e:e['cpu_core_pct_mean'], reverse=True)[:20]
        report['stages'][stage]['dashboard_service_latency'] = {}
        for path in out.glob('*-latency.jsonl'):
            rows = [json.loads(line) for line in path.read_text().splitlines()]
            values = sorted(r['seconds'] for r in rows)
            if values:
                report['stages'][stage]['dashboard_service_latency'][path.stem] = {
                    'mean_s': statistics.mean(values), 'p95_s': values[min(len(values)-1, int(len(values)*.95))],
                    'max_s': max(values), 'errors': sum('error' in r or r.get('ok') is False for r in rows)}
        (folder/'report.json').write_text(json.dumps(report,indent=2))

    loaded=scenario.load(str(Path(REPO,'scenarios/jetson_autonomy.yaml')))
    args=type('Args',(),{'dry_run':False})()
    dock_env,gpu=cli._docker_for(backend,loaded,False)
    login_owner = Launcher()
    threading.Thread(target=_keep_sudo_alive, args=(login_owner,), daemon=True).start()
    raw_owned=False
    arc_owned=False
    dashboard=None
    try:
        sample('A-idle',False)
        for stage,sensors,mapping in [('B-base-physics',False,False),('C-sensors',True,False),('D-mapping',True,True)]:
            command=backend.compose(dock_env,gpu)+['run','--rm','--name',backend.CONTAINER,backend.SERVICE,
                'ros2','launch','sentry_sim','sim.launch.py','world:=test_arena','start:=custom','x:=-1.8','y:=-1.5',
                'headless:=true','rviz:=false','foxglove:=false',f'enable_lidar:={str(sensors).lower()}',
                f'enable_camera:={str(sensors).lower()}',f'autonomy:={str(mapping).lower()}',
                'profile_mapping_only:=true']
            with (folder/(stage+'-startup.log')).open('w') as log:
                began=time.monotonic();child=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT);raw_owned=True
                deadline=time.monotonic()+120
                while not docker.container_running(backend.CONTAINER):
                    if child.poll() is not None or time.monotonic()>deadline:raise RuntimeError(stage+' startup failed')
                    time.sleep(1)
                gate=backend.gates(loaded)[0]
                subprocess.run(backend.exec_command(docker.command(),gate[1]),stdout=log,stderr=subprocess.STDOUT,timeout=150,check=True)
                report.setdefault('startup_clock_s',{})[stage]=time.monotonic()-began
                if mapping:
                    subprocess.run(backend.exec_command(docker.command(),
                        'timeout 90 ros2 topic echo /map --once --qos-durability transient_local --field info'),
                        stdout=log,stderr=subprocess.STDOUT,timeout=100,check=True)
                subprocess.run(backend.exec_command(docker.command(), 'ros2 node list; ros2 topic list -t'),
                    stdout=log,stderr=subprocess.STDOUT,timeout=30)
                time.sleep(warmup)
                sample(stage,True)
                subprocess.run(docker.command()+['stop',backend.CONTAINER],check=True,stdout=log)
                child.wait(timeout=30);raw_owned=False
        for stage,bridge,control_mode in [
                ('E-autonomy',False,None), ('F-dashboard',True,None),
                ('G-behavior',True,'full')]:
            with (folder/(stage+'-startup.log')).open('w') as log:
                began=time.monotonic();arc_owned=True
                if bridge:
                    dashboard=Launcher();dashboard.interactive=False
                    dashboard.start('jetson_autonomy.yaml', view='headless',
                                    control_mode=control_mode)
                    report['start_ack_s']=time.monotonic()-began
                    deadline=time.monotonic()+600
                    while dashboard.last_start.running():
                        if time.monotonic()>deadline:raise RuntimeError('Dashboard start timed out')
                        time.sleep(.2)
                    log.write('\n'.join(dashboard.log_lines));log.flush()
                    if dashboard.last_start.rc:raise RuntimeError('Dashboard startup failed')
                    if control_mode == 'full':
                        deadline=time.monotonic()+10
                        while True:
                            try:
                                dashboard.match_action({'action':'start'})
                                break
                            except Exception:
                                if time.monotonic()>deadline:raise
                                time.sleep(.2)
                else:
                    subprocess.run([ARC,'up',str(Path(REPO,'scenarios/jetson_autonomy.yaml')),
                                    '--headless','--detach','--no-bridge',
                                    '--autonomy-profile','practice'],
                                   stdout=log,stderr=subprocess.STDOUT,check=True,timeout=600)
                report.setdefault('startup_ready_s',{})[stage]=time.monotonic()-began
                time.sleep(warmup);sample(stage,True,dashboard if bridge else None)
                if bridge:
                    # Preserve graph and renderer evidence before the acceptance run shuts down.
                    subprocess.run(backend.exec_command(docker.command(),
                        'ros2 node list; ros2 topic list -t; ps -eo pid,ppid,args; '
                        'find /home/ros/.gz -iname "*ogre*log" -exec tail -n 80 {} \\;'),
                        stdout=log,stderr=subprocess.STDOUT,timeout=60)
                subprocess.run([ARC,'down'],stdout=log,stderr=subprocess.STDOUT,check=True,timeout=60);arc_owned=False
        with (folder/'acceptance.log').open('w') as log:
            report['autonomy_acceptance_exit']=subprocess.run([ARC,'check','--autonomy'],stdout=log,stderr=subprocess.STDOUT).returncode
        print('Autonomy acceptance: ' + ('PASS' if report['autonomy_acceptance_exit'] == 0 else 'FAIL (see acceptance.log)'), flush=True)
        report['status']='complete'
    except Exception as error:
        report['status']='failed';report['error']=str(error)
        raise
    finally:
        login_owner.shutting_down = True
        if dashboard and dashboard.last_start and dashboard.last_start.running():
            dashboard.last_start.interrupt()
        if raw_owned:subprocess.run(docker.command()+['stop',backend.CONTAINER],timeout=30)
        if arc_owned:subprocess.run([ARC,'down'],timeout=60)
        (folder/'report.json').write_text(json.dumps(report,indent=2))
        print(f'Results saved: {folder}',flush=True)
    return report.get('autonomy_acceptance_exit',1)


def main():
    with open(os.path.join(REPO, 'bench', 'configs.yaml'), encoding='utf-8') as handle:
        configs = yaml.safe_load(handle)
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('config', nargs='?', choices=sorted(configs['configs']))
    parser.add_argument('--investigate', action='store_true', help='Staged AGX profiling and autonomy acceptance; no host settings changed')
    parser.add_argument('--backend', default='gazebo', choices=['gazebo'])
    parser.add_argument('--duration', type=int, default=configs['duration_s'])
    parser.add_argument('--warmup', type=int, default=configs['warmup_s'])
    parser.add_argument('--repeats', type=int, default=configs['repeats'])
    parser.add_argument('--dry-run', action='store_true')
    args = parser.parse_args()
    if args.investigate:
        if args.duration < 5 or args.warmup < 0:
            parser.error('investigation needs duration >= 5 and warmup >= 0')
        if args.dry_run:
            print('A idle; B base physics/ROS; C sensors; D mapping; E autonomy; F dashboard; '
                  'G behavior/referee; behavior acceptance; cleanup')
            return 0
        return investigate(args.duration, args.warmup)
    if not args.config:
        parser.error('choose a configuration or --investigate')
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
