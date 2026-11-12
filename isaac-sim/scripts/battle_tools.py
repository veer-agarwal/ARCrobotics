#!/usr/bin/env python3
"""Collectors, summary and checks for scripts/profile_battle.sh and scripts/check_battle.sh.

Every collector waits until --start-at (epoch seconds) and records for --duration,
so all of them cover the same window. The ArcSim container and WSL share one
kernel, so their clocks agree.

  sample     in the container (docker exec ... entry.sh): per-process CPU and
             memory from /proc, Gazebo server threads, Nav2 goal results and the
             behavior/mission state. JSON lines on stdout.
  host       on WSL: whole-VM CPU (/proc/stat), memory and GPU (nvidia-smi). CSV.
  dashboard  on WSL: polls the launcher like the dashboard page does (operator
             mode), recording each request's latency. CSV.
  summarize  OUT_DIR: summary.json and summary.md from what the others saved.
  check      in the container: one phase of scripts/check_battle.sh (running,
             recover, resume), PASS/FAIL lines, exit status 1 on any FAIL.
"""
import argparse
import csv
import json
import os
import re
import statistics
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.request
from pathlib import Path

CLK_TCK = os.sysconf('SC_CLK_TCK')
PAGE_KB = os.sysconf('SC_PAGE_SIZE') // 1024

# action_msgs/GoalStatus
GOAL_STATUS = {1: 'accepted', 2: 'executing', 3: 'canceling', 4: 'succeeded', 5: 'canceled', 6: 'aborted'}
TERMINAL = {4, 5, 6}

# What the dashboard page requests in operator mode (arc_sim/launcher.html), and what
# the launcher forwards to the dashboard bridge in the container for it. The live state is
# polled every 0.1 s by the redesigned layout (0.2 s by ?classic=1).
DASHBOARD_POLLS = [('/api/live/state', 0.1), ('/api/status', 1.5), ('/api/log?since=0', 1.5),
                   ('/api/match', 1.5), ('/api/runs', 10.0)]
BRIDGE_POLLS = [('/state', 0.1), ('/referee', 1.5)]


def wait_until(epoch):
    delay = epoch - time.time()
    if delay > 0:
        time.sleep(delay)


# ---------------------------------------------------------------- sample (container)

def label(args):
    """A readable name for a process: its ROS node name, script, or program."""
    for arg in args:
        if arg.startswith('__node:='):
            return arg.split(':=', 1)[1]
    text = ' '.join(args)
    if re.search(r'\bgz sim\b', text) or ('gz' in text and ' sim ' in f' {text} '):
        return 'gz-sim-gui' if ' -g' in f' {text}' else 'gz-sim-server'
    if 'ros2 launch' in text or (len(args) > 2 and args[1].endswith('/ros2') and args[2] == 'launch'):
        return 'ros2-launch'
    for arg in args[:3]:
        if arg.endswith('.py'):
            return os.path.basename(arg)
    return os.path.basename(args[0]) if args else '?'


def read_processes(exclude):
    out = {}
    for entry in os.scandir('/proc'):
        if not entry.name.isdigit() or int(entry.name) in exclude:
            continue
        try:
            stat = Path(entry.path, 'stat').read_text()
            fields = stat[stat.rindex(')') + 2:].split()
            args = Path(entry.path, 'cmdline').read_bytes().split(b'\0')
            args = [a.decode(errors='replace') for a in args if a]
            rss_kb = int(Path(entry.path, 'statm').read_text().split()[1]) * PAGE_KB
        except (FileNotFoundError, ProcessLookupError, ValueError, IndexError):
            continue
        if not args:
            continue  # kernel threads
        out[int(entry.name)] = dict(ticks=int(fields[11]) + int(fields[12]), rss_kb=rss_kb, args=args)
    return out


def read_threads(pid):
    out = {}
    try:
        for entry in os.scandir(f'/proc/{pid}/task'):
            try:
                stat = Path(entry.path, 'stat').read_text()
                name = stat[stat.index('(') + 1:stat.rindex(')')]
                fields = stat[stat.rindex(')') + 2:].split()
                out[int(entry.name)] = (name, int(fields[11]) + int(fields[12]))
            except (FileNotFoundError, ProcessLookupError, ValueError):
                continue
    except FileNotFoundError:
        pass
    return out


def cmd_sample(a):
    import rclpy
    from action_msgs.msg import GoalStatusArray
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String

    emit_lock = threading.Lock()

    def emit(record):
        with emit_lock:
            print(json.dumps(record), flush=True)

    rclpy.init()
    node = rclpy.create_node('arc_profile_battle')
    latched = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
    goals = {}

    def on_status(msg):
        now = time.time()
        for status in msg.status_list:
            gid = bytes(status.goal_info.goal_id.uuid).hex()
            goal = goals.setdefault(gid, dict(first_seen=now, stamp=status.goal_info.stamp.sec
                                              + status.goal_info.stamp.nanosec * 1e-9, status=None))
            if status.status != goal['status']:
                goal['status'] = status.status
                emit(dict(event='goal', t=now, goal=gid[:8], status=GOAL_STATUS.get(status.status, status.status),
                          accepted_at=goal['first_seen']))

    node.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status', on_status, latched)
    for topic in ('/behavior/state', '/mission/state'):
        node.create_subscription(String, topic, lambda m, topic=topic: emit(
            dict(event='state', t=time.time(), topic=topic, data=m.data)), latched)
    spinner = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spinner.start()

    exclude = {os.getpid()}
    wait_until(a.start_at)
    emit(dict(event='window', t=time.time(), duration=a.duration, interval=a.interval))
    before, t0 = read_processes(exclude), time.monotonic()
    # `gz sim -s` is two processes (the gz wrapper and the server); the server has the CPU time.
    servers = [pid for pid, p in before.items() if label(p['args']) == 'gz-sim-server']
    server = max(servers, key=lambda pid: before[pid]['ticks'], default=None)
    threads_before = read_threads(server) if server else {}
    end = time.time() + a.duration
    while time.time() < end:
        time.sleep(a.interval)
        after, t1 = read_processes(exclude), time.monotonic()
        dt = t1 - t0
        procs = []
        for pid, p in after.items():
            ticks0 = before[pid]['ticks'] if pid in before else p['ticks']
            procs.append(dict(pid=pid, label=label(p['args']),
                              cpu=round((p['ticks'] - ticks0) / CLK_TCK / dt * 100, 2),
                              rss_mb=round(p['rss_kb'] / 1024, 1)))
        threads = []
        if server:
            threads_after = read_threads(server)
            for tid, (name, ticks) in threads_after.items():
                if tid in threads_before:
                    cpu = (ticks - threads_before[tid][1]) / CLK_TCK / dt * 100
                    if cpu > 0.5:
                        threads.append(dict(tid=tid, name=name, cpu=round(cpu, 2)))
            threads_before = threads_after
        emit(dict(event='sample', t=time.time(), procs=procs, gz_threads=threads))
        before, t0 = after, t1
    emit(dict(event='end', t=time.time(), goals=len(goals)))
    rclpy.try_shutdown()      # ends rclpy.spin in the thread
    spinner.join(timeout=5)
    node.destroy_node()


# ---------------------------------------------------------------- host (WSL)

def cpu_times():
    fields = [int(v) for v in Path('/proc/stat').read_text().split('\n', 1)[0].split()[1:]]
    idle = fields[3] + fields[4]
    return sum(fields), idle


def meminfo():
    data = {}
    for line in Path('/proc/meminfo').read_text().splitlines():
        key, value = line.split(':', 1)
        data[key] = int(value.split()[0])
    return data


def gpu():
    try:
        out = subprocess.run(['nvidia-smi', '--query-gpu=utilization.gpu,memory.used',
                              '--format=csv,noheader,nounits'], capture_output=True, text=True, timeout=5)
        util, mem = (v.strip() for v in out.stdout.strip().split(',')[:2])
        return util, mem
    except (OSError, ValueError, subprocess.TimeoutExpired):
        return '', ''


def cmd_host(a):
    writer = csv.writer(sys.stdout)
    writer.writerow(['t', 'vm_cpu_percent', 'vm_cpus', 'mem_used_mb', 'mem_available_mb', 'swap_used_mb',
                     'gpu_util_percent', 'gpu_mem_mb'])
    wait_until(a.start_at)
    end = time.time() + a.duration
    total0, idle0 = cpu_times()
    while time.time() < end:
        time.sleep(a.interval)
        total1, idle1 = cpu_times()
        busy = 100.0 * (1 - (idle1 - idle0) / max(1, total1 - total0))
        total0, idle0 = total1, idle1
        m = meminfo()
        util, mem = gpu()
        writer.writerow([round(time.time(), 3), round(busy, 1), os.cpu_count(),
                         (m['MemTotal'] - m['MemAvailable']) // 1024, m['MemAvailable'] // 1024,
                         (m['SwapTotal'] - m['SwapFree']) // 1024, util, mem])
        sys.stdout.flush()


# ---------------------------------------------------------------- dashboard (WSL)

def cmd_dashboard(a):
    writer = csv.writer(sys.stdout)
    writer.writerow(['t', 'endpoint', 'status', 'latency_ms', 'bytes'])
    lock = threading.Lock()
    stop = threading.Event()

    def poll(path, period):
        endpoint = path.split('?', 1)[0]
        nxt = time.time()
        headers = {'X-Arc-Token': a.token} if a.token else {}
        while not stop.is_set():
            started = time.time()
            status, size = 0, 0
            try:
                request = urllib.request.Request(a.base + path, headers=headers)
                with urllib.request.urlopen(request, timeout=10) as response:
                    status, size = response.status, len(response.read())
            except urllib.error.HTTPError as error:
                status = error.code
            except (urllib.error.URLError, OSError):
                status = -1
            latency = (time.time() - started) * 1000
            if started >= a.start_at:
                with lock:
                    writer.writerow([round(started, 3), endpoint, status, round(latency, 1), size])
            nxt += period
            stop.wait(max(0.0, nxt - time.time()))

    polls = BRIDGE_POLLS if a.bridge else DASHBOARD_POLLS
    workers = [threading.Thread(target=poll, args=p, daemon=True) for p in polls]
    for worker in workers:
        worker.start()
    wait_until(a.start_at + a.duration)
    stop.set()
    for worker in workers:
        worker.join(timeout=11)
    sys.stdout.flush()


# ---------------------------------------------------------------- check (container)

def processes_running(*patterns):
    """{pattern: running} for script names, from /proc (this container only)."""
    found = dict.fromkeys(patterns, False)
    for entry in os.scandir('/proc'):
        if entry.name.isdigit():
            try:
                args = Path(entry.path, 'cmdline').read_bytes().replace(b'\0', b' ').decode(errors='replace')
            except OSError:
                continue
            for pattern in patterns:
                found[pattern] |= pattern in args
    return found


def cmd_check(a):
    """One phase of scripts/check_battle.sh. PASS/FAIL lines; exit 1 on any FAIL."""
    import math
    import rclpy
    from action_msgs.msg import GoalStatusArray
    from cv_auto_aim_interfaces.msg import AimSolution, GimbalAttitude
    from lifecycle_msgs.srv import GetState
    from nav_msgs.msg import Odometry
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from std_msgs.msg import Bool, String

    rclpy.init()
    node = rclpy.create_node('arc_check_battle')
    latched = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
    seen = dict(mission=None, behavior={}, healthy=[], solutions=[], attitude=None, poses=[], goals={}, hits=[])
    started = time.time()

    def on_behavior(m):
        try:
            seen['behavior'] = json.loads(m.data)
        except ValueError:
            pass

    def on_status(m):
        for s in m.status_list:
            goal = seen['goals'].setdefault(bytes(s.goal_info.goal_id.uuid).hex(), dict(first=time.time()))
            goal['status'] = s.status

    def on_solution(m):
        attitude = seen['attitude']
        error = (math.degrees(abs(math.atan2(math.sin(m.yaw - attitude.yaw), math.cos(m.yaw - attitude.yaw))))
                 if (attitude is not None and m.has_solution) else None)
        seen['solutions'].append((time.time(), m.has_solution, error))

    node.create_subscription(String, '/mission/state', lambda m: seen.update(mission=m.data.strip()), latched)
    node.create_subscription(String, '/behavior/state', on_behavior, latched)
    node.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status', on_status, latched)
    node.create_subscription(Bool, '/mcu/bridge_healthy', lambda m: seen['healthy'].append((time.time(), m.data)), 10)
    node.create_subscription(AimSolution, '/aim_solution', on_solution, 50)
    node.create_subscription(GimbalAttitude, '/gimbal/attitude', lambda m: seen.update(attitude=m), 50)
    # Movement from the pose. Production publishes /robot/odometry best-effort.
    node.create_subscription(Odometry, '/robot/odometry', lambda m: seen['poses'].append(
        (m.pose.pose.position.x, m.pose.pose.position.y)), qos_profile_sensor_data)
    node.create_subscription(Bool, '/aim/hit', lambda m: seen['hits'].append(m.data), 50)

    def travelled():
        poses = seen['poses']
        return max((math.dist(poses[0], p) for p in poses), default=0.0)
    failures = []

    def report(name, passed, detail):
        print(f"{'PASS' if passed else 'FAIL'}  {name:<16} {detail}", flush=True)
        if not passed:
            failures.append(name)

    def spin_until(predicate, timeout):
        end = time.time() + timeout
        while time.time() < end and not predicate():
            rclpy.spin_once(node, timeout_sec=0.05)
        return predicate()

    def spin_for(seconds):
        spin_until(lambda: False, seconds)

    def new_goal(status_ok):
        return any(g['first'] >= started - 1.0 and g.get('status') in status_ok for g in seen['goals'].values())

    def mcu(window):
        # Each phase is a new node: it may not have discovered the topic yet.
        if spin_until(lambda: bool(seen['healthy']), 15.0):
            spin_until(lambda: seen['healthy'][-1][0] - seen['healthy'][0][0] >= window, window + 5.0)
        recent = [ok for t, ok in seen['healthy'] if t >= time.time() - window]
        alive = processes_running('virtual_mcu.py', 'mcu_velocity_adapter.py')
        report('mcu', bool(recent) and sum(recent) / len(recent) >= 0.9 and recent[-1] and all(alive.values()),
               f'/mcu/bridge_healthy {sum(recent)}/{len(recent)} true in {window:.0f} s; processes {alive}')

    if a.phase == 'running':
        ok = spin_until(lambda: seen['mission'] == 'APPROACH_OBJECTIVE', a.timeout)
        report('match', ok, f'mission {seen["mission"]} (want APPROACH_OBJECTIVE)')
        states = {}
        for server in ('controller_server', 'planner_server', 'behavior_server', 'bt_navigator'):
            client = node.create_client(GetState, f'/{server}/get_state')
            label_ = 'unreachable'
            if client.wait_for_service(timeout_sec=10.0):
                future = client.call_async(GetState.Request())
                rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
                label_ = future.result().current_state.label if future.result() else 'no answer'
            states[server] = label_
        report('nav2', all(v == 'active' for v in states.values()), str(states))
        ok = spin_until(lambda: any(g.get('status') in (2, 4) for g in seen['goals'].values()), a.timeout)
        report('nav2 goal', ok, f'{len(seen["goals"])} NavigateToPose goal(s); behavior {seen["behavior"].get("mode")} '
                                f'{seen["behavior"].get("goal")}')
        seen['solutions'].clear()
        seen['poses'].clear()
        seen['hits'].clear()
        spin_for(a.window)
        mcu(a.window)
        report('moving', travelled() > 0.10, f'the patrolling Sentry moved {travelled():.2f} m in {a.window:.0f} s')
        total = len(seen['solutions'])
        good = [e for _, has, e in seen['solutions'] if has and e is not None]
        median = statistics.median(good) if good else None
        hits = f'{sum(seen["hits"]) / len(seen["hits"]):.0%}' if seen['hits'] else 'n/a'
        # 10 deg: the gimbal follows the commands. Firmware filtering lags a command that
        # moves with the chassis, so the error is several degrees while the Sentry drives.
        report('auto-aim', total >= 10 * a.window and len(good) >= 0.5 * total and median is not None
               and median <= 10.0,
               f'{total / a.window:.0f} Hz aim_solution, {len(good) / max(1, total):.0%} with a solution, '
               f'gimbal vs command median {median if median is None else round(median, 2)} deg, '
               f'/aim/hit {hits}')
    else:
        want = dict(recover=('RECOVER_HOME', 'home_'), resume=('APPROACH_OBJECTIVE', 'patrol_'))[a.phase]
        ok = spin_until(lambda: seen['mission'] == want[0] and str(seen['behavior'].get('goal', '')).startswith(want[1]),
                        a.timeout)
        report('behavior', ok, f'mission {seen["mission"]}, behavior {seen["behavior"].get("mode")} '
                               f'{seen["behavior"].get("goal")} (want {want[0]}, {want[1]}*)')
        ok = spin_until(lambda: new_goal((2, 4)), a.timeout)
        report('nav2 goal', ok, 'a goal sent after the HP change is ' + (
            'executing or reached' if ok else 'missing, rejected or aborted: ' + str(
                [g.get('status') for g in seen['goals'].values() if g['first'] >= started - 1.0])))
        # Information only: whether the Sentry can reach the new goal depends on what live
        # mapping has observed (the production planner only plans through cleared cells).
        seen['poses'].clear()
        spin_until(lambda: travelled() > 0.10 or new_goal((4,)), a.window)
        print(f'INFO  {"moving":<16} moved {travelled():.2f} m in up to {a.window:.0f} s'
              + (', goal reached' if new_goal((4,)) else ''), flush=True)
        mcu(a.window)
    rclpy.try_shutdown()
    return 1 if failures else 0


# ---------------------------------------------------------------- summarize

def percentile(values, p):
    if not values:
        return None
    values = sorted(values)
    k = (len(values) - 1) * p / 100
    lo, hi = int(k), min(int(k) + 1, len(values) - 1)
    return values[lo] + (values[hi] - values[lo]) * (k - lo)


def gz_rtf(path):
    """(overall RTF, [(real_time, rtf over the last ~1 s)]) from `gz topic -e` world stats."""
    text = Path(path).read_text() if Path(path).exists() else ''
    samples = []
    for block in re.split(r'\n(?=sim_time \{)', text):
        def seconds(field):
            match = re.search(field + r' \{([^}]*)\}', block)
            if not match:
                return None
            sec = re.search(r'\bsec: (\d+)', match[1])
            nsec = re.search(r'nsec: (\d+)', match[1])
            return (int(sec[1]) if sec else 0) + (int(nsec[1]) * 1e-9 if nsec else 0)
        sim, real = seconds('sim_time'), seconds('real_time')
        if sim is not None and real is not None:
            samples.append((real, sim))
    if len(samples) < 2:
        return None, []
    overall = (samples[-1][1] - samples[0][1]) / max(1e-9, samples[-1][0] - samples[0][0])
    series, anchor = [], samples[0]
    for real, sim in samples[1:]:
        if real - anchor[0] >= 1.0:
            series.append((round(real - samples[0][0], 2), (sim - anchor[1]) / (real - anchor[0])))
            anchor = (real, sim)
    return overall, series


def cmd_summarize(a):
    out = Path(a.out_dir)
    records = []
    if (out / 'processes.jsonl').exists():
        for line in (out / 'processes.jsonl').read_text().splitlines():
            try:
                records.append(json.loads(line))
            except ValueError:
                pass
    samples = [r for r in records if r.get('event') == 'sample']
    per_label, totals, rss_totals = {}, [], []
    for sample in samples:
        merged = {}
        for p in sample['procs']:
            entry = merged.setdefault(p['label'], dict(cpu=0.0, rss=0.0, count=0))
            entry['cpu'] += p['cpu']
            entry['rss'] += p['rss_mb']
            entry['count'] += 1
        for name, entry in merged.items():
            agg = per_label.setdefault(name, dict(cpu=[], rss=[], count=entry['count']))
            agg['cpu'].append(entry['cpu'])
            agg['rss'].append(entry['rss'])
        totals.append(sum(p['cpu'] for p in sample['procs']))
        rss_totals.append(sum(p['rss_mb'] for p in sample['procs']))
    processes = sorted(
        (dict(name=name, processes=agg['count'], cpu_mean=round(statistics.mean(agg['cpu']), 1),
              cpu_max=round(max(agg['cpu']), 1), rss_mean_mb=round(statistics.mean(agg['rss']), 1),
              rss_max_mb=round(max(agg['rss']), 1))
         for name, agg in per_label.items()), key=lambda r: -r['cpu_mean'])
    threads = {}
    for sample in samples:
        for t in sample.get('gz_threads', []):
            # Most server threads inherit the process name (ruby), so keep them apart by id.
            threads.setdefault(f'{t["name"]}#{t["tid"]}', []).append(t['cpu'])
    gz_threads = sorted((dict(name=n, cpu_mean=round(sum(v) / max(1, len(samples)), 1))
                         for n, v in threads.items()), key=lambda r: -r['cpu_mean'])[:8]

    rtf, series = gz_rtf(out / 'gz_stats.txt')
    rtf_values = [v for _, v in series]
    with open(out / 'rtf.csv', 'w', newline='') as handle:
        csv.writer(handle).writerows([('t_s', 'rtf')] + [(t, round(v, 3)) for t, v in series])

    host = list(csv.DictReader(open(out / 'host.csv'))) if (out / 'host.csv').exists() else []
    vm_cpu = [float(r['vm_cpu_percent']) for r in host]
    gpu_util = [float(r['gpu_util_percent']) for r in host if r['gpu_util_percent']]
    mem_avail = [int(r['mem_available_mb']) for r in host]

    def latencies(name, prefix):
        rows = list(csv.DictReader(open(out / name))) if (out / name).exists() else []
        found = {}
        for row in rows:
            d = found.setdefault(prefix + row['endpoint'], dict(lat=[], errors=0, sizes=set()))
            d['lat'].append(float(row['latency_ms']))
            d['errors'] += int(row['status']) != 200
            d['sizes'].add(int(row['bytes']))
        return {k: dict(requests=len(v['lat']), errors=v['errors'], bytes_min=min(v['sizes']),
                        p50_ms=round(percentile(v['lat'], 50), 1), p95_ms=round(percentile(v['lat'], 95), 1),
                        max_ms=round(max(v['lat']), 1)) for k, v in found.items() if v['lat']}
    dashboard = latencies('dashboard.csv', 'launcher ')
    dashboard.update(latencies('bridge.csv', 'bridge '))

    window = next((r for r in records if r.get('event') == 'window'), None)
    goal_events = [r for r in records if r.get('event') == 'goal']
    final = {}
    for e in goal_events:
        final[e['goal']] = e
    accepted = sorted(e['accepted_at'] for e in final.values())
    # A goal the behavior node replaces (an HP change) ends aborted or canceled as Nav2
    # accepts the next one: a preemption, not a failure.
    outcome = {g: ('preempted' if e['status'] in ('aborted', 'canceled')
                   and any(abs(t - e['t']) <= 1.0 for t in accepted if t != e['accepted_at'])
                   else e['status']) for g, e in final.items()}
    durations = [e['t'] - e['accepted_at'] for g, e in final.items() if outcome[g] == 'succeeded']
    nav = dict(goals_seen=len(final), succeeded=sum(o == 'succeeded' for o in outcome.values()),
               preempted=sum(o == 'preempted' for o in outcome.values()),
               failed=sum(o in ('aborted', 'canceled') for o in outcome.values()),
               still_active=sum(o in ('accepted', 'executing', 'canceling') for o in outcome.values()),
               time_to_success_s=dict(mean=round(statistics.mean(durations), 1),
                                      max=round(max(durations), 1)) if durations else None)
    states = [dict(t=round(r['t'] - window['t'], 1) if window else None, topic=r['topic'], data=r['data'][:160])
              for r in records if r.get('event') == 'state']
    events = []
    if (out / 'events.log').exists():
        for line in (out / 'events.log').read_text().splitlines():
            epoch, _, text = line.partition(' ')
            try:
                events.append(dict(t=round(float(epoch) - window['t'], 1) if window else None, event=text))
            except ValueError:
                pass

    env = (out / 'environment.txt').read_text() if (out / 'environment.txt').exists() else ''
    clock = re.search(r'^scenario .* ros_clock_hz (\S+)$', env, re.M)  # the profile line, not git's
    summary = dict(
        out_dir=str(out), window_s=window['duration'] if window else None,
        ros_clock_hz=clock[1] if clock else 'default',
        rtf=dict(overall=round(rtf, 3) if rtf else None,
                 p5=round(percentile(rtf_values, 5), 3) if rtf_values else None,
                 median=round(percentile(rtf_values, 50), 3) if rtf_values else None,
                 min=round(min(rtf_values), 3) if rtf_values else None),
        container_cpu_cores=dict(mean=round(statistics.mean(totals) / 100, 2) if totals else None,
                                 max=round(max(totals) / 100, 2) if totals else None),
        container_rss_mb=dict(mean=round(statistics.mean(rss_totals)) if rss_totals else None,
                              max=round(max(rss_totals)) if rss_totals else None),
        vm_cpu_percent=dict(mean=round(statistics.mean(vm_cpu), 1) if vm_cpu else None,
                            max=round(max(vm_cpu), 1) if vm_cpu else None),
        vm_mem_available_mb_min=min(mem_avail) if mem_avail else None,
        gpu_util_percent=dict(mean=round(statistics.mean(gpu_util), 1) if gpu_util else None,
                              max=max(gpu_util) if gpu_util else None),
        processes=processes, gz_server_threads=gz_threads, dashboard=dashboard, nav2=nav,
        events=events, states=states)
    (out / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n')

    lines = [f'# Battle profile {out.name}', '',
             f'Window {summary["window_s"]} s, ros_clock_hz {summary["ros_clock_hz"]}. '
             f'RTF overall {summary["rtf"]["overall"]}, median '
             f'{summary["rtf"]["median"]}, p5 {summary["rtf"]["p5"]}, min {summary["rtf"]["min"]}.',
             f'Container CPU {summary["container_cpu_cores"]["mean"]} cores mean '
             f'({summary["container_cpu_cores"]["max"]} max); RSS {summary["container_rss_mb"]["mean"]} MB. '
             f'WSL VM CPU {summary["vm_cpu_percent"]["mean"]}% of all cores; min available memory '
             f'{summary["vm_mem_available_mb_min"]} MB; GPU {summary["gpu_util_percent"]["mean"]}% mean.', '',
             '| Process | n | CPU % mean | CPU % max | RSS MB |', '|---|---|---|---|---|']
    lines += [f'| {p["name"]} | {p["processes"]} | {p["cpu_mean"]} | {p["cpu_max"]} | {p["rss_mean_mb"]} |'
              for p in processes[:20]]
    lines += ['', 'Gazebo server threads (CPU % mean): ' + ', '.join(
        f'{t["name"]} {t["cpu_mean"]}' for t in gz_threads), '',
        '| Dashboard endpoint | requests | errors | smallest reply (bytes) | p50 ms | p95 ms | max ms |',
        '|---|---|---|---|---|---|---|']
    lines += [f'| {k} | {v["requests"]} | {v["errors"]} | {v["bytes_min"]} | {v["p50_ms"]} | {v["p95_ms"]} '
              f'| {v["max_ms"]} |' for k, v in sorted(dashboard.items())]
    lines += ['', f'Nav2: {json.dumps(nav)}', '', 'Events: ' + '; '.join(
        f'{e["t"]} s {e["event"]}' for e in events)]
    (out / 'summary.md').write_text('\n'.join(lines) + '\n')
    print('\n'.join(lines))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest='command', required=True)
    for name in ('sample', 'host', 'dashboard'):
        p = sub.add_parser(name)
        p.add_argument('--start-at', type=float, required=True)
        p.add_argument('--duration', type=float, required=True)
        p.add_argument('--interval', type=float, default=2.0)
        if name == 'dashboard':
            p.add_argument('--base', required=True)
            p.add_argument('--token', default='')
            p.add_argument('--bridge', action='store_true',
                           help="poll the dashboard bridge's endpoints (in the container) instead")
    sub.add_parser('summarize').add_argument('out_dir')
    p = sub.add_parser('check')
    p.add_argument('--phase', choices=['running', 'recover', 'resume'], required=True)
    p.add_argument('--timeout', type=float, default=60.0, help='s to wait for each condition')
    p.add_argument('--window', type=float, default=5.0, help='s of samples for rates and health')
    a = parser.parse_args()
    commands = dict(sample=cmd_sample, host=cmd_host, dashboard=cmd_dashboard, summarize=cmd_summarize,
                    check=cmd_check)
    sys.exit(commands[a.command](a) or 0)


if __name__ == '__main__':
    main()
