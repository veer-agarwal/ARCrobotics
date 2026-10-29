"""`./arc parity`: the real-vs-simulated interface report.

Each row of contract/parity.yaml has a static status (what the simulator can
achieve today, given the scenario's modes). Live checkers, run in the
container against the running world, can confirm a row or fail it, never
upgrade it: a PARTIAL row whose checks pass stays PARTIAL ("checks pass"), a
MISSING row stays MISSING. Saved as runs/<id>/parity.json and parity.md.

Live checkers (simulation/arc_checks, ArcSim-owned):
  sensors   check_sensor_parity.py      lidar, imu, odometry, camera
  gimbal    check_gimbal_parity.py      gimbal/attitude, aim_solution
  chassis   check_chassis_response.py   only with --drive: it moves the robot
  isolation the truth-isolation check for every production node running
"""
import ast
import json
import os
import shlex
import time

import yaml

from . import paths

PARITY_FILE = os.path.join(paths.REPO_ROOT, 'contract', 'parity.yaml')
CHECKS = '/arc/simulation/arc_checks'
ORDER = ('FAIL', 'WRONG', 'MISSING', 'PARTIAL', 'SIM_ONLY', 'MATCHED', 'PASS')
# Which live result confirms which rows.
LIVE_FOR = {'chassis_command': ('chassis_response', None), 'chassis_state': ('chassis_response', None),
            'lidar': ('sensors', 'lidar'), 'imu': ('sensors', 'imu'),
            'robot_odometry': ('sensors', 'odom'), 'camera_info': ('sensors', 'camera'),
            'gimbal_attitude': ('gimbal', None), 'aim_solution': ('gimbal', 'commands')}


def load():
    with open(PARITY_FILE, encoding='utf-8') as handle:
        return yaml.safe_load(handle)


def static_status(row, scenario=None):
    if 'status_by_mode' in row:
        mode = 'direct'
        if scenario:
            sentries = [r for r in scenario['robots'] if r['type'] == 'sentry']
            mode = sentries[0].get('chassis', 'direct') if sentries else 'direct'
        return row['status_by_mode'][mode]
    return row['status']


def verdict(static, live):
    """The reported status: never better than static; a failed live check is FAIL."""
    if live is not None and not live.get('pass'):
        return 'FAIL'
    if static == 'MATCHED':
        return 'PASS' if live is not None else 'MATCHED'
    return static


def sim_for(row, scenario):
    sim = row['sim']
    if isinstance(sim, dict):
        sentries = [r for r in (scenario or {}).get('robots', []) if r['type'] == 'sentry']
        return sim[sentries[0].get('chassis', 'direct') if sentries else 'direct']
    return sim


def swerve_limits():
    """swerve_controller.py's limits, from sim.launch.py's SWERVE_PARAMS."""
    path = os.path.join(paths.SIMULATION_DIR, 'sentry_sim', 'launch', 'sim.launch.py')
    with open(path, encoding='utf-8') as handle:
        for node in ast.parse(handle.read()).body:
            if isinstance(node, ast.Assign) and any(
                    isinstance(t, ast.Name) and t.id == 'SWERVE_PARAMS' for t in node.targets):
                params = ast.literal_eval(node.value)
                return params['max_speed'], params['max_yaw_rate'], params['cmd_timeout']
    raise RuntimeError('SWERVE_PARAMS not found in sim.launch.py')


def live_commands(scenario, backend, drive=False):
    """[(name, shell)] of the live checkers this scenario supports."""
    robot = backend.sentry(scenario)
    out = [('sensors', f'python3 {CHECKS}/check_sensor_parity.py'
            + (' --camera' if robot['sensors']['operator_camera'] else ''))]
    if backend.combined(scenario):
        # Interface acceptance needs a settled reference. A spinning opponent
        # changes selected armor plates abruptly, so instantaneous tracking
        # error measures target difficulty and slew limits as well as parity.
        # Keep the 1-degree TF and 3-degree settled tracking thresholds intact.
        out.append(('gimbal',
                    'paused=$(ros2 param get /aim_target_driver paused) || exit 1; '
                    'paused=${paused##* }; paused=${paused,,}; '
                    '[[ "$paused" == true || "$paused" == false ]] || '
                    '{ echo "invalid target pause state: $paused" >&2; exit 1; }; '
                    'trap \'ros2 param set /aim_target_driver paused "$paused" >/dev/null\' EXIT; '
                    'ros2 param set /aim_target_driver paused true >/dev/null || exit 1; '
                    'echo "opponent held for settled gimbal acceptance; original pause state restored on exit"; '
                    'sleep 3; '
                    f'python3 {CHECKS}/check_gimbal_parity.py'
                    + (' --serial' if robot.get('gimbal_transport') == 'serial' else '')))
    if drive:
        if robot['chassis'] == 'mcu':
            d = backend.adapter_defaults()
            limits = (d['max_linear_speed'], d['max_angular_speed'], d['command_timeout_s'])
        else:
            limits = swerve_limits()
        out.append(('chassis_response', f'python3 {CHECKS}/check_chassis_response.py '
                    f'--mode {robot["chassis"]} --max-linear {limits[0]} --max-angular {limits[1]} '
                    f'--timeout {limits[2]}'))
    return out


def parse_live(text):
    out = {}
    for line in text.splitlines():
        if line.startswith('PARITY_JSON '):
            try:
                out.update(json.loads(line[len('PARITY_JSON '):]))
            except ValueError:
                pass
    return out


def live_result(live, row_id):
    source, part = LIVE_FOR.get(row_id, (None, None))
    if source is None or source not in live:
        return None
    result = live[source]
    if part is None:
        return {'pass': result.get('pass'), 'detail': result}
    check = (result.get('checks') or {}).get(part)
    return None if check is None else check


def report(scenario, live, isolation=None, run_id=None):
    rows = []
    for row in load()['interfaces']:
        static = static_status(row, scenario)
        result = live_result(live, row['id'])
        rows.append({'id': row['id'], 'name': row['name'], 'group': row['group'],
                     'interface': row['interface'], 'real': row['real'],
                     'sim': sim_for(row, scenario), 'static': static,
                     'live': result, 'verdict': verdict(static, result),
                     'differences': row.get('differences', []), 'evidence': row.get('evidence')})
    if isolation is not None:
        rows.append({'id': 'truth_isolation', 'name': 'Truth isolation', 'group': 'Evaluation',
                     'interface': 'production nodes subscribe to no /sim, /aim_target or /aim topic',
                     'real': 'n/a', 'sim': 'checked with ros2 node info', 'static': 'MATCHED',
                     'live': isolation, 'verdict': verdict('MATCHED', isolation), 'differences': [],
                     'evidence': 'arc_sim/backends/gazebo.py truth_isolation_shell'})
    modes = {}
    if scenario:
        robot = next(r for r in scenario['robots'] if r['type'] == 'sentry')
        modes = {'detector': robot['stack']['detector'],
                 'localization': robot['stack'].get('localization', 'truth'),
                 'chassis': robot.get('chassis', 'direct'),
                 'gimbal_transport': robot.get('gimbal_transport', 'ros'),
                 'input': robot.get('input', 'keyboard'),
                 'faults': scenario.get('faults', {})}
    return {'generated_at': time.time(), 'run': run_id,
            'scenario': (scenario or {}).get('name'), 'modes': modes, 'rows': rows,
            'live_checks_run': sorted(live)}


def render_text(data):
    width = max(len(r['name']) for r in data['rows']) + 3
    lines = [f'Interface parity, real Sentry vs ArcSim ({data["scenario"] or "no run: static only"})']
    if data['modes']:
        m = data['modes']
        lines.append(f'modes: detector {m["detector"]}, localization {m["localization"]}, chassis '
                     f'{m["chassis"]}, gimbal {m.get("gimbal_transport", "ros")}, input {m["input"]}, faults '
                     + (', '.join(sorted(m['faults'])) if m['faults'] else 'none'))
    lines.append('')
    for r in data['rows']:
        extra = ''
        if r['live'] is not None and r['verdict'] not in ('PASS', 'FAIL'):
            extra = '  (live checks pass)'
        elif r['live'] is None and r['static'] in ('MATCHED', 'PARTIAL'):
            extra = '  (not checked live)'
        lines.append(f'{r["name"]:<{width}}{r["verdict"]}{extra}')
    return '\n'.join(lines)


def render_markdown(data):
    out = [f'# Interface parity: {data["scenario"] or "static"}', '',
           f'Run `{data["run"]}`' if data['run'] else 'No run: static matrix only.', '',
           '| Interface | Verdict | Real robot | ArcSim | Differences |', '|---|---|---|---|---|']
    for r in data['rows']:
        out.append(f'| {r["name"]} | {r["verdict"]} | {r["real"]} | {r["sim"]} | '
                   + '; '.join(r['differences']).replace('|', '/') + ' |')
    return '\n'.join(out) + '\n'


def save(run_dir, data):
    with open(os.path.join(run_dir, 'parity.json'), 'w', encoding='utf-8') as handle:
        json.dump(data, handle, indent=2, default=str)
    with open(os.path.join(run_dir, 'parity.md'), 'w', encoding='utf-8') as handle:
        handle.write(render_markdown(data))


def quote(argv):
    return ' '.join(shlex.quote(a) for a in argv)
