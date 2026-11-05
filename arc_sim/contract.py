"""The simulator-to-stack contract: load it, resolve names, render the doc."""
import os
import re

import yaml

from . import paths

INTERFACES = os.path.join(paths.CONTRACT_DIR, 'interfaces.yaml')
CONTRACT_MD = os.path.join(paths.CONTRACT_DIR, 'CONTRACT.md')
ROLES = ('command', 'sensor', 'state', 'truth', 'validation', 'referee', 'operator')
SCOPES = ('robot', 'global')


def load():
    with open(INTERFACES, encoding='utf-8') as handle:
        return yaml.safe_load(handle)


def source_path(spec):
    """The file a `source:` or `tool:` entry names. `arc:<path>` is this
    repository; `<dependency>:<path>` is that dependency's checkout."""
    origin, _, rel = spec.partition(':')
    if origin == 'arc':
        return os.path.join(paths.REPO_ROOT, rel)
    return os.path.join(paths.dep(origin), rel)


def topics(data=None):
    return (data or load())['topics']


def resolve(name, scope, robot_id=''):
    """The topic name a node uses, for one robot.

    Empty robot_id is single-robot compatibility mode: names are unchanged.
    """
    if scope == 'global' or not robot_id:
        return name if name.startswith('/') else '/' + name
    return f'/{robot_id}/{name.lstrip("/")}'


def tf_frame(frame, robot_id='', shared=('map', 'world')):
    if not robot_id or frame in shared:
        return frame
    return f'{robot_id}/{frame}'


def valid_robot_id(robot_id, data=None):
    pattern = (data or load())['namespaces']['robot_id_pattern']
    return re.match(pattern, robot_id) is not None


def _cell(value):
    if value is None:
        return ''
    if isinstance(value, list):
        return ', '.join(str(v) for v in value)
    return str(value).replace('|', '\\|').replace('\n', ' ')


def render_markdown(data=None):
    """CONTRACT.md, generated so it cannot drift from interfaces.yaml."""
    data = data or load()
    out = [
        '# Simulator-to-Stack Contract',
        '',
        '<!-- Generated from contract/interfaces.yaml by `./arc contract doc`. '
        'Do not edit by hand. -->',
        '',
        'This is the interface every simulator backend must present and the robot '
        'stack may rely on. It sits at the real robot\'s hardware boundary: '
        '`/cmd_vel` into the chassis, `aim_solution` into the gimbal board, and '
        'sensors and state out. Anything behind those boards is private to a backend.',
        '',
        f'ROS 2 {data["ros"]["distro"].capitalize()}, default domain '
        f'{data["ros"]["default_domain_id"]}, `use_sim_time: true` for simulated sensors and controllers, '
        f'time from `{data["ros"]["clock"]}`.',
        'Injected referee test-state heartbeats use wall time to match consumer freshness checks.',
        '',
        '## Namespaces',
        '',
        f'- Robot namespace: `{data["namespaces"]["robot_namespace"]}`, matching '
        f'`{data["namespaces"]["robot_id_pattern"]}`.',
        f'- Topics: {data["namespaces"]["topic_rule"]}.',
        f'- TF: {data["namespaces"]["tf_rule"]}.',
        f'- Shared frames: {", ".join("`%s`" % f for f in data["namespaces"]["shared_frames"])}.',
        '- Single-robot compatibility mode: empty namespace, names exactly as below.',
        '',
    ]
    for role, title in (('command', 'Commands: stack to robot'),
                        ('sensor', 'Sensors: robot to stack'),
                        ('state', 'State: robot to stack'),
                        ('truth', 'Ground truth: simulator only'),
                        ('validation', 'Validation: the stack scored against truth, simulator only'),
                        ('referee', 'Referee'),
                        ('operator', 'Operator')):
        rows = [t for t in data['topics'] if t['role'] == role]
        if not rows:
            continue
        out += [f'## {title}', '', '| Topic | Type | Scope | Frame | Rate (Hz) | Notes |',
                '|---|---|---|---|---|---|']
        for t in rows:
            out.append(f'| `{t["name"]}` | `{t["type"]}` | {t["scope"]} | '
                       f'{_cell(t.get("frame"))} | {_cell(t.get("rate_hz"))} | '
                       f'{_cell(t.get("notes"))} |')
        out.append('')
    if any(t['role'] == 'truth' for t in data['topics']):
        out += ['Production nodes must not subscribe to a truth or validation topic '
                'outside a validation scenario; `./arc check --live` checks this for the '
                'auto-aim nodes. In autonomy mode, Nav2 consumes production planar '
                '`/robot/odometry` derived from explicitly emulated Odin output; '
                'the physical estimator is absent. Non-autonomy odometry is Gazebo truth. '
                '`detector/armors` is a sensor topic, but in simulation it is idealized: '
                'computed from truth, not from a camera image.', '']
    out += ['## TF tree, per robot', '', '| Parent | Child | Published by |', '|---|---|---|']
    for edge in data['frames']:
        out.append(f'| `{edge["parent"]}` | `{edge["child"]}` | {edge["publisher"]} |')
    for name, variant in data.get('variants', {}).items():
        out += ['', f'Variant `{name}`, when {variant["when"]}: joints '
                + ', '.join(f'`{j}`' for j in variant['joint_names_added']) + ' added; '
                + ', '.join(f'`{e["parent"]} -> {e["child"]}`' for e in variant['frames_replaced'])
                + ' replaced by '
                + ', '.join(f'`{e["parent"]} -> {e["child"]}`' for e in variant['frames_added'])
                + '.']
    out += ['', 'The `odom` frame coincides with the world (arena) frame: odometry is the '
            'world pose, not the pose relative to the spawn. Twist is in the body frame.',
            '', '## Joint states', '',
            '`/joint_states` must name these joints, for `robot_state_publisher`:', '']
    out += [f'- `{name}`' for name in data['joint_names']]
    cam = data['operator_camera']
    out += ['', '## Operator camera', '',
            f'{cam["width"]} x {cam["height"]}, {cam["hfov_rad"]} rad horizontal: '
            f'`fx = fy = {cam["fx"]}`, `cx = {cam["cx"]}`, `cy = {cam["cy"]}`. '
            'This is not the auto-aim camera; see docs/CONVENTIONS.md, "Cameras".',
            '', '## Drivetrains', '',
            f'Supported: {", ".join("`%s`" % d for d in data["drivetrains"]["supported"])}. '
            'These do not port directly to a PhysX-based backend:', '']
    for name, why in data['drivetrains']['not_portable'].items():
        out.append(f'- `{name}`: {_cell(why)}')
    out += ['', f'Aim frames carried in message headers: '
            f'{", ".join("`%s`" % f for f in data["aim_frames"])}.', '',
            '## Services and actions', '', '| Name | Kind | Type | Scope | Status |',
            '|---|---|---|---|---|']
    for s in data['services']:
        out.append(f'| `{s["name"]}` | {s["kind"]} | `{s["type"]}` | {s["scope"]} | '
                   f'{_cell(s["status"])} |')
    out += ['', '## Backend-private (not part of the contract)', '',
            '| Name | Backend |', '|---|---|']
    for p in data['backend_private']:
        out.append(f'| `{p["name"]}` | {p["backend"]} |')
    out += ['', '## Acceptance', '',
            'Rates are measured against `/clock`, within 15 %:', '']
    for topic, hz in data['smoke_rates'].items():
        out.append(f'- `{topic}`: {hz} Hz')
    out += ['', 'The existing checkers are the contract\'s acceptance tests, run unchanged '
            'against any backend:', '', '| Check | Tool | Covers |', '|---|---|---|']
    for c in data['checks']:
        out.append(f'| {c["name"]} | `{c["tool"]}` | {c["covers"]} |')
    return '\n'.join(out) + '\n'
