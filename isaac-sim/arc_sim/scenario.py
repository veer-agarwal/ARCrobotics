"""Load, validate and resolve a scenario file.

Validation has two layers:
  1. structure, from scenarios/schema.json (jsonschema if installed, else
     arc_sim.minischema): types, allowed keys, enums, patterns;
  2. meaning, here: unique robot ids, team matches id, the world and named
     spawns exist, what each robot type may have, and the namespace rule for
     one versus several robots.
What a particular backend can run is a third check, in the backend itself.
"""
import json
import copy
import math
import os

import yaml

from . import contract, minischema, paths, savedmap

SCHEMA_FILE = os.path.join(paths.SCENARIOS_DIR, 'schema.json')
WORLDS_FILE = os.path.join(paths.SCENARIOS_DIR, 'worlds.yaml')
DEFAULT_SCENARIO = os.path.join(paths.SCENARIOS_DIR, 'sentry_solo.yaml')

DEFAULT_SENSORS = {'odin1_lidar': True, 'imu': True, 'aim_camera': False,
                   'operator_camera': False}
DEFAULT_STACK = {'nav': False, 'autoaim': False, 'detector': 'ground_truth',
                 'localization': 'truth'}
NO_SENSORS = {name: False for name in DEFAULT_SENSORS}
NO_STACK = {'nav': False, 'autoaim': False, 'detector': 'ground_truth', 'localization': 'truth'}
DEFAULT_MOTION = {'trajectory': 'static'}
SENTRY_ONLY = ('shooter', 'gimbal', 'gimbal_transport', 'sensors', 'stack', 'perception', 'chassis', 'input')
FAULT_CHANNELS = ('lidar', 'imu', 'odometry', 'camera', 'aim_command', 'chassis_command')
# Keys that used to be in a scenario and are now chosen when a run starts.
MOVED_TO_LAUNCH = {
    'display': 'how a run is watched is no longer part of a scenario; choose it when it '
               'starts: Visual (default) or Headless (./arc up --headless, the dashboard\'s '
               'Headless / Testing). Remove this key.',
    'operator': 'RViz and Foxglove are no longer scenario settings: Open RViz in the '
                'dashboard, ./arc view rviz, ./arc up --debug-gui. Remove this key.',
}
DEFAULT_RUN = {'duration_s': 0, 'target_visibility': 'always'}
DEFAULT_PERCEPTION = {'dropout': 0.0, 'latency_s': 0.0, 'position_noise_m': 0.0,
                      'angle_noise_deg': 0.0}
OPPONENT_ONLY = ('motion',)
# Set on a PC to move every run on it to another ROS domain (and Gazebo
# partition). Two PCs on one network otherwise share domain 42 and see each
# other's topics. 0 to 101 is the range that is safe on Linux.
DOMAIN_VARIABLE = 'ARC_ROS_DOMAIN_ID'


class ScenarioError(ValueError):
    def __init__(self, path, problems):
        self.path, self.problems = path, problems
        super().__init__(f'{path}:\n  ' + '\n  '.join(problems))


def _schema():
    with open(SCHEMA_FILE, encoding='utf-8') as handle:
        return json.load(handle)


def worlds():
    with open(WORLDS_FILE, encoding='utf-8') as handle:
        return yaml.safe_load(handle)['worlds']


def structural_errors(data, schema=None):
    schema = schema or _schema()
    try:
        import jsonschema
    except ImportError:
        return minischema.validate(data, schema)
    validator = jsonschema.Draft7Validator(schema)
    return [f'scenario{"".join(f".{p}" if isinstance(p, str) else f"[{p}]" for p in e.absolute_path)}: '
            f'{e.message}' for e in sorted(validator.iter_errors(data), key=str)]


def semantic_errors(data):
    errors = []
    known = worlds()
    world = known.get(data['world'])
    if world is None:
        return [f'world {data["world"]!r} is not in scenarios/worlds.yaml '
                f'(known: {sorted(known)})']
    ids = [r['id'] for r in data['robots']]
    for dup in sorted({i for i in ids if ids.count(i) > 1}):
        errors.append(f'robot id {dup!r} is used more than once')
    for robot in data['robots']:
        if not robot['id'].startswith(robot['team'] + '_'):
            errors.append(f'robot {robot["id"]}: id must start with its team, '
                          f'{robot["team"]}_')
        if not contract.valid_robot_id(robot['id']):
            errors.append(f'robot {robot["id"]}: id does not follow the namespace rule')
        spawn = robot['spawn']
        if isinstance(spawn, str) and spawn not in world['spawns']:
            errors.append(f'robot {robot["id"]}: spawn {spawn!r} is not defined for '
                          f'{data["world"]} (known: {sorted(world["spawns"])})')
        sensors = robot.get('sensors', {})
        if robot['control'] in ('scripted', 'static') and any(sensors.values()):
            errors.append(f'robot {robot["id"]}: {robot["control"]} robots are sensor-free; '
                          'remove its sensors or make it control: stack')
        errors += _type_errors(robot)
    opponents = [r for r in data['robots'] if r['type'] == 'opponent_4plate']
    if opponents:
        aimers = [r for r in data['robots'] if r['type'] == 'sentry'
                  and r.get('stack', {}).get('autoaim')]
        if not aimers:
            errors.append('an opponent_4plate is a target for auto-aim: add a Sentry with '
                          'stack.autoaim: true')
    return errors


def _type_errors(robot):
    """What a robot of each type may have. The opponent is scenery the stack
    shoots at, not a robot with its own stack."""
    rid, errors = robot['id'], []
    if robot['type'] == 'opponent_4plate':
        if robot['control'] != 'scripted':
            errors.append(f'robot {rid}: an opponent_4plate is control: scripted (its motion '
                          'block; the controller can still drive it)')
        for key in SENTRY_ONLY:
            if key in robot:
                errors.append(f'robot {rid}: {key} is for a sentry, not an opponent_4plate')
    else:
        for key in OPPONENT_ONLY:
            if key in robot:
                errors.append(f'robot {rid}: {key} is for an opponent_4plate, not a {robot["type"]}')
    return errors


def load(path=None, control_mode=None):
    """The validated scenario, with defaults filled in and spawns resolved."""
    path = path or DEFAULT_SCENARIO
    with open(path, encoding='utf-8') as handle:
        data = yaml.safe_load(handle)
    if not isinstance(data, dict):
        raise ScenarioError(path, ['the file is not a YAML mapping'])
    moved = [key for key in MOVED_TO_LAUNCH if key in data]
    if moved:
        raise ScenarioError(path, [f'{key}: {MOVED_TO_LAUNCH[key]}' for key in moved])
    problems = structural_errors(data)
    if problems:
        raise ScenarioError(path, problems)
    problems = semantic_errors(data)
    if problems:
        raise ScenarioError(path, problems)
    resolved = resolve(data, path)
    return select_control_mode(resolved, control_mode) if control_mode else resolved


def control_modes(scenario):
    """Supported operator workflows, without multiplying scenario files."""
    robots = scenario['robots']
    robot = next((r for r in robots if r['type'] == 'sentry'), None)
    test = scenario['category'] == 'test'
    single = sum(r['type'] != 'opponent_4plate' for r in robots) == 1 and robot is not None
    battle = any(r['type'] == 'opponent_4plate' for r in robots)
    aim = bool(robot and robot['stack']['autoaim'])
    p = robot['spawn'] if robot else {}
    validated_nav = (scenario['world'] == 'test_arena' and not aim
                     and all(abs(p.get(k, 999) - v) < 1e-6
                             for k, v in dict(x=-1.8, y=-1.5, yaw=0).items()))
    nav = (single and (validated_nav or battle) and robot['chassis'] == 'mcu'
           and robot['sensors']['odin1_lidar'] and robot['sensors']['imu'])
    choices = [
        ('manual', 'Manual — Keyboard', single and not aim,
         'Manual-only opponent/aim launch is not supported.'),
        ('nav', 'Navigate — Click Tactical Map', nav,
         'Requires one Sentry with the production chassis path and Odin sensors.'),
        ('aim', 'Manual — WASD / Gamepad', aim and not robot['stack']['nav'],
         'Requires an existing aim scenario.'),
        ('full', 'Match Autonomy', nav,
         'Requires one Sentry with production Nav2 and Odin sensors.'),
    ]
    if test:
        return [dict(id='configured', label='Engineering test configuration', supported=True, reason='')]
    return [dict(id=k, label=label, supported=ok, reason='' if ok else reason)
            for k, label, ok, reason in choices]


def select_control_mode(scenario, mode):
    choice = next((c for c in control_modes(scenario) if c['id'] == mode), None)
    if not choice or not choice['supported']:
        raise ScenarioError(scenario['path'], [choice['reason'] if choice else f'Unknown control mode: {mode}'])
    result = copy.deepcopy(scenario)
    result['control_mode'] = mode
    # Match Autonomy starts a referee-driven mission dispatcher. Its test inputs
    # and telemetry must use that same ROS source, including in autonomy practice.
    if mode == 'full':
        result['referee']['enabled'] = True
    if mode == 'configured':
        return result
    robot = next(r for r in result['robots'] if r['type'] == 'sentry')
    robot['chassis'] = 'mcu'
    robot['input'] = 'nav' if mode in ('nav', 'full') else 'keyboard'
    robot['stack']['nav'] = mode in ('nav', 'full')
    robot['stack']['localization'] = 'odin_emulated' if mode in ('nav', 'full') else 'truth'
    if not robot['stack']['nav']:
        robot['stack'].pop('map', None)
    return result


def with_saved_map(scenario, path):
    """Select a paired saved map without changing the scenario file."""
    if not path:
        return scenario
    result = copy.deepcopy(scenario)
    robot = next((r for r in result['robots'] if r['type'] == 'sentry'), None)
    if robot is None or not robot['stack']['nav']:
        raise ScenarioError(scenario['path'], ['a saved map needs Navigate or Match Autonomy'])
    robot['stack']['map'] = savedmap.resolve(path)
    return result


def active_faults(faults):
    """Only the fault channels with a nonzero setting: {} means no fault layer."""
    return {channel: {k: v for k, v in settings.items() if v}
            for channel, settings in (faults or {}).items()
            if channel in FAULT_CHANNELS and any(settings.values())}


def machine_domain(path):
    """This PC's ROS domain if the operator set one, else None."""
    raw = os.environ.get(DOMAIN_VARIABLE, '').strip()
    if not raw:
        return None
    if not raw.isdigit() or int(raw) > 101:
        raise ScenarioError(path, [f'{DOMAIN_VARIABLE}={raw!r}: use a whole number from 0 to 101'])
    return int(raw)


def resolve(data, path):
    world = worlds()[data['world']]
    ros = dict({'domain_id': contract.load()['ros']['default_domain_id']}, **data.get('ros', {}))
    domain = machine_domain(path)
    if domain is not None:
        ros['domain_id'] = domain
    # Single-robot compatibility mode counts robots that run a stack. The
    # four-plate opponent is part of the scene: its topics (/aim_target/*) are
    # global, so one Sentry plus an opponent is still single-robot.
    single = sum(r['type'] != 'opponent_4plate' for r in data['robots']) == 1
    robots = []
    for robot in data['robots']:
        spawn = robot['spawn']
        pose = dict(world['spawns'][spawn]) if isinstance(spawn, str) else dict(spawn)
        pose['name'] = spawn if isinstance(spawn, str) else None
        opponent = robot['type'] == 'opponent_4plate'
        resolved = dict(
            robot,
            spawn=pose,
            sensors=dict(NO_SENSORS if opponent else DEFAULT_SENSORS, **robot.get('sensors', {})),
            stack=dict(NO_STACK if opponent else DEFAULT_STACK, **robot.get('stack', {})),
            # Single-robot compatibility mode: no namespace, so every name is
            # exactly as in the contract and the existing checks apply as-is.
            namespace='' if single or opponent else robot['id'],
        )
        if resolved['stack'].get('map'):
            resolved['stack']['map'] = savedmap.resolve(resolved['stack']['map'])
        if opponent:
            resolved['motion'] = dict(DEFAULT_MOTION, **robot.get('motion', {}))
        else:
            resolved['shooter'] = robot.get('shooter', False)
            resolved['gimbal'] = robot.get('gimbal', 'fixed')
            resolved['perception'] = dict(DEFAULT_PERCEPTION, **robot.get('perception', {}))
            resolved['chassis'] = robot.get('chassis', 'direct')
            resolved['gimbal_transport'] = robot.get('gimbal_transport', 'ros')
            resolved['input'] = robot.get('input', 'keyboard')
        robots.append(resolved)
    return dict(
        data,
        path=os.path.abspath(path),
        title=data.get('title', data['name']),
        category=data.get('category', 'practice'),
        run=dict(DEFAULT_RUN, **data.get('run', {})),
        faults=active_faults(data.get('faults', {})),
        time=dict({'real_time_factor': 1.0}, **data.get('time', {})),
        ros=ros,
        referee=dict({'enabled': False}, **data.get('referee', {})),
        metrics=dict({'bag': False}, **data.get('metrics', {})),
        world_info=world,
        robots=robots,
    )


def describe(scenario):
    lines = [f'{scenario["name"]}: {scenario["backend"]} backend, world {scenario["world"]}, '
             f'mode {scenario["mode"]}, {scenario["category"]}, ROS domain '
             f'{scenario["ros"]["domain_id"]}']
    for r in scenario['robots']:
        p = r['spawn']
        where = f'spawn ({p["x"]:.2f}, {p["y"]:.2f}, {math.degrees(p["yaw"]):.0f} deg)'
        if r['type'] == 'opponent_4plate':
            lines.append(f'  {r["id"]}: opponent_4plate, {r["control"]}, {where}, '
                         f'motion {r["motion"]["trajectory"]}')
            continue
        on = [k for k, v in r['sensors'].items() if v] or ['no sensors']
        ns = r['namespace'] or '(none: single-robot compatibility mode)'
        stack = [k for k in ('nav', 'autoaim') if r['stack'][k]]
        lines.append(f'  {r["id"]}: {r["control"]}, {where}, sensors {", ".join(on)}, '
                     f'gimbal {r["gimbal"]}, stack {", ".join(stack) or "chassis only"}, '
                     f'namespace {ns}')
    return '\n'.join(lines)
