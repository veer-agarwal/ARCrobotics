"""Load, validate and resolve a scenario file.

Validation has two layers:
  1. structure, from scenarios/schema.json (jsonschema if installed, else
     arc_sim.minischema): types, allowed keys, enums, patterns;
  2. meaning, here: unique robot ids, team matches id, the world and named
     spawns exist, and the namespace rule for one versus several robots.
What a particular backend can run is a third check, in the backend itself.
"""
import json
import math
import os

import yaml

from . import contract, minischema, paths

SCHEMA_FILE = os.path.join(paths.SCENARIOS_DIR, 'schema.json')
WORLDS_FILE = os.path.join(paths.SCENARIOS_DIR, 'worlds.yaml')
DEFAULT_SCENARIO = os.path.join(paths.SCENARIOS_DIR, 'sentry_solo.yaml')

DEFAULT_SENSORS = {'odin1_lidar': True, 'imu': True, 'aim_camera': False,
                   'operator_camera': False}
DEFAULT_STACK = {'nav': False, 'autoaim': False, 'detector': 'ground_truth'}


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
    return errors


def load(path=None):
    """The validated scenario, with defaults filled in and spawns resolved."""
    path = path or DEFAULT_SCENARIO
    with open(path, encoding='utf-8') as handle:
        data = yaml.safe_load(handle)
    if not isinstance(data, dict):
        raise ScenarioError(path, ['the file is not a YAML mapping'])
    problems = structural_errors(data)
    if problems:
        raise ScenarioError(path, problems)
    problems = semantic_errors(data)
    if problems:
        raise ScenarioError(path, problems)
    return resolve(data, path)


def resolve(data, path):
    world = worlds()[data['world']]
    single = len(data['robots']) == 1
    robots = []
    for robot in data['robots']:
        spawn = robot['spawn']
        pose = dict(world['spawns'][spawn]) if isinstance(spawn, str) else dict(spawn)
        pose['name'] = spawn if isinstance(spawn, str) else None
        robots.append(dict(
            robot,
            spawn=pose,
            sensors=dict(DEFAULT_SENSORS, **robot.get('sensors', {})),
            stack=dict(DEFAULT_STACK, **robot.get('stack', {})),
            # Single-robot compatibility mode: no namespace, so every name is
            # exactly as in the contract and the existing checks apply as-is.
            namespace='' if single else robot['id'],
        ))
    return dict(
        data,
        path=os.path.abspath(path),
        display=data.get('display', 'gui'),
        time=dict({'real_time_factor': 1.0}, **data.get('time', {})),
        ros=dict({'domain_id': contract.load()['ros']['default_domain_id']},
                 **data.get('ros', {})),
        operator=dict({'rviz': True, 'foxglove': False}, **data.get('operator', {})),
        referee=dict({'enabled': False}, **data.get('referee', {})),
        metrics=dict({'bag': False}, **data.get('metrics', {})),
        world_info=world,
        robots=robots,
    )


def describe(scenario):
    lines = [f'{scenario["name"]}: {scenario["backend"]} backend, world {scenario["world"]}, '
             f'mode {scenario["mode"]}, {scenario["display"]}, ROS domain '
             f'{scenario["ros"]["domain_id"]}']
    for r in scenario['robots']:
        on = [k for k, v in r['sensors'].items() if v] or ['no sensors']
        ns = r['namespace'] or '(none: single-robot compatibility mode)'
        p = r['spawn']
        lines.append(f'  {r["id"]}: {r["control"]}, spawn ({p["x"]:.2f}, {p["y"]:.2f}, '
                     f'{math.degrees(p["yaw"]):.0f} deg), sensors {", ".join(on)}, '
                     f'namespace {ns}')
    return '\n'.join(lines)
