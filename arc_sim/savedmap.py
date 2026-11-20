"""Saved-map files for the robot-equivalent map -> save -> localize workflow.

The production Odin map is proprietary and cannot be generated without the
device.  ArcSim therefore stores an explicitly labelled simulated-Odin
sidecar beside the Nav2 map.  It records the mapping frame and binds the
occupancy image, resolution, and origin to that simulated localization map.
Changing only the Nav2 origin must make relocalization fail.
"""
import glob
import hashlib
import json
import math
import os
import re
import shlex
import time

import yaml

from . import paths

DEFAULT_NAME = 'sim_map'
MAP_FILE = 'nav2_map.yaml'
IMAGE_STEM = 'nav2_map'
OCTOMAP_FILE = 'octomap.bt'
SIM_ODIN_FILE = 'sim_odin_map.json'
MANIFEST_FILE = 'manifest.json'
MAPS_SUBDIR = 'maps'
NAME_PATTERN = re.compile(r'^[A-Za-z0-9][A-Za-z0-9._-]{0,63}$')
PROFILE = ('config', 'deployments', 'shanghai_sentry.yaml')
RUNS_MOUNT = '/runs'
REPO_MOUNT = '/arc'
SAVE_TIMEOUT_S = 60.0


class MapError(ValueError):
    pass


def valid_name(name):
    return bool(isinstance(name, str) and NAME_PATTERN.match(name))


def thresholds(profile_path=None):
    """Return the production deployment's free/occupied save thresholds."""
    profile_path = profile_path or os.path.join(paths.dep('controls_odin1_nav'), *PROFILE)
    try:
        with open(profile_path, encoding='utf-8') as handle:
            saver = yaml.safe_load(handle)['mapping']['map_saver']
        values = float(saver['free_threshold']), float(saver['occupied_threshold'])
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError) as error:
        raise MapError(f'No map_saver thresholds in {profile_path}: {error}')
    free, occupied = values
    if not all(math.isfinite(v) and 0 < v < 1 for v in values) or free >= occupied:
        raise MapError(f'Invalid map_saver thresholds in {profile_path}: {values}')
    return free, occupied


def map_dir(run_dir, name=DEFAULT_NAME):
    return os.path.join(run_dir, MAPS_SUBDIR, name)


def container_path(host_path):
    """Translate a repository/runs host path to its existing container mount."""
    host = os.path.realpath(os.path.abspath(os.path.expanduser(host_path)))
    for root, mount in ((os.path.realpath(paths.RUNS_DIR), RUNS_MOUNT),
                        (os.path.realpath(paths.REPO_ROOT), REPO_MOUNT)):
        if host == root or host.startswith(root + os.sep):
            return mount + host[len(root):]
    raise MapError(f'{host_path} is outside runs/ and the repository, so the simulator '
                   'container cannot read it')


def resolve(path):
    path = os.path.expanduser(str(path))
    return os.path.normpath(path if os.path.isabs(path) else os.path.join(paths.REPO_ROOT, path))


def _map_data(path):
    with open(path, encoding='utf-8') as handle:
        data = yaml.safe_load(handle)
    if not isinstance(data, dict):
        raise MapError(f'saved map {path} is not a Nav2 map YAML')
    return data


def _image_path(path, data):
    image = str(data['image'])
    return image if os.path.isabs(image) else os.path.join(os.path.dirname(path), image)


def _sha256(path):
    digest = hashlib.sha256()
    with open(path, 'rb') as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b''):
            digest.update(chunk)
    return digest.hexdigest()


def simulated_odin_path(map_yaml):
    return os.path.join(os.path.dirname(map_yaml), SIM_ODIN_FILE)


def write_simulated_odin_map(directory, mapping_spawn):
    """Seal the map pair used by the simulated closed-source Odin substitute."""
    path = os.path.join(directory, MAP_FILE)
    data = _map_data(path)
    image = _image_path(path, data)
    pose = mapping_spawn or {}
    record = {
        'schema': 'arc-simulated-odin-map/1',
        'notice': 'Simulation metadata; this is not a Manifold odin_map.bin.',
        'frame': 'map',
        # ArcSim's mapping frame is the Gazebo world frame. Navigation odometry
        # deliberately restarts at the new spawn and must be aligned to it.
        'map_from_world': [0.0, 0.0, 0.0],
        'mapping_spawn': [float(pose.get('x', 0.0)), float(pose.get('y', 0.0)),
                          float(pose.get('yaw', 0.0))],
        'nav2_map': MAP_FILE,
        'nav2_origin': [float(v) for v in data['origin']],
        'resolution': float(data['resolution']),
        'image_sha256': _sha256(image),
    }
    with open(os.path.join(directory, SIM_ODIN_FILE), 'w', encoding='utf-8') as handle:
        json.dump(record, handle, indent=2)
        handle.write('\n')
    return record


def pair_problems(path):
    """Return mismatches between the Nav2 map and simulated Odin map."""
    out = []
    sidecar = simulated_odin_path(path)
    try:
        data = _map_data(path)
        with open(sidecar, encoding='utf-8') as handle:
            odin = json.load(handle)
        image = _image_path(path, data)
    except FileNotFoundError as error:
        return [f'saved map pair is incomplete: {error.filename} is missing']
    except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError) as error:
        return [f'saved map pair is unreadable: {error}']
    if odin.get('schema') != 'arc-simulated-odin-map/1':
        out.append(f'{sidecar} has an unsupported schema')
    try:
        if [float(v) for v in data['origin']] != [float(v) for v in odin['nav2_origin']]:
            out.append('Nav2 map origin does not match the simulated Odin map')
        if not math.isclose(float(data['resolution']), float(odin['resolution']),
                            rel_tol=0.0, abs_tol=1e-12):
            out.append('Nav2 map resolution does not match the simulated Odin map')
        if _sha256(image) != odin['image_sha256']:
            out.append('Nav2 occupancy image does not match the simulated Odin map')
    except (OSError, ValueError, KeyError, TypeError) as error:
        out.append(f'saved map pair metadata is invalid: {error}')
    return out


def problems(path, require_pair=True):
    """Why this file is not a usable, paired Nav2 map (empty when valid)."""
    try:
        data = _map_data(path)
    except FileNotFoundError:
        return [f'saved map {path} does not exist']
    except (OSError, MapError, yaml.YAMLError) as error:
        return [str(error)]
    out = []
    for key in ('image', 'resolution', 'origin', 'occupied_thresh', 'free_thresh'):
        if key not in data:
            out.append(f'saved map {path} has no {key}')
    if out:
        return out
    image = _image_path(path, data)
    if not os.path.isfile(image) or os.path.getsize(image) == 0:
        out.append(f'saved map image {image} is missing or empty')
    elif os.path.isabs(str(data['image'])):
        out.append(f'saved map {path} names an absolute image path')
    try:
        if not float(data['resolution']) > 0:
            out.append(f'saved map {path} has a non-positive resolution')
        origin = [float(v) for v in data['origin']]
        if len(origin) != 3 or not all(math.isfinite(v) for v in origin):
            raise ValueError
    except (TypeError, ValueError):
        out.append(f'saved map {path} has an invalid resolution or origin')
    if require_pair and not out:
        out += pair_problems(path)
    return out


def save_shell(container_dir, free, occupied, octomap=True, timeout_s=SAVE_TIMEOUT_S):
    """The robot's map_saver call against the production mapping topic."""
    directory = shlex.quote(container_dir)
    prefix = shlex.quote(container_dir + '/' + IMAGE_STEM)
    shell = (f'set -e; mkdir -p {directory}; '
             f'ros2 run nav2_map_server map_saver_cli -t /mapping/occupancy -f {prefix} --fmt pgm '
             f'--mode trinary --free {free:g} --occ {occupied:g} --ros-args '
             f'-p map_subscribe_transient_local:=false -p save_map_timeout:={timeout_s:.1f}; '
             f'test -s {prefix}.yaml; test -s {prefix}.pgm')
    if octomap:
        tree = shlex.quote(container_dir + '/' + OCTOMAP_FILE)
        shell += (f'; ros2 run octomap_server octomap_saver_node --ros-args '
                  f'-p octomap_path:={tree}; test -s {tree}')
    return shell


def manifest(name, run_dir, state, free, occupied, mapping_spawn, octomap=True):
    return {
        'schema': 'arc-saved-map/2',
        'name': name,
        'created_at': time.strftime('%Y-%m-%dT%H:%M:%S%z'),
        'source_run': os.path.basename(run_dir),
        'scenario': state.get('scenario'),
        'control_mode': state.get('control_mode'),
        'controls_source': state.get('controls_source'),
        'topic': '/mapping/occupancy',
        'robot_equivalent': 'save-map.sh map_saver_cli with deployment thresholds',
        'free_threshold': free,
        'occupied_threshold': occupied,
        'mapping_spawn': mapping_spawn,
        'nav2_map': MAP_FILE,
        'simulated_odin_map': SIM_ODIN_FILE,
        'octomap': OCTOMAP_FILE if octomap else None,
    }


def write_manifest(directory, data):
    with open(os.path.join(directory, MANIFEST_FILE), 'w', encoding='utf-8') as handle:
        json.dump(data, handle, indent=2)
        handle.write('\n')


def list_maps(runs_dir=None, limit=50):
    runs_dir = runs_dir or paths.RUNS_DIR
    found = []
    for path in glob.glob(os.path.join(runs_dir, '*', MAPS_SUBDIR, '*', MAP_FILE)):
        run = os.path.relpath(path, runs_dir).split(os.sep, 1)[0]
        if os.path.islink(os.path.join(runs_dir, run)):
            continue
        directory = os.path.dirname(os.path.realpath(path))
        try:
            with open(os.path.join(directory, MANIFEST_FILE), encoding='utf-8') as handle:
                info = json.load(handle)
        except (OSError, ValueError):
            info = {}
        found.append({'name': os.path.basename(directory),
                      'run': os.path.basename(os.path.dirname(os.path.dirname(directory))),
                      'path': os.path.realpath(path), 'created_at': info.get('created_at'),
                      'mtime': os.path.getmtime(path), 'problems': problems(path)})
    found.sort(key=lambda item: item['mtime'], reverse=True)
    return found[:limit]
