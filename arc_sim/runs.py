"""One directory per run: the resolved scenario, logs and state.

runs/current points at the run `./arc down` and `./arc status` act on.
"""
import json
import fcntl
import os
import time

import yaml

from . import paths

CURRENT = os.path.join(paths.RUNS_DIR, 'current')


def create(scenario):
    stamp = time.strftime('%Y%m%d-%H%M%S')
    path = os.path.join(paths.RUNS_DIR, f'{stamp}-{scenario["name"]}')
    os.makedirs(path, exist_ok=True)
    with open(os.path.join(path, 'scenario.resolved.yaml'), 'w', encoding='utf-8') as handle:
        yaml.safe_dump({k: v for k, v in scenario.items() if k != 'world_info'}, handle,
                       sort_keys=False)
    tmp = CURRENT + '.tmp'
    if os.path.lexists(tmp):
        os.remove(tmp)
    os.symlink(os.path.basename(path), tmp)
    os.replace(tmp, CURRENT)
    return path


def current():
    return os.path.realpath(CURRENT) if os.path.lexists(CURRENT) else None


def read(path=None):
    path = path or current()
    if not path:
        return None
    try:
        with open(os.path.join(path, 'run.json'), encoding='utf-8') as handle:
            fcntl.flock(handle, fcntl.LOCK_SH)
            content = handle.read()
            return json.loads(content) if content else None
    except FileNotFoundError:
        return None


def write(path, **fields):
    # Readers (including dashboard polling) must not see a truncated JSON file.
    # Lock the existing file; no lock file or replacement state file is needed.
    with open(os.path.join(path, 'run.json'), 'a+', encoding='utf-8') as handle:
        fcntl.flock(handle, fcntl.LOCK_EX)
        handle.seek(0)
        content = handle.read()
        state = json.loads(content) if content else {}
        state.update(fields)
        handle.seek(0)
        handle.truncate()
        json.dump(state, handle, indent=2, sort_keys=True)
        handle.write('\n')
    return state


def event(path, name):
    """Record a timestamp, e.g. when each readiness gate passed."""
    state = read(path) or {}
    events = state.get('events', {})
    events[name] = round(time.time() - state.get('started_at', time.time()), 2)
    return write(path, events=events)
