"""Game state for the dashboard: an ArcSim-owned PLACEHOLDER, not a referee.

INCOMPLETE BY DESIGN. There is no live referee yet (ROADMAP.md, P2): nothing
here derives HP from hits, heat from shots or a phase from a rulebook. It is a
small state machine an operator drives by hand:

    idle --start--> running --pause--> paused --start--> running
    any  --reset--> idle                (clears the manual values too)
    running --(duration reached, only if rules/arc2026.yaml gives one)--> ended

The timer is wall-clock time while running (not simulation time). Rule values
come only from rules/arc2026.yaml, where every official value is null today:
the timer then counts up, and HP / ammo / heat are unknown unless an operator
sets them (marked "manual"). The state lives in runs/<id>/match.json, so the
CLI (./arc match) and the dashboard share it.
"""
import json
import os
import time

import yaml

from . import paths
from .sources.sentry_health import MAX_HP

RULES_FILE = os.environ.get('ARC_RULES_FILE') or os.path.join(paths.REPO_ROOT, 'rules',
                                                              'arc2026.yaml')
STATES = ('idle', 'running', 'paused', 'ended')
FIELDS = {'hp': int, 'ammo': int, 'heat': int, 'alive': bool}
HP_MAX = MAX_HP  # real competition HP (sentry_sim/health.py); the official value stays in the rules file
RULE_FOR = {'hp': 'max_hp', 'ammo': 'initial_ammo', 'heat': None}


class MatchError(ValueError):
    pass


def rules():
    with open(RULES_FILE, encoding='utf-8') as handle:
        return yaml.safe_load(handle)


def _path(run_dir):
    return os.path.join(run_dir, 'match.json')


def load(run_dir):
    try:
        with open(_path(run_dir), encoding='utf-8') as handle:
            return json.load(handle)
    except (OSError, ValueError):
        return {'state': 'idle', 'elapsed_s': 0.0, 'running_since': None, 'manual': {},
                'events': []}


def _save(run_dir, data):
    tmp = _path(run_dir) + '.tmp'
    with open(tmp, 'w', encoding='utf-8') as handle:
        json.dump(data, handle, indent=2)
    os.replace(tmp, _path(run_dir))


def _elapsed(data, now):
    running = data['state'] == 'running' and data['running_since'] is not None
    extra = now - data['running_since'] if running else 0
    return data['elapsed_s'] + extra


def act(run_dir, action, now=None):
    """start | pause | reset. Returns the new status."""
    now = time.time() if now is None else now
    data = load(run_dir)
    state = data['state']
    if action == 'start':
        if state == 'running':
            raise MatchError('the match is already running')
        if state == 'ended':
            raise MatchError('the match has ended; reset it first')
        data.update(state='running', running_since=now)
    elif action == 'pause':
        if state != 'running':
            raise MatchError('only a running match can be paused')
        data.update(state='paused', elapsed_s=_elapsed(data, now), running_since=None)
    elif action == 'reset':
        data.update(state='idle', elapsed_s=0.0, running_since=None, manual={})
    else:
        raise MatchError(f'unknown action {action!r} (start, pause, reset)')
    data['events'].append({'wall_time': now, 'action': action})
    _save(run_dir, data)
    return data


def set_value(run_dir, robot_id, field, value):
    """An operator-set value (MANUAL): hp, ammo, heat (whole numbers >= 0) or alive."""
    if field not in FIELDS:
        raise MatchError(f'unknown field {field!r} ({", ".join(FIELDS)})')
    if FIELDS[field] is bool:
        if isinstance(value, str):
            value = value.lower() in ('1', 'true', 'yes', 'alive')
        value = bool(value)
    else:
        if field == 'hp' and (isinstance(value, bool) or not str(value).isdigit()):
            raise MatchError(f'HP must be a whole number from 0 to {HP_MAX}')
        try:
            value = int(value)
        except (TypeError, ValueError):
            raise MatchError(f'{field} must be a whole number')
        if value < 0:
            raise MatchError(f'{field} cannot be negative')
        if field == 'hp' and value > HP_MAX:
            raise MatchError(f'HP must be a whole number from 0 to {HP_MAX}')
    data = load(run_dir)
    data['manual'].setdefault(robot_id, {})[field] = value
    _save(run_dir, data)
    return data


def status(run_dir, scenario, now=None):
    """What the dashboard shows. Every number says where it came from."""
    now = time.time() if now is None else now
    data = load(run_dir) if run_dir else load('/nonexistent')
    rule = rules()
    duration = (rule.get('match') or {}).get('duration_s')
    elapsed = _elapsed(data, now)
    state = data['state']
    if duration is not None and state == 'running' and elapsed >= duration:
        state, elapsed = 'ended', float(duration)
    robots = []
    for robot in (scenario or {}).get('robots', []):
        limits = (rule.get('robots') or {}).get(robot['type']) or {}
        manual = data['manual'].get(robot['id'], {})
        entry = {'id': robot['id'], 'team': robot['team'], 'type': robot['type']}
        for field in ('hp', 'ammo', 'heat'):
            if field in manual:
                entry[field] = {'value': manual[field], 'source': 'manual'}
            elif field == 'heat':
                entry[field] = {'value': None, 'source': 'unknown'}
            else:
                value = limits.get(RULE_FOR[field])
                entry[field] = {'value': value, 'source': 'rules' if value is not None else 'unknown'}
        if 'alive' in manual:
            entry['alive'] = {'value': manual['alive'], 'source': 'manual'}
        elif entry['hp']['value'] is not None:
            entry['alive'] = {'value': entry['hp']['value'] > 0, 'source': entry['hp']['source']}
        else:
            entry['alive'] = {'value': True, 'source': 'placeholder'}
        entry['max_hp'] = limits.get('max_hp')
        entry['heat_limit'] = limits.get('heat_limit')
        robots.append(entry)
    return {
        'placeholder': True,
        'note': ('Placeholder game state, not a referee: no hits, damage, heat or ammo are '
                 'simulated. Rule values come only from rules/arc2026.yaml.'),
        'rules_source': rule.get('source'),
        'state': state,
        'elapsed_s': round(elapsed, 1),
        'duration_s': duration,
        'remaining_s': None if duration is None else round(max(duration - elapsed, 0.0), 1),
        'clock': 'wall time while running (placeholder)',
        # The Sentry's HP scale: real HP, 0 to hp_max (sentry_sim/health.py). Inputs and labels use it.
        'hp_max': HP_MAX,
        'robots': robots,
        'events': data['events'][-20:],
    }
