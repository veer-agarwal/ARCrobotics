"""One summary per run, from the files the run left in runs/<id>/.

    runs/<id>/run.json                 arc: scenario, state, times, gates, recordings
    runs/<id>/scenario.resolved.yaml   arc: the scenario as it ran
    runs/<id>/backend.log              the simulator's output
    runs/<id>/autoaim/run_*.csv        aim_metrics.py: one row per aim solution
    runs/<id>/autoaim/summary.csv      aim_metrics.py at a clean shutdown (not always written)
    runs/<id>/events.jsonl             bookmarks (./arc mark, the dashboard)
    runs/<id>/bags/<name>/             recordings (./arc record, metrics.bag: true)
    runs/<id>/summary.json             this summary, written when the run stops

Lock time is aim_metrics.py's own definition (aim error under lock_threshold_deg,
1.0, held for lock_hold_s, 0.3, from the first solution), recomputed from the
CSV because its summary.csv is not written when the container is stopped.
Every number is None when its source is missing; nothing is invented.
"""
import csv
import glob
import json
import math
import os
import time

from . import metrics, paths, runs

LOCK_THRESHOLD_DEG = 1.0    # aim_metrics.py lock_threshold_deg default
LOCK_HOLD_S = 0.3           # aim_metrics.py lock_hold_s default


def _aim_rows(path):
    rows = []
    try:
        with open(path, encoding='utf-8', errors='replace', newline='') as handle:
            for record in csv.DictReader(handle):
                try:
                    rows.append((float(record['t']), float(record['aim_error_deg']),
                                 record.get('hit') == 'True'))
                except (KeyError, TypeError, ValueError):
                    continue
    except OSError:
        pass
    return rows


def lock_time(rows, threshold=LOCK_THRESHOLD_DEG, hold=LOCK_HOLD_S):
    """aim_metrics.py's time_to_lock_s: the start of the first stretch with the
    aim error under threshold for at least hold seconds."""
    start = None
    for t, error, _ in rows:
        if error >= threshold:
            start = None
            continue
        if start is None:
            start = t
        if t - start >= hold:
            return start
    return None


def aim_stats(rows):
    if not rows:
        return {'solutions': 0}
    errors = sorted(r[1] for r in rows)
    span = rows[-1][0] - rows[0][0]
    return {
        'solutions': len(rows),
        'sim_duration_s': rows[-1][0],
        'aim_error_mean_deg': sum(errors) / len(errors),
        'aim_error_p95_deg': errors[min(len(errors) - 1, max(0, math.ceil(0.95 * len(errors)) - 1))],
        'aim_error_max_deg': errors[-1],
        'hit_rate': sum(1 for r in rows if r[2]) / len(rows),
        'solutions_per_s': (len(rows) - 1) / span if span > 0 else None,
        'time_to_lock_s': lock_time(rows),
    }


def _node_summary(directory):
    """The last row of aim_metrics.py's summary.csv, when it was written."""
    try:
        with open(os.path.join(directory, 'summary.csv'), encoding='utf-8', newline='') as handle:
            rows = list(csv.DictReader(handle))
    except OSError:
        return None
    return rows[-1] if rows else None


def evaluation(run_dir):
    """Production estimates against truth, from the dashboard bridge's eval.csv:
    mean, p95 and max of each error, and how many samples each had."""
    columns = ('target_center_error_m', 'target_plate_error_m', 'gimbal_yaw_error_deg',
               'gimbal_pitch_error_deg')
    values = {c: [] for c in columns}
    try:
        with open(os.path.join(run_dir, 'eval.csv'), encoding='utf-8', newline='') as handle:
            for record in csv.DictReader(handle):
                for c in columns:
                    try:
                        values[c].append(abs(float(record[c])))
                    except (KeyError, TypeError, ValueError):
                        continue
    except OSError:
        return None
    out = {}
    for c, v in values.items():
        if v:
            v.sort()
            out[c] = {'mean': sum(v) / len(v), 'p95': v[min(len(v) - 1, math.ceil(0.95 * len(v)) - 1)],
                      'max': v[-1], 'samples': len(v)}
    return out or None


def bookmarks(run_dir):
    out = []
    try:
        with open(os.path.join(run_dir, 'events.jsonl'), encoding='utf-8') as handle:
            for line in handle:
                try:
                    out.append(json.loads(line))
                except ValueError:
                    continue
    except OSError:
        pass
    return out


def add_bookmark(run_dir, text, sim_time=None):
    entry = {'wall_time': time.time(), 'sim_time_s': sim_time, 'text': text}
    with open(os.path.join(run_dir, 'events.jsonl'), 'a', encoding='utf-8') as handle:
        handle.write(json.dumps(entry) + '\n')
    return entry


def artifacts(run_dir):
    out = []
    for root, dirs, files in os.walk(run_dir):
        dirs.sort()
        for name in sorted(files):
            path = os.path.join(root, name)
            try:
                size = os.path.getsize(path)
            except OSError:
                continue
            out.append({'path': os.path.relpath(path, run_dir), 'bytes': size})
    return out


def summarize(run_dir):
    state = runs.read(run_dir) or {}
    scenario = {}
    try:
        import yaml
        with open(os.path.join(run_dir, 'scenario.resolved.yaml'), encoding='utf-8') as handle:
            scenario = yaml.safe_load(handle) or {}
    except OSError:
        pass
    csvs = sorted(glob.glob(os.path.join(run_dir, 'autoaim', 'run_*.csv')), key=os.path.getmtime)
    aim = aim_stats(_aim_rows(csvs[-1])) if csvs else None
    node = _node_summary(os.path.join(run_dir, 'autoaim'))
    logs = metrics.log_summary(os.path.join(run_dir, 'backend.log'), now=state.get('stopped_at'))
    detector = logs.get('detector', {}).get('state', '')
    visible = None
    if detector.startswith('plates visible: ['):
        inside = detector[len('plates visible: ['):-1]
        visible = len([p for p in inside.split(',') if p.strip()])
    elif detector:
        visible = 1 if detector == 'plate visible' else 0
    started, stopped = state.get('started_at'), state.get('stopped_at')
    return {
        'run': os.path.basename(run_dir),
        'dir': run_dir,
        'scenario': scenario.get('name'),
        'title': scenario.get('title') or scenario.get('name'),
        'state': state.get('state'),
        'started_at': started,
        'stopped_at': stopped,
        'wall_duration_s': (stopped or time.time()) - started if started else None,
        'gates': state.get('events', {}),
        'aim': aim,
        'aim_metrics_node_summary': node,
        'plate_visible_frac': float(node['plate_visible_frac']) if node and node.get(
            'plate_visible_frac') not in (None, '', 'nan') else None,
        'visible_plates_last': visible,
        'tracker_fps': logs.get('tracker', {}).get('fps'),
        'truth_eval': logs.get('truth_eval'),
        'processor_mode': logs.get('processor', {}).get('mode'),
        'evaluation': evaluation(run_dir),
        'chassis': state.get('chassis'),
        'faults': state.get('faults') or {},
        'parity': _parity(run_dir),
        'recordings': state.get('recordings', []),
        'bookmarks': bookmarks(run_dir),
        'artifacts': artifacts(run_dir),
    }


def _parity(run_dir):
    try:
        with open(os.path.join(run_dir, 'parity.json'), encoding='utf-8') as handle:
            data = json.load(handle)
    except (OSError, ValueError):
        return None
    return {r['name']: r['verdict'] for r in data.get('rows', [])}


def write(run_dir):
    summary = summarize(run_dir)
    with open(os.path.join(run_dir, 'summary.json'), 'w', encoding='utf-8') as handle:
        json.dump(summary, handle, indent=2, default=str)
    return summary


def list_runs(limit=50):
    """Run folders, newest first, with their summary if one was written."""
    if not os.path.isdir(paths.RUNS_DIR):
        return []
    out = []
    for name in sorted(os.listdir(paths.RUNS_DIR), reverse=True):
        path = os.path.join(paths.RUNS_DIR, name)
        if name == 'current' or not os.path.isdir(path) or os.path.islink(path):
            continue
        state = runs.read(path)
        if not state:
            continue  # build/verification artifacts are not simulation runs
        item = {'run': name, 'state': state.get('state'), 'started_at': state.get('started_at'),
                'scenario': os.path.splitext(os.path.basename(state.get('scenario') or ''))[0]
                or None}
        try:
            with open(os.path.join(path, 'summary.json'), encoding='utf-8') as handle:
                saved = json.load(handle)
        except (OSError, ValueError):
            saved = summarize(path)          # a run from before summaries, or still running
        item.update(title=saved.get('title'), aim=saved.get('aim'))
        out.append(item)
        if len(out) >= limit:
            break
    return out
