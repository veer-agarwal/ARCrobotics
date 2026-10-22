"""Live metrics for the dashboard, read on the host from files a run writes.

No ROS and nothing inside the container:

  runs/<id>/autoaim/run_*.csv   aim_metrics.py: one row per aim solution
                                (t, aim_error_deg, error_yaw_deg, error_pitch_deg, hit, ...)
  runs/<id>/backend.log         the latest summary line of each auto-aim node:
                                aim_truth_eval  "truth eval samples=..., angle_deg_rms=..., miss_m_p95=..."
                                armor_tracker   "Tracker timing mean over N frames: fps=..."
                                armor_processor "TRACK_STATE mode=... target=... omega=... accepted=... rejected=..."
                                gt_armor_detector "plates visible: [...]" / "no plate detected: ..."

A line that does not match is ignored, never an error: these are the nodes'
own log formats, and a change there only blanks a metric.
"""
import csv
import glob
import math
import os
import re
import time

WINDOW_S = 10.0           # rolling window, simulation seconds
TAIL_BYTES = 256 * 1024

TRUTH_RE = re.compile(r'\[aim_truth_eval\]: truth eval (samples=\d+.*)$')
TRACKER_RE = re.compile(r'Tracker timing mean over (\d+) frames: fps=([\d.]+)')
PROCESSOR_RE = re.compile(r'\[armor_processor_node\]: TRACK_STATE (.*)$')
VISIBLE_RE = re.compile(r'\[gt_armor_detector\]: (plates visible: \[[\d, ]*\]|plate visible|'
                        r'no plate detected.*|plate not detected.*)$')
STAMP_RE = re.compile(r'\] \[(\d+\.\d+)\] \[')
PAIR_RE = re.compile(r'(\w+)=\(([^)]*)\)|(\w+)=([^\s,]+)')


def _number(text):
    try:
        value = float(text)
    except (TypeError, ValueError):
        return text
    return value if math.isfinite(value) else None


def _pairs(text):
    out = {}
    for match in PAIR_RE.finditer(text):
        if match.group(1):
            out[match.group(1)] = [_number(v) for v in match.group(2).split(',')]
        else:
            out[match.group(3)] = _number(match.group(4))
    return out


def _percentile(values, fraction):
    if not values:
        return None
    ordered = sorted(values)
    index = min(len(ordered) - 1, max(0, math.ceil(fraction * len(ordered)) - 1))
    return ordered[index]


def _tail_lines(path, size=TAIL_BYTES):
    try:
        with open(path, 'rb') as handle:
            handle.seek(0, os.SEEK_END)
            end = handle.tell()
            handle.seek(max(0, end - size))
            data = handle.read()
    except OSError:
        return []
    lines = data.decode('utf-8', errors='replace').replace('\r', '').split('\n')
    return lines[1:] if end > size else lines


class AimCsv:
    """Incremental reader of one aim_metrics CSV: keeps the rows of the last
    WINDOW_S simulation seconds and a running count of all rows."""

    def __init__(self, path):
        self.path, self.offset, self.header, self.rows, self.total = path, 0, None, [], 0
        self.partial = ''
        # Reset Metrics: rows up to this count are not counted (by row order, so
        # it holds even if simulation time ever steps back).
        self.baseline_t, self.total_at_baseline = None, 0

    def reset(self):
        self.update()
        self.baseline_t = self.rows[-1][0] if self.rows else None
        self.total_at_baseline = self.total

    def update(self):
        try:
            with open(self.path, encoding='utf-8', errors='replace', newline='') as handle:
                handle.seek(self.offset)
                data = handle.read()
                self.offset = handle.tell()
        except OSError:
            return
        text = self.partial + data
        lines = text.split('\n')
        self.partial = lines.pop()               # an unfinished last line waits for the next read
        for row in csv.reader(lines):
            if not row:
                continue
            if self.header is None:
                self.header = row
                continue
            record = dict(zip(self.header, row))
            try:
                self.rows.append((float(record['t']), float(record['aim_error_deg']),
                                  record.get('hit', '') == 'True', self.total + 1))
            except (KeyError, ValueError):
                continue
            self.total += 1
        if self.rows:
            newest = self.rows[-1][0]
            self.rows = [r for r in self.rows if r[0] >= newest - WINDOW_S]

    def summary(self):
        rows = [r for r in self.rows if r[3] > self.total_at_baseline]
        since = {'rows': self.total - self.total_at_baseline, 'window_s': WINDOW_S,
                 'reset_at_sim_s': self.baseline_t}
        if not rows:
            return dict(since, samples=0)
        errors = [r[1] for r in rows]
        span = rows[-1][0] - rows[0][0]
        return dict(since, **{
            'samples': len(rows),
            'sim_time_s': rows[-1][0],
            'aim_error_mean_deg': sum(errors) / len(errors),
            'aim_error_p95_deg': _percentile(errors, 0.95),
            'aim_error_max_deg': max(errors),
            'hit_rate': sum(1 for r in rows if r[2]) / len(rows),
            'solutions_per_s': (len(rows) - 1) / span if span > 0 else None,
        })


def log_summary(log_path, now=None):
    """The latest summary line of each auto-aim node in the run's log."""
    now = time.time() if now is None else now
    out = {}
    for line in reversed(_tail_lines(log_path)):
        stamp = STAMP_RE.search(line)
        age = round(now - float(stamp.group(1)), 1) if stamp else None
        if 'truth_eval' not in out:
            match = TRUTH_RE.search(line)
            if match:
                out['truth_eval'] = dict(_pairs(match.group(1)), age_s=age)
        if 'tracker' not in out:
            match = TRACKER_RE.search(line)
            if match:
                out['tracker'] = {'frames': int(match.group(1)), 'fps': float(match.group(2)),
                                  'age_s': age}
        if 'processor' not in out:
            match = PROCESSOR_RE.search(line)
            if match:
                out['processor'] = dict(_pairs(match.group(1)), age_s=age)
        if 'detector' not in out:
            match = VISIBLE_RE.search(line)
            if match:
                out['detector'] = {'state': match.group(1), 'age_s': age}
        if len(out) == 4:
            break
    return out


class RunMetrics:
    """Metrics of the run in run_dir, read incrementally between calls."""

    def __init__(self):
        self.run_dir, self.csv = None, None
        self.reset_pending = False

    def reset(self):
        """Reset Metrics: the aim figures count from now. The nodes' own
        cumulative summaries (truth evaluation, tracker) cannot be reset
        without restarting them; the dashboard says so."""
        if self.csv is not None:
            self.csv.reset()
        else:
            self.reset_pending = True

    def read(self, run_dir):
        if not run_dir:
            return {}
        if run_dir != self.run_dir:
            self.run_dir, self.csv = run_dir, None
        if self.csv is None:
            files = sorted(glob.glob(os.path.join(run_dir, 'autoaim', 'run_*.csv')),
                           key=os.path.getmtime)
            if files:
                self.csv = AimCsv(files[-1])
                if self.reset_pending:
                    self.csv.reset()
                    self.reset_pending = False
        out = log_summary(os.path.join(run_dir, 'backend.log'))
        if self.csv is not None:
            self.csv.update()
            out['aim'] = self.csv.summary()
        return out
