"""Localization and patrol routes for the dashboard's Navigate runs. No ROS here.

Start localization: drive to wherever the most unmapped floor can be seen from,
again and again, until the occupancy map has nothing left to fill, then once
round the arena. Then hold.
Patrol: loop round the outside of the mapped floor until told to stop.

The route is chosen from the same /map the planner uses, so it works in any
world. The bridge (dashboard_bridge.py) feeds RouteRunner.step() the map, the
robot's position and Nav2's word on the last goal, and publishes what it returns
on the goal interface Click-to-go already uses.

    python3 -m pytest tests/unit/test_coverage.py
"""
import math
from collections import deque

OCCUPIED = 50                  # OccupancyGrid: -1 unknown, 0..100 probability
# Nav2 keeps the robot's centre 0.31 m from a wall (half the 0.58 m body, padded).
# Routes are searched a little wider than that, and stops are picked wider again,
# so a goal is never placed where the planner would refuse it.
TRAVERSE_CLEARANCE_M = 0.35
GOAL_CLEARANCE_M = 0.50
VIEW_RANGE_M = 2.5             # how far a stop is credited with seeing
VIEW_RAYS = 24
MIN_GAIN_CELLS = 6             # fewer unmapped cells in view than this is not worth a stop
STOP_SPACING_M = 0.5           # never stop twice within this distance
MIN_MOVE_M = 0.5
CANDIDATE_STRIDE = 3           # cells
ARRIVED_M = 0.30
GOAL_TIMEOUT_S = 120.0         # wall seconds; the simulation can run slower than real time
ACCEPT_TIMEOUT_S = 20.0
SETTLE_S = 2.0                 # let the map take in the new view before choosing again
MAX_STOPS = 60
MAX_FAILURES = 5
PATROL_SECTORS = 8
FINISHED = ('arrived', 'short', 'failed', 'canceled')


class Grid:
    """A nav_msgs/OccupancyGrid, axis-aligned: data[y * width + x]."""

    def __init__(self, width, height, resolution, origin_x, origin_y, data):
        self.width, self.height, self.resolution = int(width), int(height), float(resolution)
        self.origin_x, self.origin_y, self.data = float(origin_x), float(origin_y), data

    def cell(self, x, y):
        cx = int(math.floor((x - self.origin_x) / self.resolution))
        cy = int(math.floor((y - self.origin_y) / self.resolution))
        return (cx, cy) if 0 <= cx < self.width and 0 <= cy < self.height else None

    def point(self, cx, cy):
        return (self.origin_x + (cx + 0.5) * self.resolution,
                self.origin_y + (cy + 0.5) * self.resolution)

    def usable(self):
        return (self.width > 0 and self.height > 0 and self.resolution > 0
                and len(self.data) == self.width * self.height)


def clearance(grid):
    """Distance in metres from every cell to the nearest occupied one (two-pass chamfer)."""
    w, h, data = grid.width, grid.height, grid.data
    far = float(w + h)
    dist = [0.0 if value >= OCCUPIED else far for value in data]
    diagonal = math.sqrt(2.0)
    for y in range(h):
        row = y * w
        for x in range(w):
            i = row + x
            best = dist[i]
            if best == 0.0:
                continue
            if x and dist[i - 1] + 1 < best:
                best = dist[i - 1] + 1
            if y:
                if dist[i - w] + 1 < best:
                    best = dist[i - w] + 1
                if x and dist[i - w - 1] + diagonal < best:
                    best = dist[i - w - 1] + diagonal
                if x < w - 1 and dist[i - w + 1] + diagonal < best:
                    best = dist[i - w + 1] + diagonal
            dist[i] = best
    for y in range(h - 1, -1, -1):
        row = y * w
        for x in range(w - 1, -1, -1):
            i = row + x
            best = dist[i]
            if best == 0.0:
                continue
            if x < w - 1 and dist[i + 1] + 1 < best:
                best = dist[i + 1] + 1
            if y < h - 1:
                if dist[i + w] + 1 < best:
                    best = dist[i + w] + 1
                if x < w - 1 and dist[i + w + 1] + diagonal < best:
                    best = dist[i + w + 1] + diagonal
                if x and dist[i + w - 1] + diagonal < best:
                    best = dist[i + w - 1] + diagonal
            dist[i] = best
    return [d * grid.resolution for d in dist]


def reachable(grid, clear, pose):
    """Cells the robot can drive to: {index: path length in metres}. Only mapped free
    floor wider than the footprint counts, as for the planner."""
    w, h, data = grid.width, grid.height, grid.data

    def open_cell(i):
        return 0 <= data[i] < OCCUPIED and clear[i] >= TRAVERSE_CLEARANCE_M

    start = grid.cell(pose[0], pose[1])
    if start is None:
        return {}
    seed = start[1] * w + start[0]
    if not open_cell(seed):
        # The robot can stand closer to a wall than a route may run (a Starting Zone
        # in a corner). Begin from the nearest open floor within a metre and a half.
        reach = int(math.ceil(1.5 / grid.resolution))
        best = None
        for cy in range(max(0, start[1] - reach), min(h, start[1] + reach + 1)):
            for cx in range(max(0, start[0] - reach), min(w, start[0] + reach + 1)):
                i = cy * w + cx
                if open_cell(i):
                    d = math.hypot(cx - start[0], cy - start[1])
                    if d <= reach and (best is None or d < best[0]):
                        best = (d, i)
        if best is None:
            return {}
        seed = best[1]
    steps = {seed: 0.0}
    queue = deque([seed])
    diagonal = math.sqrt(2.0)
    while queue:
        i = queue.popleft()
        x, y, base = i % w, i // w, steps[i]
        for dx, dy, cost in ((1, 0, 1), (-1, 0, 1), (0, 1, 1), (0, -1, 1),
                             (1, 1, diagonal), (1, -1, diagonal), (-1, 1, diagonal), (-1, -1, diagonal)):
            nx, ny = x + dx, y + dy
            if 0 <= nx < w and 0 <= ny < h:
                j = ny * w + nx
                if j not in steps and open_cell(j):
                    steps[j] = base + cost
                    queue.append(j)
    return {i: d * grid.resolution for i, d in steps.items()}


_RAYS = [(math.cos(2 * math.pi * k / VIEW_RAYS), math.sin(2 * math.pi * k / VIEW_RAYS))
         for k in range(VIEW_RAYS)]


def view_gain(grid, cx, cy):
    """Unmapped cells in line of sight of a cell. A ray ends at the first occupied cell,
    so the far side of a wall and the inside of an obstacle never count."""
    w, h, data = grid.width, grid.height, grid.data
    reach = int(VIEW_RANGE_M / grid.resolution)
    seen = set()
    for dx, dy in _RAYS:
        for step in range(1, reach + 1):
            x, y = int(round(cx + dx * step)), int(round(cy + dy * step))
            if not (0 <= x < w and 0 <= y < h):
                break
            value = data[y * w + x]
            if value >= OCCUPIED:
                break
            if value < 0:
                seen.add(y * w + x)
    return len(seen)


def exploration_goal(grid, pose, visited=()):
    """The next stop of a mapping sweep: (x, y), or None when nothing is left to see.
    Returns 'wait' while the robot is not on mapped floor yet."""
    if grid is None or not grid.usable():
        return 'wait'
    clear = clearance(grid)
    steps = reachable(grid, clear, pose)
    if not steps:
        return 'wait'
    w = grid.width
    best = None
    for i, path in steps.items():
        cx, cy = i % w, i // w
        if cx % CANDIDATE_STRIDE or cy % CANDIDATE_STRIDE or clear[i] < GOAL_CLEARANCE_M:
            continue
        x, y = grid.point(cx, cy)
        if math.hypot(x - pose[0], y - pose[1]) < MIN_MOVE_M:
            continue
        if any(math.hypot(x - vx, y - vy) < STOP_SPACING_M for vx, vy in visited):
            continue
        gain = view_gain(grid, cx, cy)
        if gain < MIN_GAIN_CELLS:
            continue
        score = gain / (1.0 + path)
        if best is None or score > best[0]:
            best = (score, x, y)
    return None if best is None else (round(best[1], 2), round(best[2], 2))


def patrol_loop(grid, pose):
    """Stops round the outside of the floor the robot can reach, in order round the loop."""
    if grid is None or not grid.usable():
        return []
    clear = clearance(grid)
    steps = reachable(grid, clear, pose)
    w = grid.width
    floor = [grid.point(i % w, i // w) for i in steps if clear[i] >= GOAL_CLEARANCE_M]
    if len(floor) < PATROL_SECTORS:
        return []
    mx = sum(p[0] for p in floor) / len(floor)
    my = sum(p[1] for p in floor) / len(floor)
    sectors = {}
    for x, y in floor:
        radius = math.hypot(x - mx, y - my)
        if radius < 2 * STOP_SPACING_M:
            continue
        sector = int((math.atan2(y - my, x - mx) + math.pi) / (2 * math.pi) * PATROL_SECTORS) % PATROL_SECTORS
        if sector not in sectors or radius > sectors[sector][0]:
            sectors[sector] = (radius, x, y)
    loop = []
    for sector in sorted(sectors):
        _, x, y = sectors[sector]
        if all(math.hypot(x - px, y - py) >= 2 * STOP_SPACING_M for px, py in loop):
            loop.append((round(x, 2), round(y, 2)))
    return loop if len(loop) >= 2 else []


class RouteRunner:
    """Which goal to send next. step() is called about twice a second."""

    def __init__(self):
        self.mode, self.text = 'idle', ''
        self.target, self.sent_at, self.wait_until = None, 0.0, 0.0
        self.visited, self.stops, self.failures = [], 0, 0
        self.loop, self.loop_at, self.laps = None, 0, 0

    def _reset(self):
        self.target, self.wait_until = None, 0.0
        self.visited, self.stops, self.failures = [], 0, 0
        self.loop, self.loop_at, self.laps = None, 0, 0

    def start_localization(self):
        self._reset()
        self.mode, self.text = 'localizing', 'Localization started: looking for unmapped floor…'

    def start_patrol(self):
        self._reset()
        self.mode, self.text = 'patrolling', 'Patrol started: working out the loop…'

    def stop(self, text='Stopped. Holding position.'):
        """True when a goal was under way, so the caller can halt the robot."""
        moving = self.target is not None
        self._reset()
        self.mode, self.text = 'idle', text
        return moving

    def status(self):
        return {'mode': self.mode, 'text': self.text, 'stops': self.stops, 'laps': self.laps,
                'target': None if self.target is None else {'x': self.target[0], 'y': self.target[1]}}

    def step(self, now, grid, pose, goal_status):
        """now: wall seconds. goal_status: Nav2's word on the goal step() last returned
        ('sent', 'accepted', 'arrived', 'short', 'failed', 'canceled'). Returns (x, y) to
        send as a new goal, or None."""
        if self.mode not in ('localizing', 'patrolling'):
            return None
        if pose is None or grid is None:
            self.text = 'Waiting for the map and the robot position…'
            return None
        if self.target is not None:
            left = math.hypot(self.target[0] - pose[0], self.target[1] - pose[1])
            age = now - self.sent_at
            failed = (goal_status in ('failed', 'canceled') or age > GOAL_TIMEOUT_S
                      or (goal_status == 'sent' and age > ACCEPT_TIMEOUT_S))
            if not failed and goal_status not in FINISHED and left > ARRIVED_M:
                where = f'({self.target[0]:.1f}, {self.target[1]:.1f})'
                self.text = (f'Localizing: driving to {where} · {left:.1f} m to go · stop {self.stops}'
                             if self.mode == 'localizing' else
                             f'Patrolling: driving to {where} · {left:.1f} m to go · lap {self.laps + 1}')
                return None
            self.failures = self.failures + 1 if failed and left > ARRIVED_M else 0
            self.target, self.wait_until = None, now + SETTLE_S
            if self.failures >= MAX_FAILURES:
                self.stop(f'Stopped: Nav2 could not reach {MAX_FAILURES} stops in a row.')
                return None
        if now < self.wait_until:
            return None
        if self.mode == 'localizing':
            goal = None if self.stops >= MAX_STOPS or self.loop is not None else (
                exploration_goal(grid, pose, self.visited))
            if goal == 'wait':
                self.text = 'Waiting for the map around the robot…'
                return None
            if goal is None:
                # Nothing unmapped is left in view. One lap of the patrol loop finishes the
                # sweep, so the robot has been right round the arena before it holds.
                if self.loop is None:
                    self.loop = patrol_loop(grid, pose)
                    if self.loop:
                        first = min(range(len(self.loop)), key=lambda k: math.hypot(
                            self.loop[k][0] - pose[0], self.loop[k][1] - pose[1]))
                        self.loop = self.loop[first:] + self.loop[:first]
                    self.loop_at = 0
                if self.loop_at >= len(self.loop):
                    stops = self.stops
                    self._reset()
                    self.mode = 'localized'
                    self.text = (f'Localization done after {stops} stops. Holding position. '
                                 'Press Patrol to loop the arena.')
                    return None
                goal = self.loop[self.loop_at]
                self.loop_at += 1
        else:
            if self.loop is None:
                self.loop = patrol_loop(grid, pose)
                if not self.loop:
                    self.stop('No patrol loop yet: the map is too small. Run Start localization first.')
                    return None
                self.loop_at = min(range(len(self.loop)), key=lambda k: math.hypot(
                    self.loop[k][0] - pose[0], self.loop[k][1] - pose[1]))
            goal = self.loop[self.loop_at]
            self.loop_at = (self.loop_at + 1) % len(self.loop)
            if self.loop_at == 0 and self.stops:
                self.laps += 1
        self.visited.append(goal)
        self.stops += 1
        self.target, self.sent_at = goal, now
        return goal
