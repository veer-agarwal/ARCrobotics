"""The Localization and Patrol routes of the dashboard (simulation/arc_dashboard/coverage.py).

A small lidar model reveals the map as a pretend robot drives where RouteRunner sends it."""
import math
import os
import sys
import unittest

from arc_sim import paths

sys.path.insert(0, os.path.join(paths.REPO_ROOT, 'simulation', 'arc_dashboard'))
import coverage  # noqa: E402

RES = 0.1


def tournament():
    """The 5 x 5 m Sentry Tournament field: walls, and two bunkers on the diagonal."""
    boxes = [(-1.1, -0.35, -0.5, 0.45), (0.5, -0.45, 1.1, 0.35)]
    return world(-2.5, -2.5, 2.5, 2.5, boxes)


def big_room():
    """A 12 x 8 m room with three obstacles, like the test arena."""
    return world(-6.0, -4.0, 6.0, 4.0, [(-2.0, -1.0, -1.0, 1.5), (1.5, -3.0, 2.5, -0.5), (3.0, 1.0, 4.5, 2.0)])


def world(x0, y0, x1, y1, boxes):
    """Truth: 100 wall or obstacle, 0 floor. One wall cell round the floor, then a margin."""
    margin = 1.0
    ox, oy = x0 - margin, y0 - margin
    w, h = int(round((x1 - x0 + 2 * margin) / RES)), int(round((y1 - y0 + 2 * margin) / RES))
    truth = [0] * (w * h)
    for cy in range(h):
        for cx in range(w):
            x, y = ox + (cx + 0.5) * RES, oy + (cy + 0.5) * RES
            inside = x0 < x < x1 and y0 < y < y1
            wall = not inside and x0 - RES < x < x1 + RES and y0 - RES < y < y1 + RES
            box = any(a < x < c and b < y < d for a, b, c, d in boxes)
            truth[cy * w + cx] = 100 if wall or box else 0 if inside else -2    # -2: outside, never seen
    return coverage.Grid(w, h, RES, ox, oy, truth)


def scan(truth, seen, x, y, reach=5.0):
    """Mark what a lidar at (x, y) sees: free cells along each ray, and the cell that stops it."""
    cell = truth.cell(x, y)
    for k in range(360):
        dx, dy = math.cos(math.radians(k)), math.sin(math.radians(k))
        for step in range(int(reach / RES) + 1):
            cx, cy = int(round(cell[0] + dx * step)), int(round(cell[1] + dy * step))
            if not (0 <= cx < truth.width and 0 <= cy < truth.height):
                break
            i = cy * truth.width + cx
            if truth.data[i] == -2:
                break
            seen.data[i] = truth.data[i]
            if truth.data[i] >= coverage.OCCUPIED:
                break


def drive(runner, truth, start, limit=400, fail=()):
    """Run the route. Each goal is reached in one step, scanning along the straight line to it
    and at it. Goals whose number is in `fail` are reported failed instead."""
    seen = coverage.Grid(truth.width, truth.height, RES, truth.origin_x, truth.origin_y, [-1] * len(truth.data))
    pose, now, status, goals = start, 0.0, None, []
    scan(truth, seen, *pose)
    for _ in range(limit):
        goal = runner.step(now, seen, pose, status)
        now += 3.0
        if goal is not None:
            goals.append(goal)
            if len(goals) in fail:
                status = 'failed'
                continue
            for k in range(1, 11):
                scan(truth, seen, pose[0] + (goal[0] - pose[0]) * k / 10, pose[1] + (goal[1] - pose[1]) * k / 10)
            pose, status = goal, 'arrived'
        if runner.mode not in ('localizing', 'patrolling'):
            break
    return seen, pose, goals


def unmapped_floor(truth, seen):
    floor = [i for i, v in enumerate(truth.data) if v == 0]
    return sum(1 for i in floor if seen.data[i] < 0) / len(floor)


class Localization(unittest.TestCase):
    def check(self, truth, start):
        runner = coverage.RouteRunner()
        runner.start_localization()
        seen, pose, goals = drive(runner, truth, start)
        self.assertEqual(runner.mode, 'localized', runner.text)
        self.assertIsNone(runner.status()['target'])
        self.assertLess(unmapped_floor(truth, seen), 0.02)
        self.assertLessEqual(len(goals), coverage.MAX_STOPS)
        clear = coverage.clearance(truth)
        for x, y in goals:
            cx, cy = truth.cell(x, y)
            self.assertEqual(truth.data[cy * truth.width + cx], 0, (x, y))
            self.assertGreaterEqual(clear[cy * truth.width + cx], coverage.GOAL_CLEARANCE_M - RES, (x, y))
        return seen, pose, goals

    def test_tournament_field_from_the_red_starting_zone(self):
        _, _, goals = self.check(tournament(), (-2.0, 2.0))
        self.assertGreaterEqual(len(goals), 1)      # the bunkers hide floor from the Starting Zone

    def test_big_room(self):
        self.check(big_room(), (-5.25, 0.0))

    def test_on_a_finished_map_the_sweep_is_one_lap(self):
        truth = tournament()
        seen = coverage.Grid(truth.width, truth.height, RES, truth.origin_x, truth.origin_y,
                             [-1 if v == -2 else v for v in truth.data])
        runner = coverage.RouteRunner()
        runner.start_localization()
        pose, now, status, goals = (-2.0, 2.0), 0.0, None, []
        while runner.mode == 'localizing' and now < 600:
            goal = runner.step(now, seen, pose, status)
            now += 3.0
            if goal is not None:
                goals.append(goal)
                pose, status = goal, 'arrived'
        self.assertEqual(runner.mode, 'localized', runner.text)
        loop = coverage.patrol_loop(seen, (-2.0, 2.0))
        self.assertEqual(sorted(goals), sorted(loop))
        self.assertEqual(goals[0], min(loop, key=lambda p: math.hypot(p[0] + 2.0, p[1] - 2.0)))

    def test_waits_for_a_map(self):
        truth = tournament()
        runner = coverage.RouteRunner()
        runner.start_localization()
        self.assertIsNone(runner.step(0.0, None, None, None))
        empty = coverage.Grid(truth.width, truth.height, RES, truth.origin_x, truth.origin_y, [-1] * len(truth.data))
        self.assertIsNone(runner.step(1.0, empty, (-2.0, 2.0), None))
        self.assertEqual(runner.mode, 'localizing')
        self.assertIn('Waiting', runner.text)

    def test_failed_goals_are_skipped_and_five_in_a_row_stop_the_sweep(self):
        truth = big_room()
        runner = coverage.RouteRunner()
        runner.start_localization()
        seen, _, goals = drive(runner, truth, (-5.25, 0.0), fail={2})
        self.assertEqual(runner.mode, 'localized', runner.text)
        self.assertLess(unmapped_floor(truth, seen), 0.02)
        runner = coverage.RouteRunner()
        runner.start_localization()
        _, _, goals = drive(runner, truth, (-5.25, 0.0), fail=set(range(1, 99)))
        self.assertEqual(runner.mode, 'idle')
        self.assertEqual(len(goals), coverage.MAX_FAILURES)
        self.assertIn('could not reach', runner.text)

    def test_a_goal_in_progress_is_left_alone_until_it_times_out(self):
        truth = big_room()
        runner = coverage.RouteRunner()
        runner.start_localization()
        seen = coverage.Grid(truth.width, truth.height, RES, truth.origin_x, truth.origin_y, [-1] * len(truth.data))
        scan(truth, seen, -5.25, 0.0)
        goal = runner.step(0.0, seen, (-5.25, 0.0), None)
        self.assertIsNotNone(goal)
        for now in (1.0, 30.0, 100.0):
            self.assertIsNone(runner.step(now, seen, (-5.25, 0.0), 'accepted'))
            self.assertEqual(runner.status()['target'], {'x': goal[0], 'y': goal[1]})
        self.assertIsNone(runner.step(coverage.GOAL_TIMEOUT_S + 1, seen, (-5.25, 0.0), 'accepted'))
        self.assertIsNone(runner.status()['target'])
        # Never accepted at all: given up sooner.
        runner.start_localization()
        runner.step(0.0, seen, (-5.25, 0.0), None)
        self.assertIsNotNone(runner.status()['target'])
        runner.step(coverage.ACCEPT_TIMEOUT_S + 1, seen, (-5.25, 0.0), 'sent')
        self.assertIsNone(runner.status()['target'])


class Patrol(unittest.TestCase):
    def mapped(self, truth):
        return coverage.Grid(truth.width, truth.height, RES, truth.origin_x, truth.origin_y,
                             [-1 if v == -2 else v for v in truth.data])

    def test_the_loop_goes_round_the_whole_floor(self):
        for truth, start, span in ((tournament(), (-2.0, 2.0), 2.5), (big_room(), (-5.25, 0.0), 6.0)):
            loop = coverage.patrol_loop(self.mapped(truth), start)
            self.assertGreaterEqual(len(loop), 4, loop)
            clear = coverage.clearance(truth)
            for x, y in loop:
                cx, cy = truth.cell(x, y)
                self.assertGreaterEqual(clear[cy * truth.width + cx], coverage.GOAL_CLEARANCE_M - 1e-6)
            xs, ys = [p[0] for p in loop], [p[1] for p in loop]
            self.assertGreater(max(xs) - min(xs), span)
            self.assertGreater(max(ys) - min(ys), 2.5)
            # In order round the loop: the heading from the middle only ever turns one way.
            mx, my = sum(xs) / len(xs), sum(ys) / len(ys)
            angles = [math.atan2(y - my, x - mx) for x, y in loop]
            turns = sum(1 for a, b in zip(angles, angles[1:] + angles[:1]) if b < a)
            self.assertEqual(turns, 1, angles)

    def test_patrol_repeats_until_stopped(self):
        truth = tournament()
        seen = self.mapped(truth)
        runner = coverage.RouteRunner()
        runner.start_patrol()
        pose, now, status, goals = (-2.0, 2.0), 0.0, None, []
        for _ in range(200):
            goal = runner.step(now, seen, pose, status)
            now += 3.0
            if goal is not None:
                goals.append(goal)
                pose, status = goal, 'arrived'
        self.assertEqual(runner.mode, 'patrolling')
        loop = coverage.patrol_loop(seen, (-2.0, 2.0))
        self.assertGreaterEqual(len(goals), 3 * len(loop))
        self.assertEqual(set(goals), set(loop))
        self.assertGreaterEqual(runner.laps, 2)
        goal = None
        while goal is None:                      # stop while a goal is under way
            goal = runner.step(now, seen, pose, 'arrived')
            now += 3.0
        self.assertTrue(runner.stop())
        self.assertEqual(runner.mode, 'idle')
        self.assertFalse(runner.stop())
        self.assertIsNone(runner.step(now, seen, pose, 'accepted'))

    def test_no_patrol_without_a_map(self):
        truth = tournament()
        empty = coverage.Grid(truth.width, truth.height, RES, truth.origin_x, truth.origin_y, [-1] * len(truth.data))
        runner = coverage.RouteRunner()
        runner.start_patrol()
        self.assertIsNone(runner.step(0.0, empty, (-2.0, 2.0), None))
        self.assertEqual(runner.mode, 'idle')
        self.assertIn('Start localization', runner.text)


if __name__ == '__main__':
    unittest.main()
