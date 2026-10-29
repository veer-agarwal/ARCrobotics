"""The scenario presets: complete, runnable, and geometrically what they claim.

A preset says what the Sentry's camera should see of the opponent
(run.target_visibility). These tests check that against the arena itself: rays
from the camera to the plate facing it, through arc_arena.sdf's structural
boxes (arc_sim.sources.field_geometry), and the detector's own range limit
(sentry_autoaim_sim/config/camera.yaml). No simulator needed.
"""
import math
import os
import unittest

import yaml

from arc_sim import paths, scenario
from arc_sim.backends import gazebo
from arc_sim.sources import field_geometry

PRESETS = ('sentry_vs_opponent', 'opponent_spin', 'opponent_strafe', 'close_range_duel',
           'long_range_duel', 'occluded_target', 'target_lost_reacquire', 'stationary_defense',
           'sensor_dropout')
CAMERA_Z = 0.554          # gt_armor_detector's camera at the gimbal mount (its startup log)
CAMERA_AHEAD = 0.05       # autoaim_sim.launch.py CAMERA_MOUNT[0]
PLATE_Z = 0.192           # autoaim_sim.launch.py plate_height default
PLATE_RADIUS = 0.26       # the opponent's plates, robot_model / TargetGeometry


def _camera_yaml():
    path = os.path.join(paths.SIMULATION_DIR, 'sentry_autoaim_sim', 'config', 'camera.yaml')
    with open(path, encoding='utf-8') as handle:
        return yaml.safe_load(handle)


def _find(data, key):
    if isinstance(data, dict):
        if key in data:
            return data[key]
        for value in data.values():
            found = _find(value, key)
            if found is not None:
                return found
    return None


MAX_RANGE = float(_find(_camera_yaml(), 'max_range_m'))
BOXES = [b for b in field_geometry.structural_boxes() if b.name != 'floor']


def blocked_by(p, q):
    """Names of the arena boxes the segment p -> q passes through."""
    hits = []
    for b in BOXES:
        lo = [b.pos[i] - b.size[i] / 2 for i in range(3)]
        hi = [b.pos[i] + b.size[i] / 2 for i in range(3)]
        t0, t1, inside = 0.0, 1.0, True
        for i in range(3):
            d = q[i] - p[i]
            if abs(d) < 1e-12:
                if not lo[i] <= p[i] <= hi[i]:
                    inside = False
                    break
                continue
            a, c = sorted(((lo[i] - p[i]) / d, (hi[i] - p[i]) / d))
            t0, t1 = max(t0, a), min(t1, c)
            if t0 > t1:
                inside = False
                break
        if inside:
            hits.append(b.name)
    return hits


def sight(loaded, lateral=0.0):
    """(blocking boxes, distance) from the Sentry camera to the plate facing it,
    with the opponent moved `lateral` metres across the line of sight (a strafe)."""
    sentry, target = gazebo.sentry(loaded), gazebo.opponent(loaded)
    s = sentry['spawn']
    cam = (s['x'] + CAMERA_AHEAD * math.cos(s['yaw']), s['y'] + CAMERA_AHEAD * math.sin(s['yaw']))
    tx, ty = target['spawn']['x'], target['spawn']['y']
    dx, dy = tx - cam[0], ty - cam[1]
    norm = math.hypot(dx, dy)
    tx, ty = tx - dy / norm * lateral, ty + dx / norm * lateral
    dx, dy = tx - cam[0], ty - cam[1]
    distance = math.hypot(dx, dy)
    plate = (tx - PLATE_RADIUS * dx / distance, ty - PLATE_RADIUS * dy / distance, PLATE_Z)
    return blocked_by((cam[0], cam[1], CAMERA_Z), plate), distance


def load(name):
    return scenario.load(os.path.join(paths.SCENARIOS_DIR, name + '.yaml'))


class Presets(unittest.TestCase):
    def test_every_preset_exists_validates_and_runs(self):
        for name in PRESETS:
            with self.subTest(name):
                loaded = load(name)
                self.assertEqual(gazebo.capability_errors(loaded), [])
                self.assertNotEqual(loaded['title'], loaded['name'], 'needs a human-readable title')
                self.assertGreater(len(loaded['description']), 30)
                self.assertTrue(gazebo.combined(loaded))
                for key in ('duration_s', 'target_visibility'):
                    self.assertIn(key, loaded['run'])

    def test_every_scenario_file_is_content_only(self):
        for name in os.listdir(paths.SCENARIOS_DIR):
            if name.endswith('.yaml') and name != 'worlds.yaml':
                with open(os.path.join(paths.SCENARIOS_DIR, name), encoding='utf-8') as handle:
                    data = yaml.safe_load(handle)
                with self.subTest(name):
                    self.assertIn('title', data)
                    self.assertIn('description', data)
                    self.assertIn(data.get('category'), ('practice', 'test'))
                    # How a run is watched is chosen at Start, never in the file.
                    self.assertNotIn('display', data)
                    self.assertNotIn('operator', data)
                    self.assertNotIn('headless', name)
                    for word in ('Gazebo', 'RViz', 'window', 'no UI', 'headless'):
                        self.assertNotIn(word, data['title'])

    def test_an_old_display_key_is_explained(self):
        import tempfile
        with open(os.path.join(paths.SCENARIOS_DIR, 'sentry_solo.yaml'), encoding='utf-8') as handle:
            data = yaml.safe_load(handle)
        data['display'] = 'headless'
        with tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False) as handle:
            yaml.safe_dump(data, handle)
        try:
            with self.assertRaises(scenario.ScenarioError) as caught:
                scenario.load(handle.name)
        finally:
            os.unlink(handle.name)
        self.assertIn('./arc up --headless', caught.exception.problems[0])

    def test_targets_declared_visible_are_in_sight_and_in_range(self):
        for name in PRESETS:
            loaded = load(name)
            if loaded['run']['target_visibility'] != 'always':
                continue
            with self.subTest(name):
                boxes, distance = sight(loaded)
                self.assertEqual(boxes, [], f'{name}: the arena blocks the view')
                self.assertLess(distance, MAX_RANGE)

    def test_the_occluded_target_is_hidden(self):
        boxes, distance = sight(load('occluded_target'))
        self.assertTrue(boxes)
        self.assertLess(distance, MAX_RANGE, 'hidden by the barrier, not by range')

    def test_lost_and_reacquire_both_hides_and_shows_the_target(self):
        loaded = load('target_lost_reacquire')
        amplitude = gazebo.opponent(loaded)['motion']['amplitude']
        samples = [sight(loaded, amplitude * math.sin(k * math.pi / 20)) for k in range(40)]
        visible = sum(1 for boxes, distance in samples if not boxes and distance < MAX_RANGE)
        self.assertGreater(visible, 0, 'never visible')
        self.assertLess(visible, len(samples), 'never hidden')

    def test_close_and_long_range_are_what_they_say(self):
        self.assertLess(sight(load('close_range_duel'))[1], 1.5)
        self.assertGreater(sight(load('long_range_duel'))[1], 4.0)

    def test_the_red_start_cannot_see_the_capture_point(self):
        """Why long_range_duel does not use the red start (documented in the file)."""
        loaded = load('sentry_vs_opponent')
        start = scenario.worlds()['arc_2026_3v3']['spawns']['red_start']
        gazebo.sentry(loaded)['spawn'].update(start)
        self.assertTrue(sight(loaded)[0])

    def test_sensor_dropout_degrades_only_the_ideal_detector(self):
        loaded = load('sensor_dropout')
        perception = gazebo.sentry(loaded)['perception']
        self.assertEqual((perception['dropout'], perception['latency_s']), (0.3, 0.05))
        args = gazebo.launch_args(loaded)
        self.assertIn('dropout:=0.3', args)
        self.assertIn('latency_s:=0.05', args)
        self.assertEqual(gazebo.sentry(loaded)['stack']['detector'], 'ground_truth')

    def test_visibility_shapes_gates_and_checks(self):
        gates = {n: [g[0] for g in gazebo.gates(load(n))] for n in
                 ('opponent_spin', 'target_lost_reacquire', 'occluded_target')}
        self.assertIn('detections', gates['opponent_spin'])
        self.assertIn('detections', gates['target_lost_reacquire'])
        self.assertNotIn('detections', gates['occluded_target'])
        self.assertNotIn('aim_solution', gates['occluded_target'])
        occluded = dict(gazebo.check_commands(load('occluded_target'), ['docker'], '/r'))
        self.assertIn('--expect-none', occluded['gt_detections'][-1])
        self.assertNotIn('robot_target', occluded)
        skipped = dict(gazebo.skipped_checks(load('target_lost_reacquire')))
        self.assertEqual(set(skipped), {'robot_target', 'gt_detections'})
        self.assertEqual(gazebo.skipped_checks(load('opponent_spin')), [])


if __name__ == '__main__':
    unittest.main()
