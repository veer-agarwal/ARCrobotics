"""Run summaries from a run folder (arc_sim.runsummary)."""
import json
import os
import shutil
import tempfile
import unittest

from arc_sim import paths, runsummary

HEADER = ('t,t_target,command_yaw_deg,command_pitch_deg,plate_x,plate_y,plate_z,'
          'aim_error_deg,error_yaw_deg,error_pitch_deg,hit\n')


class LockTime(unittest.TestCase):
    def test_matches_aim_metrics_definition(self):
        # Under 1.0 deg for at least 0.3 s, from the start of that stretch.
        rows = [(0.0, 5, False), (0.1, 0.5, True), (0.2, 2.0, False), (0.3, 0.4, True),
                (0.4, 0.3, True), (0.5, 0.2, True), (0.6, 0.1, True), (0.7, 0.1, True)]
        self.assertEqual(runsummary.lock_time(rows), 0.3)
        self.assertIsNone(runsummary.lock_time(rows[:5]))
        self.assertIsNone(runsummary.lock_time([]))

    def test_aim_metrics_constants_are_the_nodes_defaults(self):
        path = os.path.join(paths.SIMULATION_DIR, 'sentry_autoaim_sim', 'scripts', 'aim_metrics.py')
        with open(path, encoding='utf-8') as handle:
            text = handle.read()
        self.assertIn(f"'lock_threshold_deg': {runsummary.LOCK_THRESHOLD_DEG}", text)
        self.assertIn(f"'lock_hold_s': {runsummary.LOCK_HOLD_S}", text)


class Summary(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp()
        self.run = os.path.join(self.tmp, '20261020-120000-opponent_spin')
        os.makedirs(os.path.join(self.run, 'autoaim'))
        with open(os.path.join(self.run, 'run.json'), 'w') as handle:
            json.dump({'state': 'stopped', 'started_at': 100.0, 'stopped_at': 160.0,
                       'events': {'clock': 3.0}, 'recordings': [{'name': 'rec-1', 'path': 'bags/rec-1'}],
                       'scenario': '/x/opponent_spin.yaml'}, handle)
        with open(os.path.join(self.run, 'scenario.resolved.yaml'), 'w') as handle:
            handle.write('name: opponent_spin\ntitle: Opponent spinning (6 rad/s)\n')
        with open(os.path.join(self.run, 'autoaim', 'run_1.csv'), 'w') as handle:
            handle.write(HEADER + ''.join(f'{t / 100:.2f},0,0,0,0,0,0,{0.2 if t > 10 else 3.0},0,0,'
                                          f'{t > 10}\n' for t in range(101)))
        with open(os.path.join(self.run, 'backend.log'), 'w') as handle:
            handle.write('[a] [INFO] [150.0] [armor_tracker_node]: Tracker timing mean over 300 '
                         'frames: fps=99.0 x\n[b] [INFO] [151.0] [gt_armor_detector]: plates visible: [1, 2]\n')
        runsummary.add_bookmark(self.run, 'lost lock', 0.5)

    def tearDown(self):
        shutil.rmtree(self.tmp)

    def test_summary(self):
        s = runsummary.summarize(self.run)
        self.assertEqual((s['scenario'], s['title'], s['state']),
                         ('opponent_spin', 'Opponent spinning (6 rad/s)', 'stopped'))
        self.assertEqual(s['wall_duration_s'], 60.0)
        self.assertEqual(s['aim']['solutions'], 101)
        self.assertAlmostEqual(s['aim']['hit_rate'], 90 / 101)
        self.assertAlmostEqual(s['aim']['time_to_lock_s'], 0.11)
        self.assertAlmostEqual(s['aim']['solutions_per_s'], 100.0)
        self.assertEqual(s['tracker_fps'], 99.0)
        self.assertEqual(s['visible_plates_last'], 2)
        self.assertEqual([b['text'] for b in s['bookmarks']], ['lost lock'])
        self.assertEqual(s['recordings'][0]['path'], 'bags/rec-1')
        self.assertIn('autoaim/run_1.csv', [a['path'] for a in s['artifacts']])

    def test_write_and_missing_sources(self):
        runsummary.write(self.run)
        with open(os.path.join(self.run, 'summary.json')) as handle:
            self.assertEqual(json.load(handle)['aim']['solutions'], 101)
        empty = os.path.join(self.tmp, 'empty')
        os.makedirs(empty)
        s = runsummary.summarize(empty)
        self.assertIsNone(s['aim'])
        self.assertIsNone(s['tracker_fps'])
        self.assertIsNone(s['visible_plates_last'])


if __name__ == '__main__':
    unittest.main()
