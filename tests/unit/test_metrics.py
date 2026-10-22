"""Dashboard metrics read on the host from a run's files (arc_sim.metrics)."""
import os
import tempfile
import unittest

from arc_sim import metrics

HEADER = ('t,t_target,command_yaw_deg,command_pitch_deg,plate_x,plate_y,plate_z,'
          'aim_error_deg,error_yaw_deg,error_pitch_deg,hit\n')

# Lines as the nodes print them, from a real sentry_vs_opponent run (2026-10-20).
LOG = '''\
[aim_truth_eval.py-18] [INFO] [1792514983.061789050] [aim_truth_eval]: truth eval samples=324, angle_deg_mean=0.01528, angle_deg_rms=0.02317, angle_deg_max=0.07878, miss_m_mean=0.0004723, miss_m_p95=0.001983, range_error_m_mean=-1.5e-05, hit_pct=100.0
[armor_tracker_node-13] [INFO] [1792515051.912382340] [armor_tracker_node]: Tracker timing mean over 300 frames: fps=99.3 tracking=0.06ms publish=0.04ms
[armor_processor_node-14] [INFO] [1792515052.822508437] [armor_processor_node]: TRACK_STATE mode=direct_plate target=1 track_id=1 coast=0 center=(0.000,0.352,1.990) velocity=(0.000,-0.000,-0.000) phase=0.000 omega=-0.000 accepted=7001 rejected=0
[gt_armor_detector.py-11] [INFO] [1792514657.652657077] [gt_armor_detector]: plates visible: [0, 3]
[aim_truth_eval.py-18] [INFO] [1792515053.143621061] [aim_truth_eval]: truth eval samples=7304, angle_deg_mean=0.00783, angle_deg_rms=0.008795, angle_deg_max=0.07878, miss_m_mean=0.0002418, miss_m_p95=0.0002311, range_error_m_mean=-1.5e-05, hit_pct=100.0
some unrelated line [aim_truth_eval]: truth eval garbled
'''


class Metrics(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp()

    def write(self, name, text, mode='w'):
        path = os.path.join(self.tmp, name)
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, mode, encoding='utf-8') as handle:
            handle.write(text)
        return path

    def test_latest_summary_of_each_node(self):
        path = self.write('backend.log', LOG)
        out = metrics.log_summary(path, now=1792515063.0)
        self.assertEqual(out['truth_eval']['samples'], 7304)          # the latest, not the first
        self.assertAlmostEqual(out['truth_eval']['angle_deg_rms'], 0.008795)
        self.assertAlmostEqual(out['truth_eval']['age_s'], 9.9, places=1)
        self.assertEqual(out['tracker'], {'frames': 300, 'fps': 99.3, 'age_s': 11.1})
        self.assertEqual(out['processor']['mode'], 'direct_plate')
        self.assertEqual(out['processor']['center'], [0.0, 0.352, 1.99])
        self.assertEqual(out['detector']['state'], 'plates visible: [0, 3]')

    def test_missing_or_unrelated_logs_give_nothing(self):
        self.assertEqual(metrics.log_summary(os.path.join(self.tmp, 'none.log')), {})
        self.assertEqual(metrics.log_summary(self.write('x.log', 'hello\nworld\n')), {})

    def test_aim_csv_is_read_incrementally_and_windowed(self):
        path = self.write('autoaim/run_1.csv', HEADER)
        reader = metrics.AimCsv(path)
        reader.update()
        self.assertEqual(reader.summary(), {'rows': 0, 'window_s': 10.0, 'samples': 0,
                                            'reset_at_sim_s': None})
        rows = ''.join(f'{t / 10:.2f},0,0,0,0,0,0,{0.5 if t < 50 else 0.01},0,0,'
                       f'{"True" if t % 2 else "False"}\n' for t in range(200))
        self.write('autoaim/run_1.csv', rows[:-7], 'a')               # a half-written last row
        reader.update()
        self.assertEqual(reader.total, 199)
        self.write('autoaim/run_1.csv', rows[-7:], 'a')
        reader.update()
        s = reader.summary()
        self.assertEqual(s['rows'], 200)
        self.assertAlmostEqual(s['sim_time_s'], 19.9)
        # Only the last 10 s of simulation time: rows from t = 9.9 s on, all 0.01 deg.
        self.assertEqual(s['samples'], 101)
        self.assertAlmostEqual(s['aim_error_mean_deg'], 0.01)
        self.assertAlmostEqual(s['hit_rate'], 0.5, places=1)
        self.assertAlmostEqual(s['solutions_per_s'], 10.0)

    def test_reset_metrics_counts_from_the_reset(self):
        path = self.write('autoaim/run_1.csv', HEADER + ''.join(
            f'{t / 10:.2f},0,0,0,0,0,0,0.5,0,0,False\n' for t in range(50)))
        reader = metrics.AimCsv(path)
        reader.update()
        reader.reset()
        self.assertEqual(reader.summary()['samples'], 0)
        self.assertEqual(reader.summary()['rows'], 0)
        self.assertAlmostEqual(reader.summary()['reset_at_sim_s'], 4.9)
        self.write('autoaim/run_1.csv', ''.join(
            f'{5 + t / 10:.2f},0,0,0,0,0,0,0.01,0,0,True\n' for t in range(10)), 'a')
        s = reader.summary() if reader.update() is None else None
        self.assertEqual((s['rows'], s['samples'], s['hit_rate']), (10, 10, 1.0))
        self.assertAlmostEqual(s['aim_error_mean_deg'], 0.01)

    def test_run_metrics_finds_the_runs_files(self):
        self.write('autoaim/run_2.csv', HEADER + '1.0,0,0,0,0,0,0,0.2,0,0,True\n')
        self.write('backend.log', LOG)
        out = metrics.RunMetrics().read(self.tmp)
        self.assertEqual(out['aim']['rows'], 1)
        self.assertIn('tracker', out)
        self.assertEqual(metrics.RunMetrics().read(None), {})


if __name__ == '__main__':
    unittest.main()
