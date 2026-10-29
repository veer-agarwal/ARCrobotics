"""The ArcSim fault model (simulation/arc_hardware/faults.py): off by default,
each setting does what it says, decisions are repeatable."""
import os
import sys
import unittest

from arc_sim import paths

sys.path.insert(0, os.path.join(paths.SIMULATION_DIR, 'arc_hardware'))
from faults import Channel  # noqa: E402


class Faults(unittest.TestCase):
    def test_off_by_default_passes_everything_on_time(self):
        channel = Channel('lidar')
        self.assertFalse(channel.active)
        self.assertEqual([channel.admit(t) for t in (1.0, 2.0)], [1.0, 2.0])
        self.assertFalse(channel.frozen(100.0))
        self.assertEqual(channel.position_noise(), 0.0)

    def test_dropout_rate_and_repeatability(self):
        a, b = Channel('lidar', {'dropout': 0.3}, seed=7), Channel('lidar', {'dropout': 0.3}, seed=7)
        da = [a.admit(i * 0.1) is None for i in range(2000)]
        self.assertEqual(da, [b.admit(i * 0.1) is None for i in range(2000)])
        self.assertAlmostEqual(sum(da) / len(da), 0.3, delta=0.04)
        self.assertEqual(Channel('lidar', {'dropout': 1.0}).admit(0.0), None)

    def test_latency_and_freeze(self):
        channel = Channel('imu', {'latency_s': 0.15, 'freeze_after_s': 5.0})
        self.assertAlmostEqual(channel.admit(10.0), 10.15)
        self.assertFalse(channel.frozen(14.9))
        self.assertTrue(channel.frozen(15.0))

    def test_noise_is_gaussian_with_the_given_size(self):
        channel = Channel('odometry', {'noise_m': 0.1}, seed=1)
        samples = [channel.position_noise() for _ in range(5000)]
        mean = sum(samples) / len(samples)
        std = (sum((s - mean) ** 2 for s in samples) / len(samples)) ** 0.5
        self.assertAlmostEqual(mean, 0.0, delta=0.01)
        self.assertAlmostEqual(std, 0.1, delta=0.01)

    def test_bad_settings_are_refused(self):
        for settings in ({'dropout': 1.5}, {'latency_s': -1}, {'loudness': 3}):
            with self.assertRaises(ValueError):
                Channel('lidar', settings)


if __name__ == '__main__':
    unittest.main()
