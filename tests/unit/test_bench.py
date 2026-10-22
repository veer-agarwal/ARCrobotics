"""Benchmark scaffolding: scenarios, configs, and parsing the existing checker."""
import importlib.util
import os
import subprocess
import tempfile
import unittest

import yaml

from arc_sim import paths, scenario
from arc_sim.backends import gazebo

BENCH = os.path.join(paths.REPO_ROOT, 'bench')


def _load_run():
    spec = importlib.util.spec_from_file_location('bench_run', os.path.join(BENCH, 'run.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _report(ok, name, detail):
    # smoke_check.py's own print format, copied from its report() so the parser
    # is tested against what it really prints.
    return f"{'PASS' if ok else 'FAIL'}  {name:<36} {detail}"


class Scenarios(unittest.TestCase):
    def test_configs_point_at_valid_runnable_scenarios(self):
        with open(os.path.join(BENCH, 'configs.yaml'), encoding='utf-8') as handle:
            configs = yaml.safe_load(handle)['configs']
        self.assertEqual(sorted(configs), list('ABCDEF'))
        for name, entry in configs.items():
            path = entry['scenario']['gazebo']
            if path is None:
                self.assertIn('blocked_by', entry, name)
                continue
            loaded = scenario.load(os.path.join(paths.REPO_ROOT, path))
            self.assertEqual(gazebo.capability_errors(loaded), [], name)
            self.assertNotIn('display', loaded, name)        # headless is how bench runs them
        with open(os.path.join(BENCH, 'run.py'), encoding='utf-8') as handle:
            self.assertIn("'--detach', '--headless'", handle.read())

    def test_sensor_ladder(self):
        expect = {'a': (False, False), 'b': (True, False), 'c': (False, True), 'd': (True, True)}
        for c, (lidar, camera) in expect.items():
            s = scenario.load(os.path.join(BENCH, 'scenarios', f'bench_{c}.yaml'))['robots'][0]
            self.assertEqual((s['sensors']['odin1_lidar'], s['sensors']['operator_camera']),
                             (lidar, camera), c)


class Parsing(unittest.TestCase):
    def setUp(self):
        self.run = _load_run()

    def test_smoke_output(self):
        text = '\n'.join([
            _report(True, '/clock', 'sim time 12.34 s'),
            _report(True, 'real-time factor',
                    f'{0.93:.2f} (minimum {0.0:.2f}; {55.8:.1f} sim s in {60.0:.1f} wall s)'),
            _report(True, '/odin1/cloud_raw', f'{14.9:.1f} Hz sim time (expected 15 +/- 15%)'),
            _report(False, '/odin1/imu', f'{150.2:.1f} Hz sim time (expected 200 +/- 15%)'),
            _report(True, 'tf odom -> base_footprint', 'present'),
            'SMOKE TEST FAILED: 4 passed, 1 failed',
        ])
        parsed = self.run.parse_smoke(text)
        self.assertEqual(parsed['rtf'], 0.93)
        self.assertEqual(parsed['rtf_window'], {'sim_s': 55.8, 'wall_s': 60.0})
        self.assertEqual(parsed['rates_hz'], {'/odin1/cloud_raw': 14.9, '/odin1/imu': 150.2})
        self.assertFalse(parsed['smoke_passed'])

    def test_samples(self):
        with tempfile.NamedTemporaryFile('w', suffix='.csv', delete=False) as handle:
            handle.write('t,cpu_pct,ram_used_mb,ram_total_mb,gpu_pct,gpu_mem_mb,power_mw,'
                         'temp_c,container_cpu,container_mem,raw\n'
                         '1,10,1000,8000,40,,9000,50,,,\n'
                         '2,30,1200,8000,60,,11000,55,,,\n')
        try:
            s = self.run.parse_samples(handle.name)
        finally:
            os.unlink(handle.name)
        self.assertEqual((s['cpu_pct_mean'], s['cpu_pct_max'], s['ram_used_mb_max']),
                         (20.0, 30.0, 1200.0))
        self.assertEqual((s['gpu_pct_mean'], s['power_mw_mean'], s['temp_c_max']),
                         (50.0, 10000.0, 55.0))
        self.assertIsNone(s['gpu_mem_mb_max'])

    def test_smoke_command_measures_every_enabled_sensor(self):
        loaded = scenario.load(os.path.join(BENCH, 'scenarios', 'bench_d.yaml'))
        argv = self.run.smoke_command(gazebo, loaded, 600)
        self.assertEqual(argv[:3], ['docker', 'exec', gazebo.CONTAINER])
        import shlex
        tail = shlex.split(argv[-1])
        self.assertEqual(tail[:4], ['ros2', 'run', 'sentry_sim', 'smoke_check.py'])
        tail = tail[4:]
        self.assertEqual(tail[:6], ['--duration', '600', '--warmup', '5', '--min-rtf', '0'])
        for rate in ('/odin1/cloud_raw=15', '/odin1/imu=200', '/camera/image=30',
                     '/robot/odometry=50', '/joint_states=100'):
            self.assertIn(rate, tail)


class Scripts(unittest.TestCase):
    def test_shell_scripts_parse(self):
        for path in [os.path.join(paths.REPO_ROOT, 'arc'), os.path.join(BENCH, 'collect.sh')] + [
                os.path.join(BENCH, 'installability', f) for f in
                os.listdir(os.path.join(BENCH, 'installability'))]:
            with self.subTest(path):
                self.assertEqual(subprocess.run(['bash', '-n', path]).returncode, 0)


if __name__ == '__main__':
    unittest.main()
