"""The camera read from the Gazebo robot description, and the committed
runtime parameters built from it."""
import json
import math
import os
import subprocess
import sys
import unittest

from arc_isaac import params, paths
from arc_isaac.assets import build_params
from arc_isaac.sources import camera_model


class CameraModel(unittest.TestCase):
    def setUp(self):
        self.camera = camera_model.load()

    def test_matches_the_gazebo_camera_sensor(self):
        self.assertEqual((self.camera['width'], self.camera['height']), (640, 480))
        self.assertEqual(self.camera['hfov_rad'], 1.2)
        self.assertEqual(self.camera['rate_hz'], 30.0)
        self.assertEqual(self.camera['mount_xyz'], [0.05, 0.0, 0.06])

    def test_pinhole_intrinsics(self):
        # fx = width / (2 tan(hfov / 2)), square pixels, centred principal point.
        self.assertAlmostEqual(self.camera['fx'], 320.0 / math.tan(0.6))
        self.assertAlmostEqual(self.camera['fx'], 467.7, places=1)
        self.assertEqual(self.camera['fy'], self.camera['fx'])
        self.assertEqual((self.camera['cx'], self.camera['cy']), (320.0, 240.0))

    def test_is_not_the_auto_aim_solver_camera(self):
        # sentry_autoaim_sim/config/camera.yaml is 79.2 degrees, fx 386.8. The
        # robot description keeps the two apart on purpose.
        self.assertAlmostEqual(math.degrees(self.camera['hfov_rad']), 68.75, places=1)
        self.assertGreater(abs(self.camera['fx'] - 386.8), 50.0)


class CommittedParams(unittest.TestCase):
    def test_committed_file_equals_a_fresh_build(self):
        with open(paths.asset(*params.PARAMS_FILE), encoding='utf-8') as handle:
            committed = json.load(handle)
        fresh = json.loads(json.dumps(build_params.build()))
        self.assertEqual(committed, fresh)

    def test_holds_what_a_run_needs(self):
        config = params.load()
        self.assertEqual(config['dims']['wheel_radius'], 0.065)
        self.assertEqual(config['derived']['module_positions']['fl'], [0.18, 0.18])
        self.assertAlmostEqual(config['derived']['pitch_upper'], math.radians(28))
        self.assertEqual(config['camera']['hfov_rad'], 1.2)

    def test_loads_with_no_controls_checkout(self):
        # A run must not need the sibling repository.
        code = ("from arc_isaac import params; c = params.load(); "
                "print(c['camera']['width'], c['dims']['wheel_x'])")
        env = dict(os.environ, ARC_CONTROLS_ROOT='/nonexistent')
        result = subprocess.run([sys.executable, '-c', code], cwd=paths.REPO_ROOT,
                                env=env, capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(result.stdout.split(), ['640', '0.18'])


class RuntimeModulesDoNotReadTheSibling(unittest.TestCase):
    def test_scene_and_entry_point_have_no_source_reads(self):
        for rel in ('arc_isaac/scene.py', 'arc_isaac/params.py'):
            with open(os.path.join(paths.REPO_ROOT, rel), encoding='utf-8') as handle:
                text = handle.read()
            self.assertNotIn('paths.source(', text, rel)
            self.assertNotIn('controls_root(', text, rel)


if __name__ == '__main__':
    unittest.main()
