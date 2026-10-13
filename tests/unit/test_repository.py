"""The lock file and the committed assets. Text checks only; no USD library."""
import json
import os
import re
import subprocess
import sys
import unittest

from arc_isaac import paths, scene_constants


class SourcesLock(unittest.TestCase):
    def test_every_listed_source_exists(self):
        for name in paths.SOURCES:
            self.assertTrue(os.path.isfile(paths.source(name)), name)

    def test_lock_lists_exactly_the_sources(self):
        with open(paths.LOCK_FILE, encoding='utf-8') as handle:
            lock = json.load(handle)
        self.assertEqual(sorted(lock['files']), sorted(paths.SOURCES))
        self.assertRegex(lock['commit'], r'^[0-9a-f]{40}$')

    def test_committed_assets_are_current(self):
        result = subprocess.run(
            [sys.executable, os.path.join(paths.REPO_ROOT, 'scripts', 'check_sources.py')],
            capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stdout)


class Assets(unittest.TestCase):
    def _read(self, *parts):
        with open(paths.asset(*parts), encoding='utf-8') as handle:
            return handle.read()

    def test_assets_are_text_usd_in_metres_with_z_up(self):
        for parts in (('arena', 'arc_arena_2026.usda'),
                      ('arena', 'arc_arena_2026_red_half.usda'),
                      ('sentry', 'sentry.usda')):
            with self.subTest(asset=parts):
                text = self._read(*parts)
                self.assertTrue(text.startswith('#usda 1.0'))
                self.assertIn('metersPerUnit = 1', text)
                self.assertIn('upAxis = "Z"', text)

    def test_the_object_is_the_default_prim(self):
        # A '/World' wrapper inside an asset arrives double-nested when referenced.
        self.assertIn('defaultPrim = "arc_field"', self._read('arena', 'arc_arena_2026.usda'))
        self.assertIn('defaultPrim = "sentry"', self._read('sentry', 'sentry.usda'))

    def test_sentry_has_the_gazebo_joint_names(self):
        text = self._read('sentry', 'sentry.usda')
        joints = set(re.findall(r'def PhysicsRevoluteJoint "(\w+)"', text))
        self.assertEqual(joints, {f'{m}_{kind}_joint' for m in ('fl', 'fr', 'rl', 'rr')
                                  for kind in ('steer', 'wheel')} | {'pitch_joint'})

    def test_wheels_collide_as_spheres(self):
        text = self._read('sentry', 'sentry.usda')
        self.assertEqual(len(re.findall(r'def Xform "tyre_collider"', text)), 4)
        self.assertEqual(text.count('def Sphere "geom"'), 4)

    def test_arena_has_no_rigid_bodies(self):
        self.assertNotIn('PhysicsRigidBodyAPI', self._read('arena', 'arc_arena_2026.usda'))


class SceneConstants(unittest.TestCase):
    def test_start_poses_match_the_gazebo_launch(self):
        with open(os.path.join(paths.controls_root(), 'ros_ws', 'src', 'sentry_sim',
                               'launch', 'sim.launch.py'), encoding='utf-8') as handle:
            text = handle.read()
        self.assertIn("'red': (-5.25, 0.0, 0.0)", text)
        self.assertIn("'blue': (5.25, 0.0, math.pi)", text)
        self.assertEqual(scene_constants.START_POSES['red'], (-5.25, 0.0, 0.0))
        self.assertEqual(scene_constants.START_POSES['blue'][:2], (5.25, 0.0))


if __name__ == '__main__':
    unittest.main()
