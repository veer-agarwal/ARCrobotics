"""The Odin1 read from the Gazebo robot description, its place in the committed
assets, and the lidar ray grid. No Isaac Sim, no ROS."""
import math
import os
import re
import unittest

import yaml

from arc_isaac import params, paths, rotation
from arc_isaac.ros import contract
from arc_isaac.sensors import odin1_grid
from arc_isaac.sources import odin1_model


class Odin1Model(unittest.TestCase):
    def setUp(self):
        self.odin1 = odin1_model.load()

    def test_lidar_matches_the_gazebo_sensor(self):
        lidar = self.odin1['lidar']
        self.assertEqual(lidar['frame'], 'lidar')
        self.assertEqual((lidar['horizontal_samples'], lidar['vertical_samples']), (240, 180))
        self.assertEqual((lidar['min_range_m'], lidar['max_range_m']), (0.20, 30.0))
        self.assertEqual(lidar['rate_hz'], 15.0)
        self.assertEqual(lidar['range_noise_stddev_m'], 0.03)
        # imu -> lidar is identity until the factory extrinsic is in Git.
        self.assertEqual((lidar['xyz'], lidar['rpy']), ([0.0] * 3, [0.0] * 3))

    def test_imu_matches_the_gazebo_sensor(self):
        imu = self.odin1['imu']
        self.assertEqual(imu['frame'], 'imu')
        self.assertEqual(imu['rate_hz'], 200.0)
        self.assertEqual((imu['gyro_noise_stddev'], imu['gyro_bias_stddev']), (2e-4, 1e-3))
        self.assertEqual((imu['accel_noise_stddev'], imu['accel_bias_stddev']), (7e-3, 2e-2))

    def test_body(self):
        body = self.odin1['body']
        self.assertEqual(self.odin1['link'], 'odin1_link')
        self.assertEqual(body['size'], [0.100, 0.062, 0.043])
        self.assertEqual(body['mass'], 0.28)

    def test_contract_constants_agree(self):
        lidar = self.odin1['lidar']
        for key, value in contract.ODIN1.items():
            with self.subTest(key=key):
                self.assertEqual(lidar[key], value)
        rates = contract.by_name()
        self.assertEqual(rates['/odin1/cloud_raw'].rate_hz, lidar['rate_hz'])
        self.assertEqual(rates['/odin1/imu'].rate_hz, self.odin1['imu']['rate_hz'])
        self.assertEqual(rates['/odin1/cloud_raw'].frame, lidar['frame'])
        self.assertEqual(rates['/odin1/imu'].frame, self.odin1['imu']['frame'])

    def test_mount_is_the_deployment_calibration(self):
        # Same check as test_odin1_mount.py in controls_odin1_nav, against what
        # the Isaac builder uses.
        with open(paths.source('deployment'), encoding='utf-8') as handle:
            body_to_imu = yaml.safe_load(handle)['odin1']['body_to_imu']
        mount = self.odin1['mount']
        self.assertEqual(mount['parent'], 'turret_link')
        for got, want in zip(mount['xyz'], body_to_imu['translation_m']):
            self.assertAlmostEqual(got, want, delta=1e-3)
        x, y, z, w = body_to_imu['quaternion_xyzw']
        got = rotation.rpy_to_quat(*mount['rpy'])
        # q and -q are the same rotation.
        dot = abs(sum(a * b for a, b in zip(got, (w, x, y, z))))
        self.assertGreater(dot, math.cos(1e-3 / 2))


class Odin1Asset(unittest.TestCase):
    """Text checks on the committed USD; no USD library."""

    def setUp(self):
        with open(paths.asset('sentry', 'sentry.usda'), encoding='utf-8') as handle:
            self.text = handle.read()
        self.odin1 = params.load()['odin1']

    def _block(self, header):
        start = self.text.index(header)
        return self.text[start:self.text.index('\n    }\n', start)]

    def test_odin1_link_is_a_rigid_body_with_the_urdf_mass(self):
        block = self._block('def Xform "odin1_link"')
        self.assertIn('PhysicsRigidBodyAPI', block)
        self.assertIn('float physics:mass = 0.28', block)
        self.assertIn('def Cube "geom"', block)

    def test_lidar_and_imu_are_frames_not_bodies(self):
        block = self._block('def Xform "odin1_link"')
        for frame in ('lidar', 'imu'):
            self.assertIn(f'def Xform "{frame}"', block)
        self.assertEqual(block.count('PhysicsRigidBodyAPI'), 1)

    def test_mount_joint_carries_position_and_rotation(self):
        block = self._block('def PhysicsFixedJoint "turret_link_to_odin1"')
        self.assertIn('</sentry/turret_link>', block)
        self.assertIn('</sentry/odin1_link>', block)
        pos = re.search(r'localPos0 = \(([^)]*)\)', block).group(1)
        self.assertEqual([float(v) for v in pos.split(',')], self.odin1['mount']['xyz'])
        rot = re.search(r'localRot0 = \(([^)]*)\)', block).group(1)
        want = rotation.rpy_to_quat(*self.odin1['mount']['rpy'])
        for got, expected in zip((float(v) for v in rot.split(',')), want):
            self.assertAlmostEqual(got, expected, places=6)

    def test_adapter_bracket_collides(self):
        block = self._block('def Xform "turret_link"')
        start = block.index('def Xform "odin1_adapter"')
        self.assertIn('PhysicsCollisionAPI', block[start:])

    def test_runtime_params_hold_the_sensor(self):
        self.assertEqual(self.odin1, odin1_model.load())


class Odin1Grid(unittest.TestCase):
    def setUp(self):
        self.lidar = params.load()['odin1']['lidar']

    def test_counts_and_edges(self):
        azimuths, elevations = odin1_grid.ray_angles(self.lidar)
        self.assertEqual((len(azimuths), len(elevations)), (240, 180))
        self.assertAlmostEqual(azimuths[0], -math.radians(60))
        self.assertAlmostEqual(azimuths[-1], math.radians(60))
        self.assertAlmostEqual(elevations[0], -math.radians(45))
        self.assertAlmostEqual(elevations[-1], math.radians(45))

    def test_step_is_gazebos_not_the_nominal_resolution(self):
        azimuths, _ = odin1_grid.ray_angles(self.lidar)
        self.assertAlmostEqual(math.degrees(azimuths[1] - azimuths[0]), 120 / 239)

    def test_directions_fit_the_contract_cloud(self):
        rays = odin1_grid.ray_directions(self.lidar)
        self.assertEqual(len(rays), contract.ODIN1['horizontal_samples']
                         * contract.ODIN1['vertical_samples'])
        for ray in (rays[0], rays[len(rays) // 2], rays[-1]):
            self.assertAlmostEqual(math.hypot(*ray), 1.0)
        # 120 x 90 degrees never leaves the forward half-space. With even
        # sample counts no ray is exactly forward; the nearest are 0.25 deg off.
        self.assertTrue(all(ray[0] > 0.0 for ray in rays))

    def test_runtime_module_reads_no_sibling(self):
        with open(os.path.join(paths.REPO_ROOT, 'arc_isaac', 'sensors', 'odin1_grid.py'),
                  encoding='utf-8') as handle:
            text = handle.read()
        self.assertNotIn('paths', text)


if __name__ == '__main__':
    unittest.main()
