"""Unit tests for the calibrated robot-frame math."""

import math
import unittest

import numpy as np

from mount_geometry import (
    planar_body_pose,
    planar_twist,
    quaternion_matrix,
    voxel_representative_indices,
)


class MountGeometryTest(unittest.TestCase):
    def test_current_mount_is_level_in_its_calibration_pose(self):
        base_to_imu_translation = np.array([0.1524, 0.0, 0.11544])
        base_to_imu_quaternion = np.array(
            [0.730084, 0.031323, -0.033541, 0.681814]
        )
        imu_to_base_translation = np.array([-0.141174, -0.128623, 0.008805])
        imu_to_base_quaternion = np.array(
            [-0.730084, -0.031323, 0.033541, 0.681814]
        )

        translation, yaw, quaternion = planar_body_pose(
            base_to_imu_translation,
            base_to_imu_quaternion,
            imu_to_base_translation,
            imu_to_base_quaternion,
        )

        # The stored calibration is rounded to six decimal places.
        np.testing.assert_allclose(translation, np.zeros(3), atol=5.0e-6)
        self.assertAlmostEqual(yaw, 0.0, places=5)
        np.testing.assert_allclose(quaternion, [0.0, 0.0, 0.0, 1.0], atol=2.0e-6)

    def test_planar_twist_rotates_rolled_imu_axes(self):
        roll_quaternion = [math.sin(math.pi / 4.0), 0.0, 0.0, math.cos(math.pi / 4.0)]
        linear, angular = planar_twist(
            [0.0, 0.0, 1.0],
            [0.0, 0.0, 0.0],
            roll_quaternion,
            [0.0, 0.0, 0.0],
            0.0,
        )

        np.testing.assert_allclose(linear, [0.0, -1.0, 0.0], atol=1.0e-12)
        np.testing.assert_allclose(angular, np.zeros(3), atol=1.0e-12)

    def test_quaternion_matrix_rejects_zero_quaternion(self):
        with self.assertRaises(ValueError):
            quaternion_matrix([0.0, 0.0, 0.0, 0.0])

    def test_voxel_representatives_keep_one_stable_point_per_voxel(self):
        points = np.array(
            [
                [0.01, 0.01, 0.01],
                [0.04, 0.04, 0.04],
                [0.06, 0.01, 0.01],
                [-0.01, 0.01, 0.01],
            ]
        )

        indices = voxel_representative_indices(points, 0.05)

        np.testing.assert_array_equal(indices, [0, 2, 3])

    def test_voxel_representatives_reject_invalid_size(self):
        with self.assertRaises(ValueError):
            voxel_representative_indices(np.empty((0, 3)), 0.0)


if __name__ == "__main__":
    unittest.main()
