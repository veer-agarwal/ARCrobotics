"""Unit tests for the mapping self-return filter."""

import unittest

import numpy as np

from mount_geometry import valid_environment_points


class MappingCloudFilterTest(unittest.TestCase):
    def test_keeps_floor_and_obstacle_rays_outside_robot(self):
        points_lidar = np.array(
            [
                [1.0, 0.0, 0.0],
                [1.0, 0.0, 0.5],
                [0.08, 0.19, 0.0],
            ]
        )
        points_body = np.array(
            [
                [1.0, 0.0, 0.0],
                [1.0, 0.0, 0.5],
                [1.0, 1.0, 1.0],
            ]
        )

        valid = valid_environment_points(
            points_lidar,
            points_body,
            0.04,
            np.array([[0.03, 0.12, -0.21], [0.05, 0.15, 0.04]]),
            np.array([[0.12, 0.25, -0.04], [0.11, 0.21, 0.12]]),
            np.array([-0.1724, -0.1724, -0.02]),
            np.array([0.1724, 0.1724, 0.50]),
        )

        np.testing.assert_array_equal(valid, [True, True, True])

    def test_removes_invalid_near_artifact_and_body_returns(self):
        points_lidar = np.array(
            [
                [np.nan, 0.0, 0.0],
                [0.01, 0.0, 0.0],
                [0.15, 0.0, 0.0],
                [0.06, 0.16, -0.10],
                [0.108, 0.233, -0.160],
                [0.08, 0.17, 0.08],
                [0.50, 0.00, 0.10],
            ]
        )
        points_body = np.array(
            [
                [1.0, 1.0, 1.0],
                [1.0, 1.0, 1.0],
                [1.0, 1.0, 1.0],
                [1.0, 1.0, 1.0],
                [1.0, 1.0, 1.0],
                [1.0, 1.0, 1.0],
                [0.0, 0.0, 0.10],
            ]
        )

        valid = valid_environment_points(
            points_lidar,
            points_body,
            0.04,
            np.array([[0.03, 0.12, -0.21], [0.05, 0.15, 0.04]]),
            np.array([[0.12, 0.25, -0.04], [0.11, 0.21, 0.12]]),
            np.array([-0.1724, -0.1724, -0.02]),
            np.array([0.1724, 0.1724, 0.50]),
        )

        np.testing.assert_array_equal(
            valid, [False, False, False, False, False, False, False]
        )


if __name__ == "__main__":
    unittest.main()
