"""Rigid-transform helpers shared by the Odin mount nodes."""

import math

import numpy as np


def normalized_quaternion(quaternion):
    """Return an XYZW quaternion with unit length."""
    result = np.asarray(quaternion, dtype=np.float64)
    if result.shape != (4,):
        raise ValueError("a quaternion must contain X, Y, Z, and W")
    length = np.linalg.norm(result)
    if length < 1.0e-12:
        raise ValueError("a quaternion must have nonzero length")
    return result / length


def quaternion_matrix(quaternion):
    """Convert an XYZW quaternion to a 3 by 3 rotation matrix."""
    x, y, z, w = normalized_quaternion(quaternion)
    return np.array(
        [
            [
                1.0 - 2.0 * (y * y + z * z),
                2.0 * (x * y - z * w),
                2.0 * (x * z + y * w),
            ],
            [
                2.0 * (x * y + z * w),
                1.0 - 2.0 * (x * x + z * z),
                2.0 * (y * z - x * w),
            ],
            [
                2.0 * (x * z - y * w),
                2.0 * (y * z + x * w),
                1.0 - 2.0 * (x * x + y * y),
            ],
        ],
        dtype=np.float64,
    )


def yaw_quaternion(yaw):
    """Return the XYZW quaternion for a rotation about positive Z."""
    half_yaw = yaw / 2.0
    return np.array(
        [0.0, 0.0, math.sin(half_yaw), math.cos(half_yaw)],
        dtype=np.float64,
    )


def compose_transform(
    parent_translation,
    parent_quaternion,
    child_translation,
    child_quaternion,
):
    """Compose parent-to-intermediate and intermediate-to-child transforms."""
    parent_translation = np.asarray(parent_translation, dtype=np.float64)
    child_translation = np.asarray(child_translation, dtype=np.float64)
    parent_rotation = quaternion_matrix(parent_quaternion)
    child_rotation = quaternion_matrix(child_quaternion)
    translation = parent_translation + parent_rotation @ child_translation
    rotation = parent_rotation @ child_rotation
    return translation, rotation


def transform_points(points, translation, quaternion):
    """Transform row-vector XYZ points into the target frame."""
    points = np.asarray(points, dtype=np.float64)
    translation = np.asarray(translation, dtype=np.float64)
    return points @ quaternion_matrix(quaternion).T + translation


def points_inside_box(points, lower, upper):
    """Select points inside one axis-aligned box."""
    points = np.asarray(points)
    lower = np.asarray(lower)
    upper = np.asarray(upper)
    return np.logical_and(points >= lower, points <= upper).all(axis=1)


def points_inside_boxes(points, lowers, uppers):
    """Select points inside any axis-aligned box."""
    points = np.asarray(points)
    lowers = np.asarray(lowers)
    uppers = np.asarray(uppers)
    if lowers.ndim == 1:
        lowers = lowers.reshape(1, -1)
    if uppers.ndim == 1:
        uppers = uppers.reshape(1, -1)
    return np.logical_and(
        points[:, None, :] >= lowers[None, :, :],
        points[:, None, :] <= uppers[None, :, :],
    ).all(axis=2).any(axis=1)


def valid_environment_points(
    points_lidar,
    points_body,
    minimum_range_squared,
    artifact_lower,
    artifact_upper,
    body_lower,
    body_upper,
):
    """Select finite observations outside the sensor and robot body."""
    points_lidar = np.asarray(points_lidar)
    points_body = np.asarray(points_body)
    finite = np.isfinite(points_lidar).all(axis=1)
    ranges_squared = np.einsum("ij,ij->i", points_lidar, points_lidar)
    far_enough = ranges_squared >= minimum_range_squared
    artifact = points_inside_boxes(points_lidar, artifact_lower, artifact_upper)
    body_return = points_inside_box(points_body, body_lower, body_upper)
    return finite & far_enough & ~artifact & ~body_return


def voxel_representative_indices(points, voxel_size):
    """Return one stable input index for each occupied cubic voxel."""
    points = np.asarray(points)
    if points.ndim != 2 or points.shape[1] != 3:
        raise ValueError("points must be an N by 3 array")
    if not math.isfinite(voxel_size) or voxel_size <= 0.0:
        raise ValueError("voxel_size must be finite and greater than zero")
    if len(points) == 0:
        return np.empty(0, dtype=np.int64)

    voxel_keys = np.floor(points / voxel_size).astype(np.int64)
    _, indices = np.unique(voxel_keys, axis=0, return_index=True)
    indices.sort()
    return indices


def planar_body_pose(
    odom_imu_translation,
    odom_imu_quaternion,
    imu_body_translation,
    imu_body_quaternion,
):
    """Return the body origin and its gravity-aligned yaw pose in odom."""
    translation, rotation = compose_transform(
        odom_imu_translation,
        odom_imu_quaternion,
        imu_body_translation,
        imu_body_quaternion,
    )
    yaw = math.atan2(rotation[1, 0], rotation[0, 0])
    return translation, yaw, yaw_quaternion(yaw)


def planar_twist(
    linear_imu,
    angular_imu,
    odom_imu_quaternion,
    imu_body_translation,
    body_yaw,
):
    """Move an IMU-origin twist to the level body origin and axes."""
    linear_imu = np.asarray(linear_imu, dtype=np.float64)
    angular_imu = np.asarray(angular_imu, dtype=np.float64)
    lever = np.asarray(imu_body_translation, dtype=np.float64)
    odom_imu_rotation = quaternion_matrix(odom_imu_quaternion)
    odom_body_rotation = quaternion_matrix(yaw_quaternion(body_yaw))

    linear_at_body_imu = linear_imu + np.cross(angular_imu, lever)
    linear_odom = odom_imu_rotation @ linear_at_body_imu
    angular_odom = odom_imu_rotation @ angular_imu
    linear_body = odom_body_rotation.T @ linear_odom
    angular_body = odom_body_rotation.T @ angular_odom

    linear_body[2] = 0.0
    angular_body[0] = 0.0
    angular_body[1] = 0.0
    return linear_body, angular_body
