#!/usr/bin/env python3
"""Remove invalid and robot-body returns before OctoMap integration."""

import time

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformException, TransformListener

from mount_geometry import (
    transform_points,
    valid_environment_points,
    voxel_representative_indices,
)


XYZ_FIELDS = [
    PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
    PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
    PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
]


class MappingCloudFilter(Node):
    """Preserve environmental rays while removing self returns."""

    def __init__(self):
        super().__init__("mapping_cloud_filter")
        self.declare_parameter("minimum_range", 0.20)
        self.declare_parameter("minimum_points", 100)
        self.declare_parameter("voxel_size", 0.075)
        self.declare_parameter("maximum_publish_rate", 2.0)
        self.declare_parameter("expected_frame", "lidar")
        self.declare_parameter("rigid_body_frame", "turret_link")
        self.declare_parameter(
            "exclusion_min", [0.03, 0.12, -0.21, 0.05, 0.15, 0.04]
        )
        self.declare_parameter(
            "exclusion_max", [0.12, 0.25, -0.04, 0.11, 0.21, 0.12]
        )
        self.declare_parameter("body_exclusion_min", [-0.1724, -0.1724, -0.02])
        self.declare_parameter("body_exclusion_max", [0.1724, 0.1724, 0.50])

        self.minimum_range = float(self.get_parameter("minimum_range").value)
        self.minimum_points = int(self.get_parameter("minimum_points").value)
        self.voxel_size = float(self.get_parameter("voxel_size").value)
        maximum_publish_rate = float(
            self.get_parameter("maximum_publish_rate").value
        )
        self.expected_frame = self.get_parameter("expected_frame").value
        self.rigid_body_frame = self.get_parameter("rigid_body_frame").value
        self.artifact_lower = np.asarray(
            self.get_parameter("exclusion_min").value, dtype=np.float32
        ).reshape(-1, 3)
        self.artifact_upper = np.asarray(
            self.get_parameter("exclusion_max").value, dtype=np.float32
        ).reshape(-1, 3)
        self.body_lower = np.asarray(
            self.get_parameter("body_exclusion_min").value,
            dtype=np.float32,
        )
        self.body_upper = np.asarray(
            self.get_parameter("body_exclusion_max").value,
            dtype=np.float32,
        )
        if self.minimum_range < 0.0:
            raise ValueError("minimum_range must not be negative")
        if self.minimum_points < 1:
            raise ValueError("minimum_points must be positive")
        if not np.isfinite(self.voxel_size) or self.voxel_size <= 0.0:
            raise ValueError("voxel_size must be finite and greater than zero")
        if not np.isfinite(maximum_publish_rate) or maximum_publish_rate <= 0.0:
            raise ValueError(
                "maximum_publish_rate must be finite and greater than zero"
            )
        self.minimum_publish_period_ns = int(1.0e9 / maximum_publish_rate)
        if self.artifact_lower.shape != self.artifact_upper.shape:
            raise ValueError("exclusion minimum and maximum boxes must match")
        if self.artifact_lower.ndim != 2 or self.artifact_lower.shape[1] != 3:
            raise ValueError("exclusion bounds must contain X, Y, and Z boxes")
        if self.body_lower.shape != (3,) or self.body_upper.shape != (3,):
            raise ValueError("body exclusion bounds must contain X, Y, and Z")
        for name, lower, upper in (
            ("exclusion", self.artifact_lower, self.artifact_upper),
            ("body exclusion", self.body_lower, self.body_upper),
        ):
            if np.any(lower >= upper):
                raise ValueError(f"each {name} minimum must be less than its maximum")

        self.minimum_range_squared = self.minimum_range**2
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.publisher = self.create_publisher(
            PointCloud2,
            "/mapping/cloud_filtered",
            qos_profile_sensor_data,
        )
        self.subscription = self.create_subscription(
            PointCloud2,
            "/odin1/cloud_raw",
            self.cloud_received,
            qos_profile_sensor_data,
        )
        self.frame_warning_sent = False
        self.transform_warning_sent = False
        self.sparse_warning_sent = False
        self.frame_count = 0
        self.rejected_count = 0
        self.last_publish_monotonic_ns = None
        self.get_logger().info(
            "Preserving mapping rays after near-range and robot-body filtering "
            f"at up to {maximum_publish_rate:.1f} Hz."
        )

    def cloud_received(self, cloud):
        now_ns = time.monotonic_ns()
        if (
            self.last_publish_monotonic_ns is not None
            and now_ns - self.last_publish_monotonic_ns
            < self.minimum_publish_period_ns
        ):
            return

        if cloud.header.frame_id != self.expected_frame:
            if not self.frame_warning_sent:
                self.get_logger().error(
                    f"Expected frame '{self.expected_frame}', got "
                    f"'{cloud.header.frame_id}'. Dropping the cloud."
                )
                self.frame_warning_sent = True
            return

        try:
            transform = self.tf_buffer.lookup_transform(
                self.rigid_body_frame,
                self.expected_frame,
                Time(),
                timeout=Duration(seconds=0.05),
            )
        except TransformException as error:
            if not self.transform_warning_sent:
                self.get_logger().warning(
                    f"Waiting for {self.expected_frame} -> "
                    f"{self.rigid_body_frame}: {error}"
                )
                self.transform_warning_sent = True
            return
        self.transform_warning_sent = False

        raw = point_cloud2.read_points(
            cloud,
            field_names=("x", "y", "z"),
            skip_nans=False,
        )
        points_lidar = np.column_stack((raw["x"], raw["y"], raw["z"]))
        translation = transform.transform.translation
        rotation = transform.transform.rotation
        points_body = transform_points(
            points_lidar,
            [translation.x, translation.y, translation.z],
            [rotation.x, rotation.y, rotation.z, rotation.w],
        )
        valid = valid_environment_points(
            points_lidar,
            points_body,
            self.minimum_range_squared,
            self.artifact_lower,
            self.artifact_upper,
            self.body_lower,
            self.body_upper,
        )
        points = points_lidar[valid]
        points_body = points_body[valid]
        representatives = voxel_representative_indices(points_body, self.voxel_size)
        points = points[representatives]
        points = np.asarray(points, dtype="<f4")
        if len(points) < self.minimum_points:
            if not self.sparse_warning_sent:
                self.get_logger().warning(
                    f"Dropping mapping frames with fewer than "
                    f"{self.minimum_points} valid points."
                )
                self.sparse_warning_sent = True
            return
        self.sparse_warning_sent = False

        filtered = PointCloud2()
        filtered.header = cloud.header
        filtered.height = 1
        filtered.width = len(points)
        filtered.fields = XYZ_FIELDS
        filtered.is_bigendian = False
        filtered.point_step = 12
        filtered.row_step = filtered.point_step * filtered.width
        filtered.data = points.tobytes()
        filtered.is_dense = True
        self.publisher.publish(filtered)
        self.last_publish_monotonic_ns = now_ns

        self.frame_count += 1
        self.rejected_count += int(len(points_lidar) - len(points))
        if self.frame_count % 100 == 0:
            average_rejected = self.rejected_count / self.frame_count
            self.get_logger().info(
                f"Mapping filter removes {average_rejected:.0f} invalid, "
                "robot/self, or duplicate-voxel points per frame."
            )


def main():
    rclpy.init()
    node = MappingCloudFilter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
