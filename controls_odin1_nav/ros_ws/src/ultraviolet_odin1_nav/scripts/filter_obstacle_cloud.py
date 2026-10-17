#!/usr/bin/env python3
"""Split the newest Odin cloud into marking and clearing streams."""

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy
from rclpy.qos import HistoryPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformException, TransformListener

from latest_sample import LatestSample
from mount_geometry import transform_points, valid_environment_points


XYZ_FIELDS = [
    PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
    PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
    PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
]

LATEST_SENSOR_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
)


def make_xyz_cloud(header, points):
    """Build a packed XYZ PointCloud2 with the source frame and stamp."""
    packed_points = np.asarray(points, dtype="<f4")
    result = PointCloud2()
    result.header = header
    result.height = 1
    result.width = len(packed_points)
    result.fields = XYZ_FIELDS
    result.is_bigendian = False
    result.point_step = 12
    result.row_step = result.point_step * result.width
    result.data = packed_points.tobytes()
    result.is_dense = True
    return result


class ObstacleCloudFilter(Node):
    """Classify the raw cloud against the calibrated robot mount."""

    def __init__(self):
        super().__init__("obstacle_cloud_filter")
        self.declare_parameter("input_topic", "/odin1/cloud_raw")
        self.declare_parameter("marking_topic", "/odin1/cloud_obstacles")
        self.declare_parameter("clearing_topic", "/odin1/cloud_clearing")
        self.declare_parameter("expected_frame", "lidar")
        self.declare_parameter("rigid_body_frame", "turret_link")
        self.declare_parameter("minimum_range", 0.20)
        self.declare_parameter(
            "exclusion_min", [0.03, 0.12, -0.21, 0.05, 0.15, 0.04]
        )
        self.declare_parameter(
            "exclusion_max", [0.12, 0.25, -0.04, 0.11, 0.21, 0.12]
        )
        self.declare_parameter("body_exclusion_min", [-0.1724, -0.1724, -0.02])
        self.declare_parameter("body_exclusion_max", [0.1724, 0.1724, 0.50])
        self.declare_parameter("min_obstacle_height", 0.04)
        self.declare_parameter("max_obstacle_height", 0.50)
        self.declare_parameter("clearing_min_height", -0.10)
        self.declare_parameter("clearing_max_height", 0.50)
        self.declare_parameter("max_rate_hz", 0.0)

        input_topic = self.get_parameter("input_topic").value
        marking_topic = self.get_parameter("marking_topic").value
        clearing_topic = self.get_parameter("clearing_topic").value
        self.expected_frame = self.get_parameter("expected_frame").value
        self.rigid_body_frame = self.get_parameter("rigid_body_frame").value
        self.minimum_range = float(self.get_parameter("minimum_range").value)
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
        self.min_obstacle_height = float(
            self.get_parameter("min_obstacle_height").value
        )
        self.max_obstacle_height = float(
            self.get_parameter("max_obstacle_height").value
        )
        self.clearing_min_height = float(
            self.get_parameter("clearing_min_height").value
        )
        self.clearing_max_height = float(
            self.get_parameter("clearing_max_height").value
        )
        self.max_rate_hz = float(self.get_parameter("max_rate_hz").value)

        if self.minimum_range < 0.0:
            raise ValueError("minimum_range must not be negative")
        self.minimum_range_squared = self.minimum_range**2
        if (
            self.artifact_lower.shape != self.artifact_upper.shape
            or self.artifact_lower.ndim != 2
            or self.artifact_lower.shape[1] != 3
        ):
            raise ValueError("exclusion bounds must contain X, Y, and Z boxes")
        if np.any(self.artifact_lower >= self.artifact_upper):
            raise ValueError("each exclusion minimum must be less than its maximum")
        if self.body_lower.shape != (3,) or self.body_upper.shape != (3,):
            raise ValueError("body exclusion bounds must contain X, Y, and Z")
        if np.any(self.body_lower >= self.body_upper):
            raise ValueError("each body exclusion minimum must be less than its maximum")
        if self.min_obstacle_height >= self.max_obstacle_height:
            raise ValueError("obstacle height minimum must be below its maximum")
        if self.clearing_min_height >= self.clearing_max_height:
            raise ValueError("clearing height minimum must be below its maximum")
        if self.max_rate_hz < 0.0 or self.max_rate_hz > 100.0:
            raise ValueError("max_rate_hz must be from 0 through 100")
        self.latest_cloud = LatestSample()
        self.processing_timer = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.marking_publisher = self.create_publisher(
            PointCloud2,
            marking_topic,
            LATEST_SENSOR_QOS,
        )
        self.clearing_publisher = self.create_publisher(
            PointCloud2,
            clearing_topic,
            LATEST_SENSOR_QOS,
        )
        self.subscription = self.create_subscription(
            PointCloud2,
            input_topic,
            self.cloud_received,
            LATEST_SENSOR_QOS,
        )
        if self.max_rate_hz > 0.0:
            self.processing_timer = self.create_timer(
                1.0 / self.max_rate_hz,
                self.process_latest_cloud,
            )
        self.frame_warning_sent = False
        self.transform_warning_sent = False
        self.frame_count = 0
        self.floor_count = 0
        self.self_count = 0
        self.get_logger().info(
            f"Classifying {input_topic} in {self.rigid_body_frame}; "
            f"marking starts {self.min_obstacle_height:.2f} m above the floor; "
            f"latest-only rate is {self.max_rate_hz:.1f} Hz."
        )

    def cloud_received(self, cloud):
        if self.processing_timer is None:
            self.process_cloud(cloud)
            return
        self.latest_cloud.put(cloud)

    def process_latest_cloud(self):
        cloud = self.latest_cloud.take()
        if cloud is not None:
            self.process_cloud(cloud)

    def process_cloud(self, cloud):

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
        common = valid_environment_points(
            points_lidar,
            points_body,
            self.minimum_range_squared,
            self.artifact_lower,
            self.artifact_upper,
            self.body_lower,
            self.body_upper,
        )
        body_height = points_body[:, 2]
        marking = common & (body_height >= self.min_obstacle_height)
        marking &= body_height <= self.max_obstacle_height
        clearing = common & (body_height >= self.clearing_min_height)
        clearing &= body_height <= self.clearing_max_height

        self.marking_publisher.publish(
            make_xyz_cloud(cloud.header, points_lidar[marking])
        )
        self.clearing_publisher.publish(
            make_xyz_cloud(cloud.header, points_lidar[clearing])
        )

        self.frame_count += 1
        self.floor_count += int(np.count_nonzero(common & ~marking))
        self.self_count += int(np.count_nonzero(~common))
        if self.frame_count % 100 == 0:
            average_floor = self.floor_count / self.frame_count
            average_self = self.self_count / self.frame_count
            self.get_logger().info(
                f"Obstacle filter rejects {average_floor:.0f} floor/height and "
                f"{average_self:.0f} robot/self points per frame; "
                f"replaced {self.latest_cloud.replaced_count} queued clouds."
            )


def main():
    rclpy.init()
    node = ObstacleCloudFilter()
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
