#!/usr/bin/env python3
"""Record a bounded, voxel-filtered XYZ cloud during Odin1 mapping."""

import os
from pathlib import Path

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener


class MapCloudRecorder(Node):
    """Accumulate one XYZ sample per voxel and save it on request."""

    def __init__(self):
        super().__init__("map_cloud_recorder")
        self.declare_parameter("cloud_topic", "/odin1/cloud_slam")
        self.declare_parameter("target_frame", "odom")
        self.declare_parameter("output_path", "")
        self.declare_parameter("voxel_size", 0.05)
        self.declare_parameter("max_points", 1_000_000)
        self.declare_parameter("frames_per_compaction", 20)

        self._cloud_topic = self.get_parameter("cloud_topic").value
        self._target_frame = self.get_parameter("target_frame").value
        self._output_path = Path(self.get_parameter("output_path").value)
        self._voxel_size = float(self.get_parameter("voxel_size").value)
        self._max_points = int(self.get_parameter("max_points").value)
        self._frames_per_compaction = int(
            self.get_parameter("frames_per_compaction").value
        )

        if not self._output_path.is_absolute():
            raise ValueError("output_path must be an absolute path")
        if self._voxel_size <= 0.0:
            raise ValueError("voxel_size must be greater than zero")
        if self._max_points < 1 or self._frames_per_compaction < 1:
            raise ValueError("point and frame limits must be positive")

        self._points = np.empty((0, 3), dtype=np.float32)
        self._pending = []
        self._frame_count = 0
        self._recording = True
        self._saved = False
        self._limit_reported = False
        self._last_tf_warning_ns = 0

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self.create_subscription(
            PointCloud2,
            self._cloud_topic,
            self._cloud_callback,
            qos_profile_sensor_data,
        )
        self.create_service(Trigger, "~/save", self._save_callback)
        self.create_timer(10.0, self._report_status)

        self.get_logger().info(
            f"Recording {self._cloud_topic} in {self._target_frame}; "
            f"voxel size {self._voxel_size:.3f} m"
        )

    @staticmethod
    def _rotation_matrix(transform):
        quaternion = transform.rotation
        q = np.array(
            [quaternion.x, quaternion.y, quaternion.z, quaternion.w],
            dtype=np.float64,
        )
        norm = np.linalg.norm(q)
        if norm == 0.0:
            raise ValueError("TF contains a zero quaternion")
        x, y, z, w = q / norm
        return np.array(
            [
                [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
            ],
            dtype=np.float64,
        )

    def _transform_points(self, points, source_frame):
        source_frame = source_frame.lstrip("/")
        target_frame = self._target_frame.lstrip("/")
        if source_frame == target_frame:
            return points

        transform = self._tf_buffer.lookup_transform(
            target_frame,
            source_frame,
            Time(),
            timeout=Duration(seconds=0.1),
        ).transform
        rotation = self._rotation_matrix(transform)
        translation = np.array(
            [transform.translation.x, transform.translation.y, transform.translation.z],
            dtype=np.float64,
        )
        return (points.astype(np.float64) @ rotation.T + translation).astype(
            np.float32
        )

    def _cloud_callback(self, message):
        if not self._recording:
            return

        try:
            points = point_cloud2.read_points_numpy(
                message,
                field_names=["x", "y", "z"],
                skip_nans=True,
            )
            points = np.asarray(points, dtype=np.float32).reshape((-1, 3))
            points = self._transform_points(points, message.header.frame_id)
        except (TransformException, ValueError) as error:
            now_ns = self.get_clock().now().nanoseconds
            if now_ns - self._last_tf_warning_ns > 5_000_000_000:
                self.get_logger().warning(f"Skipped cloud: {error}")
                self._last_tf_warning_ns = now_ns
            return

        if points.size == 0:
            return
        self._pending.append(points)
        self._frame_count += 1
        if len(self._pending) >= self._frames_per_compaction:
            self._compact()

    def _compact(self):
        if not self._pending:
            return
        candidates = np.vstack([self._points, *self._pending])
        self._pending.clear()
        voxel_keys = np.floor(candidates / self._voxel_size).astype(np.int64)
        _, indices = np.unique(voxel_keys, axis=0, return_index=True)
        indices.sort()
        self._points = candidates[indices]
        if self._points.shape[0] > self._max_points:
            self._points = self._points[: self._max_points]
            if not self._limit_reported:
                self.get_logger().warning(
                    f"Map cloud reached its {self._max_points}-point safety limit"
                )
                self._limit_reported = True

    def _write_pcd(self):
        self._compact()
        point_count = self._points.shape[0]
        if point_count == 0:
            raise RuntimeError("no SLAM cloud points were received")

        self._output_path.parent.mkdir(parents=True, exist_ok=True)
        temporary_path = self._output_path.with_suffix(self._output_path.suffix + ".tmp")
        header = (
            "# .PCD v0.7 - Point Cloud Data file format\n"
            "VERSION 0.7\n"
            "FIELDS x y z\n"
            "SIZE 4 4 4\n"
            "TYPE F F F\n"
            "COUNT 1 1 1\n"
            f"WIDTH {point_count}\n"
            "HEIGHT 1\n"
            "VIEWPOINT 0 0 0 1 0 0 0\n"
            f"POINTS {point_count}\n"
            "DATA binary\n"
        ).encode("ascii")
        with temporary_path.open("wb") as stream:
            stream.write(header)
            stream.write(np.ascontiguousarray(self._points, dtype=np.float32).tobytes())
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary_path, self._output_path)

    def _save_callback(self, _request, response):
        if self._saved and self._output_path.is_file():
            response.success = True
            response.message = f"Cloud already saved at {self._output_path}"
            return response

        self._recording = False
        try:
            self._write_pcd()
        except (OSError, RuntimeError) as error:
            self._recording = True
            response.success = False
            response.message = str(error)
            self.get_logger().error(f"Could not save map cloud: {error}")
            return response

        self._saved = True
        response.success = True
        response.message = (
            f"Saved {self._points.shape[0]} points to {self._output_path}"
        )
        self.get_logger().info(response.message)
        return response

    def _report_status(self):
        pending_points = sum(points.shape[0] for points in self._pending)
        state = "recording" if self._recording else "stopped"
        self.get_logger().info(
            f"Map cloud {state}: {self._points.shape[0]} filtered points, "
            f"{pending_points} points pending, {self._frame_count} frames received"
        )


def main(args=None):
    rclpy.init(args=args)
    node = MapCloudRecorder()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:
        # Humble can surface a pybind error after SIGINT invalidates the context.
        if rclpy.ok(context=node.context):
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
