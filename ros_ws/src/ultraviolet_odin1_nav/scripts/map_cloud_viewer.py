#!/usr/bin/env python3
"""Publish project-generated binary XYZ PCD files for RViz."""

from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header


def load_project_pcd(path):
    with path.open("rb") as stream:
        header_lines = []
        while True:
            line = stream.readline()
            if not line:
                raise ValueError("PCD header does not contain a DATA line")
            decoded = line.decode("ascii").strip()
            header_lines.append(decoded)
            if decoded.startswith("DATA "):
                break
        payload = stream.read()

    values = {}
    for line in header_lines:
        if line and not line.startswith("#"):
            key, *parts = line.split()
            values[key] = parts

    if values.get("FIELDS") != ["x", "y", "z"]:
        raise ValueError("PCD must contain only x, y, and z fields")
    if values.get("SIZE") != ["4", "4", "4"] or values.get("TYPE") != [
        "F",
        "F",
        "F",
    ]:
        raise ValueError("PCD fields must be 32-bit floats")
    if values.get("DATA") != ["binary"]:
        raise ValueError("PCD must use binary data")

    point_count = int(values["POINTS"][0])
    expected_bytes = point_count * 3 * np.dtype(np.float32).itemsize
    if len(payload) != expected_bytes:
        raise ValueError(
            f"PCD payload has {len(payload)} bytes; expected {expected_bytes}"
        )
    return np.frombuffer(payload, dtype=np.float32).reshape((-1, 3))


class MapCloudViewer(Node):
    def __init__(self):
        super().__init__("map_cloud_viewer")
        self.declare_parameter("pcd_path", "")
        self.declare_parameter("frame_id", "odom")
        pcd_path = Path(self.get_parameter("pcd_path").value)
        frame_id = self.get_parameter("frame_id").value
        if not pcd_path.is_absolute():
            raise ValueError("pcd_path must be an absolute path")

        points = load_project_pcd(pcd_path)
        header = Header()
        header.frame_id = frame_id
        self._message = point_cloud2.create_cloud_xyz32(header, points)
        qos = QoSProfile(depth=1)
        qos.reliability = ReliabilityPolicy.RELIABLE
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self._publisher = self.create_publisher(
            type(self._message), "/odin1/cloud_slam", qos
        )
        self.create_timer(1.0, self._publish)
        self.get_logger().info(f"Loaded {points.shape[0]} points from {pcd_path}")

    def _publish(self):
        self._message.header.stamp = self.get_clock().now().to_msg()
        self._publisher.publish(self._message)


def main(args=None):
    rclpy.init(args=args)
    node = MapCloudViewer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
