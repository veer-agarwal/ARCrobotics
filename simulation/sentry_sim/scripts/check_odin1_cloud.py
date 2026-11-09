#!/usr/bin/env python3
"""Check the live simulated Odin1 cloud against the Odin1 datasheet limits and the driver's
point layout (x y z FLOAT32 | intensity UINT8 | confidence UINT16 | offset_time FLOAT32).

Run while sim.launch.py is up:  ros2 run sentry_sim check_odin1_cloud.py
Prints PASS or one FAIL line per violated limit; exit status 1 on any FAIL.
"""

import argparse
import math
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2

# The Odin1 driver's fields in order, as (name, PointField datatype): sentry_sim/odin1_cloud.py.
ODIN1_LAYOUT = [("x", 7), ("y", 7), ("z", 7), ("intensity", 2), ("confidence", 4),
                ("offset_time", 7)]

# Half of one 0.5 degree sample, plus float margin.
ANGLE_MARGIN = math.radians(0.3)


def _stamp_seconds(message):
    return message.header.stamp.sec + message.header.stamp.nanosec * 1.0e-9


class CloudCheck(Node):
    """Collect clouds and compare them with the Odin1 model."""

    def __init__(self, topic, frames):
        super().__init__("odin1_cloud_check", parameter_overrides=[
            Parameter("use_sim_time", value=True)])
        self.frames = frames
        self.messages = []
        # Best-effort delivery drops whole 1.4 MB clouds when one fragment is
        # lost, which would make the measured rate wrong.
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(PointCloud2, topic, self._receive, qos)

    def _receive(self, message):
        if len(self.messages) < self.frames:
            self.messages.append(message)


def _evaluate(messages, arguments):
    failures = []
    frame_ids = {message.header.frame_id for message in messages}
    if frame_ids != {arguments.frame}:
        failures.append(f"frame_id {sorted(frame_ids)} is not {arguments.frame!r}")

    layouts = {tuple((f.name, f.datatype) for f in message.fields) for message in messages}
    if layouts != {tuple(ODIN1_LAYOUT)}:
        failures.append(f"fields {sorted(layouts)} are not the Odin1 layout {ODIN1_LAYOUT}")

    point_counts = [message.width * message.height for message in messages]
    maximum_points = arguments.horizontal_samples * arguments.vertical_samples
    if max(point_counts) > maximum_points:
        failures.append(f"{max(point_counts)} points exceed {maximum_points}")

    last = messages[-1]
    raw = point_cloud2.read_points(
        last, field_names=("x", "y", "z"), skip_nans=False
    )
    points = np.column_stack((raw["x"], raw["y"], raw["z"])).astype(np.float64)
    points = points[np.isfinite(points).all(axis=1)]
    if len(points) == 0:
        failures.append("the last cloud has no finite points")
        return failures, {}

    ranges = np.linalg.norm(points, axis=1)
    azimuth = np.arctan2(points[:, 1], points[:, 0])
    elevation = np.arctan2(points[:, 2], np.hypot(points[:, 0], points[:, 1]))
    half_h = math.radians(arguments.horizontal_fov_deg / 2.0) + ANGLE_MARGIN
    half_v = math.radians(arguments.vertical_fov_deg / 2.0) + ANGLE_MARGIN
    # Range noise can move a valid return slightly past a limit.
    range_margin = 4.0 * arguments.noise_stddev

    if ranges.min() < arguments.min_range - range_margin:
        failures.append(f"minimum range {ranges.min():.3f} m is inside the cutoff")
    if ranges.max() > arguments.max_range + range_margin:
        failures.append(f"maximum range {ranges.max():.3f} m exceeds the limit")
    if np.abs(azimuth).max() > half_h:
        failures.append(
            f"azimuth {math.degrees(np.abs(azimuth).max()):.2f} deg is outside the FOV"
        )
    if np.abs(elevation).max() > half_v:
        failures.append(
            f"elevation {math.degrees(np.abs(elevation).max()):.2f} deg is outside the FOV"
        )

    summary = {
        "finite_points": len(points),
        "range_m": (float(ranges.min()), float(ranges.max())),
        "azimuth_deg": float(math.degrees(np.abs(azimuth).max())),
        "elevation_deg": float(math.degrees(np.abs(elevation).max())),
    }

    if arguments.expect_center_range is not None:
        center = (np.abs(azimuth) < math.radians(1.0)) & (
            np.abs(elevation) < math.radians(1.0)
        )
        if not center.any():
            failures.append("no finite point near the forward center ray")
        else:
            center_range = float(np.median(ranges[center]))
            summary["center_range_m"] = center_range
            error = abs(center_range - arguments.expect_center_range)
            if error > arguments.center_tolerance:
                failures.append(
                    f"center range {center_range:.3f} m differs from "
                    f"{arguments.expect_center_range:.3f} m by {error:.3f} m"
                )
    return failures, summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--topic", default="/odin1/cloud_raw")
    parser.add_argument("--frame", default="lidar")
    parser.add_argument("--frames", type=int, default=20)
    parser.add_argument("--timeout", type=float, default=30.0)
    parser.add_argument("--rate", type=float, default=10.0)
    parser.add_argument("--rate-tolerance", type=float, default=0.15)
    parser.add_argument("--min-range", type=float, default=0.20)
    parser.add_argument("--max-range", type=float, default=30.0)
    parser.add_argument("--noise-stddev", type=float, default=0.03)
    parser.add_argument("--horizontal-fov-deg", type=float, default=120.0)
    parser.add_argument("--vertical-fov-deg", type=float, default=90.0)
    parser.add_argument("--horizontal-samples", type=int, default=240)
    parser.add_argument("--vertical-samples", type=int, default=180)
    parser.add_argument(
        "--expect-center-range",
        type=float,
        default=None,
        help="Expected range in meters of the forward center ray.",
    )
    parser.add_argument("--center-tolerance", type=float, default=0.05)
    arguments, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    node = CloudCheck(arguments.topic, arguments.frames)
    deadline = time.monotonic() + arguments.timeout
    try:
        while len(node.messages) < arguments.frames and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        messages = list(node.messages)
        node.destroy_node()
        rclpy.shutdown()

    if len(messages) < 2:
        print(f"FAIL: received {len(messages)} clouds on {arguments.topic}")
        return 1

    failures, summary = _evaluate(messages, arguments)
    # Header stamps use simulation time, so the rate is independent of the
    # real-time factor.
    elapsed = _stamp_seconds(messages[-1]) - _stamp_seconds(messages[0])
    rate = (len(messages) - 1) / elapsed if elapsed > 0.0 else float("inf")
    if abs(rate - arguments.rate) > arguments.rate * arguments.rate_tolerance:
        failures.append(f"sim-time rate {rate:.2f} Hz is not {arguments.rate:.2f} Hz")

    print(f"clouds: {len(messages)}  sim-time rate: {rate:.2f} Hz")
    for key, value in summary.items():
        print(f"{key}: {value}")
    for failure in failures:
        print(f"FAIL: {failure}")
    if not failures:
        print("PASS")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
