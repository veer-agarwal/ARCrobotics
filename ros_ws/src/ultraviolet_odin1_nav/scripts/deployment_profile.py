#!/usr/bin/env python3
"""Validate one robot, sensor, map, and mission deployment profile."""

from __future__ import annotations

import argparse
from contextlib import contextmanager
from dataclasses import dataclass
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import re
import shlex
import struct
import sys
import tempfile
from typing import Any, Iterable, Mapping, Sequence

import yaml


SCHEMA_VERSION = 1
MANIFEST_VERSION = 1
SAVED_MODES = frozenset({"localization", "planning", "navigation", "view-map"})
MODES = frozenset({"mapping", *SAVED_MODES})
SAFE_NAME = re.compile(r"^[a-z0-9][a-z0-9_-]{0,63}$")
FRAME_NAME = re.compile(r"^[A-Za-z][A-Za-z0-9_]*(?:/[A-Za-z0-9_]+)*$")
SHA256 = re.compile(r"^[0-9a-f]{64}$")
VENDOR_FRAMES = {
    "map": "map",
    "world": "odom",
    "imu": "imu",
    "lidar": "lidar",
}
ARTIFACT_NAMES = (
    "odin_map.bin",
    "nav2_map.yaml",
    "nav2_map.pgm",
    "source_cloud.pcd",
)
REQUIRED_MISSION_GOALS = ("red_home", "blue_home", "objective")
OCTOMAP_POLICY_VERSION = 2
OCTOMAP_POLICY = {
    "filter_ground_plane": False,
    "filter_speckles": False,
    "obstacle_confirmation_scans": 2,
    "compress_map": True,
    "incremental_2D_projection": False,
    "publish_free_space": False,
    "latch": False,
}
MCU_COMPATIBILITY_DEFAULT = {
    "wire_command_sign": {"vx": 1.0, "vy": -1.0, "wz": 1.0},
    "command_echo_sign": {"vx": -1.0, "vy": -1.0, "wz": 1.0},
    "firmware_angular_command_scale": 15000.0,
}


class DeploymentProfileError(ValueError):
    """Report an invalid deployment profile or map binding."""


class _UniqueKeyLoader(yaml.SafeLoader):
    pass


class _NoAliasSafeDumper(yaml.SafeDumper):
    def ignore_aliases(self, _data):
        return True


def _construct_unique_mapping(loader, node, deep=False):
    result = {}
    for key_node, value_node in node.value:
        key = loader.construct_object(key_node, deep=deep)
        if key in result:
            raise DeploymentProfileError(f"duplicate YAML key: {key}")
        result[key] = loader.construct_object(value_node, deep=deep)
    return result


_UniqueKeyLoader.add_constructor(
    yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG,
    _construct_unique_mapping,
)


@dataclass(frozen=True)
class MapPaths:
    """Store the fixed artifacts for one paired Odin and Nav2 map."""

    directory: Path
    odin_map: Path
    nav2_map: Path
    image: Path
    source_cloud: Path


@dataclass(frozen=True)
class DeploymentProfile:
    """Store one normalized and validated deployment profile."""

    path: Path
    workspace_root: Path
    data: dict[str, Any]
    profile_id: str
    mapping_configuration_id: str
    map_paths: MapPaths

    @property
    def name(self) -> str:
        return self.data["profile"]["name"]

    @property
    def map_name(self) -> str:
        return self.data["map"]["name"]

    @property
    def bound(self) -> bool:
        return self.data["map"]["binding"] is not None

    def validate_mode(self, mode: str) -> None:
        _validate_mode(mode)
        if mode == "mapping" and self.bound:
            raise DeploymentProfileError(
                "mode 'mapping' requires an unbound deployment profile"
            )
        if mode in SAVED_MODES and not self.bound:
            raise DeploymentProfileError(
                f"mode '{mode}' requires a sealed map binding"
            )

    def mount_overlay(self) -> dict[str, Any]:
        """Generate mount and cloud-filter ROS parameters."""
        frames = self.data["frames"]
        robot = self.data["robot"]
        odin = self.data["odin1"]
        mapping = self.data["mapping"]
        imu_translation, imu_quaternion = _inverse_transform(
            odin["body_to_imu"]["translation_m"],
            odin["body_to_imu"]["quaternion_xyzw"],
        )
        exclusion_min = _flatten(
            box["min_xyz"] for box in odin["self_return_exclusions_m"]
        )
        exclusion_max = _flatten(
            box["max_xyz"] for box in odin["self_return_exclusions_m"]
        )
        padded = _offset_convex_polygon(
            robot["footprint_m"], robot["footprint_padding_m"]
        )
        x_values = [point[0] for point in padded]
        y_values = [point[1] for point in padded]
        body_min = [
            min(x_values),
            min(y_values),
            robot["body_height_m"]["minimum"],
        ]
        body_max = [
            max(x_values),
            max(y_values),
            robot["body_height_m"]["maximum"],
        ]
        common_filter = {
            "rigid_body_frame": frames["rigid_body"],
            "minimum_range": odin["minimum_range_m"],
            "exclusion_min": exclusion_min,
            "exclusion_max": exclusion_max,
            "body_exclusion_min": body_min,
            "body_exclusion_max": body_max,
        }
        obstacle = {
            **common_filter,
            "expected_frame": frames["lidar"],
            "min_obstacle_height": odin["obstacle_height_m"]["minimum"],
            "max_obstacle_height": odin["obstacle_height_m"]["maximum"],
            "clearing_min_height": odin["clearing_height_m"]["minimum"],
            "clearing_max_height": odin["clearing_height_m"]["maximum"],
        }
        mapping_filter = {
            **common_filter,
            "expected_frame": frames["lidar"],
            "voxel_size": mapping["voxel_size_m"],
            "maximum_publish_rate": mapping["maximum_publish_rate_hz"],
            "minimum_points": mapping["minimum_points"],
        }
        return {
            "planar_robot_frame": {
                "ros__parameters": {
                    "odom_frame": frames["world"],
                    "imu_frame": frames["imu"],
                    "rigid_body_frame": frames["rigid_body"],
                    "planar_body_frame": frames["planar_body"],
                    "imu_to_body_translation": imu_translation,
                    "imu_to_body_quaternion_xyzw": imu_quaternion,
                }
            },
            "obstacle_cloud_filter": {"ros__parameters": obstacle},
            "mapping_cloud_filter": {"ros__parameters": mapping_filter},
        }

    def octomap_overlay(self) -> dict[str, Any]:
        """Generate mapping and calibrated OctoMap ROS parameters."""
        overlay = self.mount_overlay()
        frames = self.data["frames"]
        mapping = self.data["mapping"]
        octomap = mapping["octomap"]
        overlay["octomap_server"] = {
            "ros__parameters": {
                **OCTOMAP_POLICY,
                "frame_id": frames["world"],
                "base_frame_id": frames["rigid_body"],
                "resolution": octomap["resolution_m"],
                "sensor_model.max_range": octomap["maximum_range_m"],
                "sensor_model.hit": octomap["sensor_model"]["hit"],
                "sensor_model.miss": octomap["sensor_model"]["miss"],
                "sensor_model.min": octomap["sensor_model"]["minimum"],
                "sensor_model.max": octomap["sensor_model"]["maximum"],
                "point_cloud_min_z": mapping["input_height_m"]["minimum"],
                "point_cloud_max_z": mapping["input_height_m"]["maximum"],
                "occupancy_min_z": octomap["occupancy_height_m"]["minimum"],
                "occupancy_max_z": octomap["occupancy_height_m"]["maximum"],
                "calibrated_ground_max_height": mapping["ground_maximum_height_m"],
            }
        }
        overlay["map_cloud_recorder"] = {
            "ros__parameters": {
                "target_frame": frames["world"],
                "voxel_size": mapping["recording_voxel_size_m"],
            }
        }
        return overlay

    def planner_overlay(self) -> dict[str, Any]:
        """Generate planner-only Nav2 ROS parameters."""
        overlay = self.mount_overlay()
        overlay.update(self._nav2_common(include_local=False, include_collision=False))
        return overlay

    def nav2_overlay(self) -> dict[str, Any]:
        """Generate complete Nav2 ROS parameter overrides."""
        overlay = self.mount_overlay()
        overlay.update(self._nav2_common(include_local=True, include_collision=True))
        return overlay

    def _nav2_common(
        self, *, include_local: bool, include_collision: bool
    ) -> dict[str, Any]:
        frames = self.data["frames"]
        robot = self.data["robot"]
        odin = self.data["odin1"]
        nav2 = self.data["nav2"]
        footprint = json.dumps(robot["footprint_m"], separators=(",", ":"))

        def costmap(global_frame: str, include_static: bool) -> dict[str, Any]:
            params: dict[str, Any] = {
                "global_frame": global_frame,
                "robot_base_frame": frames["planar_body"],
                "footprint": footprint,
                "footprint_padding": robot["footprint_padding_m"],
                "obstacle_layer": {
                    "odin_marking": {
                        "obstacle_min_range": odin["minimum_range_m"],
                        "obstacle_max_range": nav2["obstacle_max_range_m"],
                    },
                    "odin_clearing": {
                        "raytrace_min_range": odin["minimum_range_m"],
                        "raytrace_max_range": nav2["clearing_max_range_m"],
                    },
                },
                "inflation_layer": {
                    "cost_scaling_factor": nav2["cost_scaling_factor"],
                    "inflation_radius": nav2["inflation_radius_m"],
                },
            }
            if include_static:
                params["resolution"] = self.data["mapping"]["octomap"]["resolution_m"]
            return {"ros__parameters": params}

        result: dict[str, Any] = {
            "bt_navigator": {
                "ros__parameters": {
                    "global_frame": frames["map"],
                    "robot_base_frame": frames["planar_body"],
                }
            },
            "global_costmap": {
                "global_costmap": costmap(frames["map"], True)
            },
        }
        if include_local:
            result["controller_server"] = {
                "ros__parameters": {"odom_topic": "/robot/odometry"}
            }
            result["behavior_server"] = {
                "ros__parameters": {
                    "global_frame": frames["world"],
                    "robot_base_frame": frames["planar_body"],
                }
            }
            result["local_costmap"] = {
                "local_costmap": costmap(frames["world"], False)
            }
        if include_collision:
            padded = _offset_convex_polygon(
                robot["footprint_m"],
                robot["footprint_padding_m"] + nav2["collision_stop_margin_m"],
            )
            result["collision_monitor"] = {
                "ros__parameters": {
                    "base_frame_id": frames["planar_body"],
                    "odom_frame_id": frames["world"],
                    "stop_zone": {"points": _flatten(padded)},
                    "odin_cloud": {
                        "min_height": odin["obstacle_height_m"]["minimum"],
                        "max_height": odin["obstacle_height_m"]["maximum"],
                    },
                }
            }
            mcu = self.data["mcu"]
            result["mcu_velocity_adapter"] = {
                "ros__parameters": {
                    "wire_vx_sign": mcu["wire_command_sign"]["vx"],
                    "wire_vy_sign": mcu["wire_command_sign"]["vy"],
                    "wire_wz_sign": mcu["wire_command_sign"]["wz"],
                    "echo_vx_sign": mcu["command_echo_sign"]["vx"],
                    "echo_vy_sign": mcu["command_echo_sign"]["vy"],
                    "echo_wz_sign": mcu["command_echo_sign"]["wz"],
                    "firmware_angular_command_scale": mcu[
                        "firmware_angular_command_scale"
                    ],
                }
            }
        return result


def _mapping(value: Any, label: str) -> Mapping[str, Any]:
    if not isinstance(value, Mapping):
        raise DeploymentProfileError(f"{label} must be a YAML mapping")
    return value


def _exact_keys(
    value: Any, required: Iterable[str], label: str, optional: Iterable[str] = ()
) -> Mapping[str, Any]:
    mapping = _mapping(value, label)
    required_set = set(required)
    allowed = required_set | set(optional)
    keys = set(mapping)
    missing = sorted(required_set - keys)
    unknown = sorted(keys - allowed, key=str)
    if missing:
        raise DeploymentProfileError(f"{label} is missing: {', '.join(missing)}")
    if unknown:
        raise DeploymentProfileError(
            f"{label} contains unknown keys: {', '.join(map(str, unknown))}"
        )
    return mapping


def _number(value: Any, label: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise DeploymentProfileError(f"{label} must be a number")
    result = float(value)
    if not math.isfinite(result):
        raise DeploymentProfileError(f"{label} must be finite")
    return result


def _positive(value: Any, label: str) -> float:
    result = _number(value, label)
    if result <= 0.0:
        raise DeploymentProfileError(f"{label} must be greater than zero")
    return result


def _nonnegative(value: Any, label: str) -> float:
    result = _number(value, label)
    if result < 0.0:
        raise DeploymentProfileError(f"{label} cannot be negative")
    return result


def _axis_sign(value: Any, label: str) -> float:
    result = _number(value, label)
    if result not in (-1.0, 1.0):
        raise DeploymentProfileError(f"{label} must be exactly -1 or 1")
    return result


def _integer(value: Any, label: str, minimum: int = 1) -> int:
    if isinstance(value, bool) or not isinstance(value, int):
        raise DeploymentProfileError(f"{label} must be an integer")
    if value < minimum:
        raise DeploymentProfileError(f"{label} must be at least {minimum}")
    return value


def _safe_name(value: Any, label: str) -> str:
    if not isinstance(value, str) or not SAFE_NAME.fullmatch(value):
        raise DeploymentProfileError(
            f"{label} must use 1 to 64 lowercase letters, numbers, "
            "hyphens, or underscores"
        )
    return value


def _frame(value: Any, label: str) -> str:
    if not isinstance(value, str) or not FRAME_NAME.fullmatch(value):
        raise DeploymentProfileError(f"{label} is not a safe TF frame name")
    return value


def _vector(value: Any, size: int, label: str) -> list[float]:
    if not isinstance(value, (list, tuple)) or len(value) != size:
        raise DeploymentProfileError(f"{label} must contain {size} numbers")
    return [_number(component, f"{label}[{index}]") for index, component in enumerate(value)]


def _interval(value: Any, label: str) -> dict[str, float]:
    mapping = _exact_keys(value, {"minimum", "maximum"}, label)
    minimum = _number(mapping["minimum"], f"{label}.minimum")
    maximum = _number(mapping["maximum"], f"{label}.maximum")
    if minimum >= maximum:
        raise DeploymentProfileError(f"{label}.minimum must be less than maximum")
    return {"minimum": minimum, "maximum": maximum}


def _polygon_area(points: Sequence[Sequence[float]]) -> float:
    return 0.5 * sum(
        points[index][0] * points[(index + 1) % len(points)][1]
        - points[(index + 1) % len(points)][0] * points[index][1]
        for index in range(len(points))
    )


def _cross(a, b, c) -> float:
    return (b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0])


def _validate_footprint(value: Any) -> list[list[float]]:
    if not isinstance(value, list) or not 3 <= len(value) <= 64:
        raise DeploymentProfileError("robot.footprint must contain 3 to 64 points")
    points = [_vector(point, 2, f"robot.footprint[{index}]") for index, point in enumerate(value)]
    if len({tuple(point) for point in points}) != len(points):
        raise DeploymentProfileError("robot.footprint cannot contain duplicate points")
    area = _polygon_area(points)
    if abs(area) <= 1.0e-9:
        raise DeploymentProfileError("robot.footprint must have nonzero area")
    signs = []
    for index in range(len(points)):
        turn = _cross(
            points[index - 1], points[index], points[(index + 1) % len(points)]
        )
        if abs(turn) <= 1.0e-10:
            raise DeploymentProfileError("robot.footprint cannot contain collinear edges")
        signs.append(math.copysign(1.0, turn))
    if any(sign != signs[0] for sign in signs[1:]):
        raise DeploymentProfileError("robot.footprint must be convex and ordered")
    if not _point_in_polygon((0.0, 0.0), points):
        raise DeploymentProfileError("robot.footprint must contain the body-frame origin")
    return points


def _point_in_polygon(point: Sequence[float], polygon: Sequence[Sequence[float]]) -> bool:
    sign = 1.0 if _polygon_area(polygon) > 0.0 else -1.0
    return all(
        sign
        * (
            (polygon[(i + 1) % len(polygon)][0] - polygon[i][0])
            * (point[1] - polygon[i][1])
            - (polygon[(i + 1) % len(polygon)][1] - polygon[i][1])
            * (point[0] - polygon[i][0])
        )
        >= -1.0e-10
        for i in range(len(polygon))
    )


def _line_intersection(a1, a2, b1, b2) -> list[float]:
    dax, day = a2[0] - a1[0], a2[1] - a1[1]
    dbx, dby = b2[0] - b1[0], b2[1] - b1[1]
    denominator = dax * dby - day * dbx
    if abs(denominator) <= 1.0e-12:
        raise DeploymentProfileError("robot.footprint has parallel adjacent edges")
    t = ((b1[0] - a1[0]) * dby - (b1[1] - a1[1]) * dbx) / denominator
    return [a1[0] + t * dax, a1[1] + t * day]


def _offset_convex_polygon(
    polygon: Sequence[Sequence[float]], padding: float
) -> list[list[float]]:
    if padding == 0.0:
        return [list(point) for point in polygon]
    ccw = _polygon_area(polygon) > 0.0
    shifted = []
    for index, start in enumerate(polygon):
        end = polygon[(index + 1) % len(polygon)]
        dx, dy = end[0] - start[0], end[1] - start[1]
        length = math.hypot(dx, dy)
        nx, ny = ((dy / length, -dx / length) if ccw else (-dy / length, dx / length))
        shifted.append(
            (
                [start[0] + nx * padding, start[1] + ny * padding],
                [end[0] + nx * padding, end[1] + ny * padding],
            )
        )
    return [
        _line_intersection(
            shifted[index - 1][0],
            shifted[index - 1][1],
            shifted[index][0],
            shifted[index][1],
        )
        for index in range(len(polygon))
    ]


def _validate_transform(value: Any) -> dict[str, list[float]]:
    mapping = _exact_keys(
        value, {"translation_m", "quaternion_xyzw"}, "odin1.body_to_imu"
    )
    translation = _vector(mapping["translation_m"], 3, "odin1.body_to_imu.translation_m")
    quaternion = _vector(mapping["quaternion_xyzw"], 4, "odin1.body_to_imu.quaternion_xyzw")
    norm = math.sqrt(sum(component * component for component in quaternion))
    if norm <= 1.0e-12:
        raise DeploymentProfileError("odin1.body_to_imu quaternion cannot be zero")
    if abs(norm - 1.0) > 1.0e-3:
        raise DeploymentProfileError(
            "odin1.body_to_imu quaternion must be normalized within 0.001"
        )
    quaternion = [component / norm for component in quaternion]
    return {"translation_m": translation, "quaternion_xyzw": quaternion}


def _inverse_transform(translation, quaternion):
    x, y, z, w = quaternion
    inverse_q = [-x, -y, -z, w]
    # Rotate -translation by the inverse unit quaternion.
    vx, vy, vz = (-translation[0], -translation[1], -translation[2])
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    rotated = [
        vx - w * tx + (y * tz - z * ty),
        vy - w * ty + (z * tx - x * tz),
        vz - w * tz + (x * ty - y * tx),
    ]
    return rotated, inverse_q


def _flatten(values: Iterable[Iterable[float]]) -> list[float]:
    return [component for value in values for component in value]


def _normalize_profile(raw: Any) -> dict[str, Any]:
    root = _exact_keys(
        raw,
        {
            "schema_version",
            "profile",
            "frames",
            "robot",
            "odin1",
            "mapping",
            "nav2",
            "map",
            "mission",
        },
        "deployment profile",
        optional={"mcu"},
    )
    if root["schema_version"] != SCHEMA_VERSION:
        raise DeploymentProfileError(f"schema_version must be {SCHEMA_VERSION}")

    profile_raw = _exact_keys(root["profile"], {"name"}, "profile")
    profile = {"name": _safe_name(profile_raw["name"], "profile.name")}

    frame_raw = _exact_keys(
        root["frames"],
        {"map", "world", "imu", "lidar", "rigid_body", "planar_body"},
        "frames",
    )
    frames = {key: _frame(frame_raw[key], f"frames.{key}") for key in frame_raw}
    for key, required_name in VENDOR_FRAMES.items():
        if frames[key] != required_name:
            raise DeploymentProfileError(
                f"frames.{key} must be '{required_name}' for the Odin1 driver"
            )
    if len(set(frames.values())) != len(frames):
        raise DeploymentProfileError("all frames must have different names")

    robot_raw = _exact_keys(
        root["robot"],
        {"footprint_m", "footprint_padding_m", "body_height_m"},
        "robot",
    )
    robot = {
        "footprint_m": _validate_footprint(robot_raw["footprint_m"]),
        "footprint_padding_m": _nonnegative(
            robot_raw["footprint_padding_m"], "robot.footprint_padding_m"
        ),
        "body_height_m": _interval(robot_raw["body_height_m"], "robot.body_height_m"),
    }

    odin_raw = _exact_keys(
        root["odin1"],
        {
            "body_to_imu",
            "minimum_range_m",
            "self_return_exclusions_m",
            "obstacle_height_m",
            "clearing_height_m",
        },
        "odin1",
    )
    exclusions_raw = odin_raw["self_return_exclusions_m"]
    if not isinstance(exclusions_raw, list) or not 1 <= len(exclusions_raw) <= 16:
        raise DeploymentProfileError(
            "odin1.self_return_exclusions_m must contain 1 to 16 boxes"
        )
    exclusions = []
    for index, raw_box in enumerate(exclusions_raw):
        label = f"odin1.self_return_exclusions_m[{index}]"
        box = _exact_keys(raw_box, {"min_xyz", "max_xyz"}, label)
        minimum = _vector(box["min_xyz"], 3, f"{label}.min_xyz")
        maximum = _vector(box["max_xyz"], 3, f"{label}.max_xyz")
        if any(low >= high for low, high in zip(minimum, maximum)):
            raise DeploymentProfileError(f"{label} must have min_xyz below max_xyz")
        exclusions.append({"min_xyz": minimum, "max_xyz": maximum})
    obstacle_height = _interval(odin_raw["obstacle_height_m"], "odin1.obstacle_height_m")
    clearing_height = _interval(odin_raw["clearing_height_m"], "odin1.clearing_height_m")
    if (
        clearing_height["minimum"] > obstacle_height["minimum"]
        or clearing_height["maximum"] < obstacle_height["maximum"]
    ):
        raise DeploymentProfileError(
            "odin1.clearing_height_m must contain obstacle_height_m"
        )
    odin = {
        "body_to_imu": _validate_transform(odin_raw["body_to_imu"]),
        "minimum_range_m": _positive(odin_raw["minimum_range_m"], "odin1.minimum_range_m"),
        "self_return_exclusions_m": exclusions,
        "obstacle_height_m": obstacle_height,
        "clearing_height_m": clearing_height,
    }
    sensor_position = odin["body_to_imu"]["translation_m"]
    padded_footprint = _offset_convex_polygon(
        robot["footprint_m"], robot["footprint_padding_m"]
    )
    if not _point_in_polygon(sensor_position[:2], padded_footprint):
        raise DeploymentProfileError(
            "odin1.body_to_imu translation must be inside the padded footprint"
        )
    if not (
        robot["body_height_m"]["minimum"]
        <= sensor_position[2]
        <= robot["body_height_m"]["maximum"]
    ):
        raise DeploymentProfileError(
            "odin1.body_to_imu height must be inside robot.body_height_m"
        )

    mapping_raw = _exact_keys(
        root["mapping"],
        {
            "voxel_size_m",
            "recording_voxel_size_m",
            "maximum_publish_rate_hz",
            "minimum_points",
            "input_height_m",
            "ground_maximum_height_m",
            "map_saver",
            "octomap",
        },
        "mapping",
    )
    octomap_raw = _exact_keys(
        mapping_raw["octomap"],
        {"resolution_m", "maximum_range_m", "occupancy_height_m", "sensor_model"},
        "mapping.octomap",
    )
    sensor_model_raw = _exact_keys(
        octomap_raw["sensor_model"],
        {"hit", "miss", "minimum", "maximum"},
        "mapping.octomap.sensor_model",
    )
    sensor_model = {
        key: _number(sensor_model_raw[key], f"mapping.octomap.sensor_model.{key}")
        for key in sensor_model_raw
    }
    map_saver_raw = _exact_keys(
        mapping_raw["map_saver"],
        {"free_threshold", "occupied_threshold"},
        "mapping.map_saver",
    )
    free_threshold = _number(
        map_saver_raw["free_threshold"], "mapping.map_saver.free_threshold"
    )
    occupied_threshold = _number(
        map_saver_raw["occupied_threshold"],
        "mapping.map_saver.occupied_threshold",
    )
    if not 0.0 <= free_threshold < occupied_threshold <= 1.0:
        raise DeploymentProfileError(
            "mapping.map_saver must satisfy "
            "0 <= free_threshold < occupied_threshold <= 1"
        )
    if not (
        0.0
        < sensor_model["minimum"]
        < sensor_model["miss"]
        < sensor_model["hit"]
        < sensor_model["maximum"]
        < 1.0
    ):
        raise DeploymentProfileError(
            "mapping.octomap.sensor_model must satisfy 0 < minimum < miss < hit < maximum < 1"
        )
    input_height = _interval(mapping_raw["input_height_m"], "mapping.input_height_m")
    ground_maximum = _number(
        mapping_raw["ground_maximum_height_m"], "mapping.ground_maximum_height_m"
    )
    if not input_height["minimum"] <= ground_maximum < input_height["maximum"]:
        raise DeploymentProfileError(
            "mapping.ground_maximum_height_m must be inside mapping.input_height_m"
        )
    if abs(ground_maximum - obstacle_height["minimum"]) > 1.0e-9:
        raise DeploymentProfileError(
            "mapping.ground_maximum_height_m must equal odin1.obstacle_height_m.minimum"
        )
    if input_height["maximum"] > obstacle_height["maximum"]:
        raise DeploymentProfileError(
            "mapping.input_height.maximum cannot exceed odin1.obstacle_height_m.maximum"
        )
    mapping = {
        "voxel_size_m": _positive(mapping_raw["voxel_size_m"], "mapping.voxel_size_m"),
        "recording_voxel_size_m": _positive(
            mapping_raw["recording_voxel_size_m"],
            "mapping.recording_voxel_size_m",
        ),
        "maximum_publish_rate_hz": _positive(
            mapping_raw["maximum_publish_rate_hz"], "mapping.maximum_publish_rate_hz"
        ),
        "minimum_points": _integer(mapping_raw["minimum_points"], "mapping.minimum_points"),
        "input_height_m": input_height,
        "ground_maximum_height_m": ground_maximum,
        "map_saver": {
            "free_threshold": free_threshold,
            "occupied_threshold": occupied_threshold,
        },
        "octomap": {
            "resolution_m": _positive(octomap_raw["resolution_m"], "mapping.octomap.resolution_m"),
            "maximum_range_m": _positive(
                octomap_raw["maximum_range_m"],
                "mapping.octomap.maximum_range_m",
            ),
            "occupancy_height_m": _interval(
                octomap_raw["occupancy_height_m"], "mapping.octomap.occupancy_height_m"
            ),
            "sensor_model": sensor_model,
        },
    }
    if mapping["voxel_size_m"] > mapping["octomap"]["resolution_m"]:
        raise DeploymentProfileError(
            "mapping.voxel_size_m cannot exceed OctoMap resolution_m"
        )
    if odin["minimum_range_m"] >= mapping["octomap"]["maximum_range_m"]:
        raise DeploymentProfileError(
            "odin1.minimum_range_m must be less than OctoMap maximum_range_m"
        )

    nav_raw = _exact_keys(
        root["nav2"],
        {
            "inflation_radius_m",
            "cost_scaling_factor",
            "obstacle_max_range_m",
            "clearing_max_range_m",
            "collision_stop_margin_m",
        },
        "nav2",
    )
    nav2 = {
        "inflation_radius_m": _positive(nav_raw["inflation_radius_m"], "nav2.inflation_radius_m"),
        "cost_scaling_factor": _positive(
            nav_raw["cost_scaling_factor"], "nav2.cost_scaling_factor"
        ),
        "obstacle_max_range_m": _positive(
            nav_raw["obstacle_max_range_m"], "nav2.obstacle_max_range_m"
        ),
        "clearing_max_range_m": _positive(
            nav_raw["clearing_max_range_m"], "nav2.clearing_max_range_m"
        ),
        "collision_stop_margin_m": _nonnegative(
            nav_raw["collision_stop_margin_m"], "nav2.collision_stop_margin_m"
        ),
    }
    if nav2["obstacle_max_range_m"] <= odin["minimum_range_m"]:
        raise DeploymentProfileError(
            "nav2.obstacle_max_range_m must exceed odin1.minimum_range_m"
        )
    if nav2["clearing_max_range_m"] < nav2["obstacle_max_range_m"]:
        raise DeploymentProfileError(
            "nav2.clearing_max_range_m cannot be less than obstacle_max_range_m"
        )
    if nav2["inflation_radius_m"] < robot["footprint_padding_m"]:
        raise DeploymentProfileError(
            "nav2.inflation_radius_m cannot be less than footprint_padding_m"
        )

    mcu_raw = _exact_keys(
        root.get("mcu", MCU_COMPATIBILITY_DEFAULT),
        {
            "wire_command_sign",
            "command_echo_sign",
            "firmware_angular_command_scale",
        },
        "mcu",
    )

    def axis_signs(value: Any, label: str) -> dict[str, float]:
        raw_signs = _exact_keys(value, {"vx", "vy", "wz"}, label)
        return {
            axis: _axis_sign(raw_signs[axis], f"{label}.{axis}")
            for axis in ("vx", "vy", "wz")
        }

    mcu = {
        "wire_command_sign": axis_signs(
            mcu_raw["wire_command_sign"], "mcu.wire_command_sign"
        ),
        "command_echo_sign": axis_signs(
            mcu_raw["command_echo_sign"], "mcu.command_echo_sign"
        ),
        "firmware_angular_command_scale": _positive(
            mcu_raw["firmware_angular_command_scale"],
            "mcu.firmware_angular_command_scale",
        ),
    }

    map_raw = _exact_keys(root["map"], {"name", "binding"}, "map")
    map_name = _safe_name(map_raw["name"], "map.name")
    binding = _normalize_binding(map_raw["binding"])

    mission_raw = _exact_keys(
        root["mission"], {"required_goal_names", "goals"}, "mission"
    )
    required_raw = mission_raw["required_goal_names"]
    if not isinstance(required_raw, list) or not required_raw:
        raise DeploymentProfileError(
            "mission.required_goal_names must contain at least one name"
        )
    required_goal_names = [
        _safe_name(name, "mission.required_goal_names entry")
        for name in required_raw
    ]
    if len(set(required_goal_names)) != len(required_goal_names):
        raise DeploymentProfileError(
            "mission.required_goal_names cannot contain duplicates"
        )
    missing_required = [
        name for name in REQUIRED_MISSION_GOALS if name not in required_goal_names
    ]
    if missing_required:
        raise DeploymentProfileError(
            "mission.required_goal_names must include: "
            + ", ".join(REQUIRED_MISSION_GOALS)
        )
    goals_raw = _mapping(mission_raw["goals"], "mission.goals")
    goals: dict[str, dict[str, float]] = {}
    for name, raw_goal in goals_raw.items():
        goal_name = _safe_name(name, "mission goal name")
        if goal_name not in required_goal_names:
            raise DeploymentProfileError(
                f"mission goal '{goal_name}' is not declared in required_goal_names"
            )
        goal = _exact_keys(raw_goal, {"x_m", "y_m", "yaw_deg"}, f"mission.goals.{goal_name}")
        yaw = _number(goal["yaw_deg"], f"mission.goals.{goal_name}.yaw_deg")
        if not -180.0 <= yaw <= 180.0:
            raise DeploymentProfileError(
                f"mission.goals.{goal_name}.yaw_deg must be from -180 through 180"
            )
        goals[goal_name] = {
            "x_m": _number(goal["x_m"], f"mission.goals.{goal_name}.x_m"),
            "y_m": _number(goal["y_m"], f"mission.goals.{goal_name}.y_m"),
            "yaw_deg": yaw,
        }

    return {
        "schema_version": SCHEMA_VERSION,
        "profile": profile,
        "frames": frames,
        "robot": robot,
        "odin1": odin,
        "mapping": mapping,
        "nav2": nav2,
        "mcu": mcu,
        "map": {"name": map_name, "binding": binding},
        "mission": {
            "required_goal_names": required_goal_names,
            "goals": goals,
        },
    }


def _normalize_binding(value: Any) -> dict[str, Any] | None:
    if value is None:
        return None
    binding = _exact_keys(
        value, {"mapping_configuration_sha256", "files"}, "map.binding"
    )
    configuration_sha256 = binding["mapping_configuration_sha256"]
    if not isinstance(configuration_sha256, str) or not SHA256.fullmatch(configuration_sha256):
        raise DeploymentProfileError(
            "map.binding.mapping_configuration_sha256 must be a lowercase SHA-256"
        )
    files_raw = _exact_keys(binding["files"], ARTIFACT_NAMES, "map.binding.files")
    files = {}
    for name in ARTIFACT_NAMES:
        digest = files_raw[name]
        if not isinstance(digest, str) or not SHA256.fullmatch(digest):
            raise DeploymentProfileError(
                f"map.binding.files.{name} must be a lowercase SHA-256"
            )
        files[name] = digest
    return {
        "mapping_configuration_sha256": configuration_sha256,
        "files": files,
    }


def _canonical_sha256(value: Any) -> str:
    encoded = json.dumps(
        value, sort_keys=True, separators=(",", ":"), ensure_ascii=True
    ).encode("utf-8")
    return hashlib.sha256(encoded).hexdigest()


def _configuration_view(data: Mapping[str, Any]) -> dict[str, Any]:
    return {
        "schema_version": data["schema_version"],
        "frames": data["frames"],
        "robot": data["robot"],
        "odin1": data["odin1"],
        "mapping": data["mapping"],
        "octomap_policy": {
            "version": OCTOMAP_POLICY_VERSION,
            **OCTOMAP_POLICY,
        },
        "map": {"name": data["map"]["name"]},
    }


def _load_yaml(path: Path) -> Any:
    try:
        return yaml.load(path.read_text(encoding="utf-8"), Loader=_UniqueKeyLoader)
    except DeploymentProfileError:
        raise
    except (OSError, UnicodeError, yaml.YAMLError) as error:
        raise DeploymentProfileError(f"cannot read deployment profile: {error}") from error


def _find_workspace_root(profile_path: Path) -> Path:
    for candidate in (profile_path.parent, *profile_path.parents):
        if (candidate / "runtime" / "maps").is_dir() or (
            (candidate / "ros_ws").is_dir() and (candidate / "scripts").is_dir()
        ):
            return candidate.resolve()
    if Path("/workspace/runtime/maps").is_dir():
        return Path("/workspace")
    raise DeploymentProfileError(
        "cannot find workspace root; pass workspace_root through the Python API"
    )


def _map_paths(workspace_root: Path, map_name: str) -> MapPaths:
    directory = (workspace_root / "runtime" / "maps" / map_name).resolve()
    maps_root = (workspace_root / "runtime" / "maps").resolve()
    try:
        directory.relative_to(maps_root)
    except ValueError as error:
        raise DeploymentProfileError("map directory escaped runtime/maps") from error
    return MapPaths(
        directory=directory,
        odin_map=directory / "odin_map.bin",
        nav2_map=directory / "nav2_map.yaml",
        image=directory / "nav2_map.pgm",
        source_cloud=directory / "source_cloud.pcd",
    )


def load_deployment_profile(
    profile_path: Path | str,
    *,
    workspace_root: Path | str | None = None,
    verify_binding: bool = True,
) -> DeploymentProfile:
    """Load, normalize, and validate one deployment profile."""
    path = Path(profile_path).expanduser().resolve()
    if not path.is_file():
        raise DeploymentProfileError(f"deployment profile does not exist: {path}")
    root = (
        Path(workspace_root).expanduser().resolve()
        if workspace_root is not None
        else _find_workspace_root(path)
    )
    data = _normalize_profile(_load_yaml(path))
    mapping_configuration_id = _canonical_sha256(_configuration_view(data))
    profile_id = _canonical_sha256(data)
    paths = _map_paths(root, data["map"]["name"])
    profile = DeploymentProfile(
        path=path,
        workspace_root=root,
        data=data,
        profile_id=profile_id,
        mapping_configuration_id=mapping_configuration_id,
        map_paths=paths,
    )
    if profile.bound:
        _verify_bound_map(profile, verify_configuration=verify_binding)
        _validate_goals_on_map(profile)
    elif data["mission"]["goals"]:
        raise DeploymentProfileError(
            "an unbound profile cannot contain mission goals; seal the map first"
        )
    return profile


def _sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    try:
        with path.open("rb") as stream:
            for chunk in iter(lambda: stream.read(1024 * 1024), b""):
                digest.update(chunk)
    except OSError as error:
        raise DeploymentProfileError(f"cannot read map artifact {path}: {error}") from error
    return digest.hexdigest()


def _verify_nav2_map(profile: DeploymentProfile) -> None:
    """Validate the paired Nav2 metadata, image, and profile agreement."""
    metadata = _map_metadata(profile.map_paths.nav2_map)
    if metadata["image"] != profile.map_paths.image.name:
        raise DeploymentProfileError(
            "nav2_map.yaml image must be the relative file nav2_map.pgm"
        )
    _read_pgm(profile.map_paths.image)

    expected = {
        "resolution": profile.data["mapping"]["octomap"]["resolution_m"],
        "free_thresh": profile.data["mapping"]["map_saver"]["free_threshold"],
        "occupied_thresh": profile.data["mapping"]["map_saver"][
            "occupied_threshold"
        ],
    }
    for key, expected_value in expected.items():
        if not math.isclose(
            metadata[key], expected_value, rel_tol=0.0, abs_tol=1.0e-12
        ):
            raise DeploymentProfileError(
                f"nav2_map.yaml {key} does not match the deployment profile"
            )


def _verify_bound_map(
    profile: DeploymentProfile, *, verify_configuration: bool = True
) -> None:
    binding = profile.data["map"]["binding"]
    assert binding is not None
    if (
        verify_configuration
        and binding["mapping_configuration_sha256"]
        != profile.mapping_configuration_id
    ):
        raise DeploymentProfileError(
            "profile configuration changed after sealing; seal it again after review"
        )
    actual_paths = {
        "odin_map.bin": profile.map_paths.odin_map,
        "nav2_map.yaml": profile.map_paths.nav2_map,
        "nav2_map.pgm": profile.map_paths.image,
        "source_cloud.pcd": profile.map_paths.source_cloud,
    }
    for name, path in actual_paths.items():
        if path.is_symlink():
            raise DeploymentProfileError(
                f"bound map artifact cannot be a symbolic link: {name}"
            )
        if not path.is_file():
            raise DeploymentProfileError(f"bound map artifact does not exist: {path}")
        actual = _sha256_file(path)
        if actual != binding["files"][name]:
            raise DeploymentProfileError(
                f"bound map artifact changed: {name}; make or select a matching profile"
            )
    _verify_nav2_map(profile)


def seal_deployment_profile(
    profile_path: Path | str,
    output_path: Path | str | None = None,
    *,
    workspace_root: Path | str | None = None,
) -> Path:
    """Bind a reviewed profile to the exact current map artifacts."""
    profile = load_deployment_profile(
        profile_path,
        workspace_root=workspace_root,
        verify_binding=False,
    )
    if profile.bound:
        raise DeploymentProfileError(
            "deployment profile is already sealed; do not bind old map artifacts "
            "to changed mapping configuration"
        )
    artifacts = {
        "odin_map.bin": profile.map_paths.odin_map,
        "nav2_map.yaml": profile.map_paths.nav2_map,
        "nav2_map.pgm": profile.map_paths.image,
        "source_cloud.pcd": profile.map_paths.source_cloud,
    }
    for name, path in artifacts.items():
        if path.is_symlink():
            raise DeploymentProfileError(
                f"cannot seal symbolic-link map artifact: {name}"
            )
        if not path.is_file():
            raise DeploymentProfileError(f"cannot seal missing map artifact: {path}")
    _verify_nav2_map(profile)
    data = json.loads(json.dumps(profile.data))
    data["map"]["binding"] = {
        "mapping_configuration_sha256": profile.mapping_configuration_id,
        "files": {name: _sha256_file(path) for name, path in artifacts.items()},
    }
    output = (
        Path(output_path).expanduser().resolve()
        if output_path is not None
        else profile.map_paths.directory / "deployment.yaml"
    )
    try:
        output.parent.mkdir(parents=True, exist_ok=True)
    except OSError as error:
        raise DeploymentProfileError(
            f"cannot create sealed deployment output directory: {error}"
        ) from error
    with _exclusive_profile_lock(output):
        if output.exists() or output.is_symlink():
            raise DeploymentProfileError(
                f"sealed deployment output already exists: {output}"
            )
        _atomic_write_yaml(output, data)
        # Reload the result to verify hashes and goal occupancy before success.
        load_deployment_profile(output, workspace_root=profile.workspace_root)
    return output


def set_goal(
    profile_path: Path | str,
    goal_name: str,
    x_m: float,
    y_m: float,
    yaw_deg: float,
    *,
    workspace_root: Path | str | None = None,
) -> Path:
    """Atomically add one collision-checked goal to a sealed profile."""
    path = Path(profile_path).expanduser().resolve()
    with _exclusive_profile_lock(path):
        profile = load_deployment_profile(path, workspace_root=workspace_root)
        if not profile.bound:
            raise DeploymentProfileError(
                "mission goals can be added only to a sealed profile"
            )
        name = _safe_name(goal_name, "mission goal name")
        if name not in profile.data["mission"]["required_goal_names"]:
            raise DeploymentProfileError(
                f"mission goal '{name}' is not declared in required_goal_names"
            )
        goal = {
            "x_m": _number(x_m, f"mission.goals.{name}.x_m"),
            "y_m": _number(y_m, f"mission.goals.{name}.y_m"),
            "yaw_deg": _number(yaw_deg, f"mission.goals.{name}.yaw_deg"),
        }
        if not -180.0 <= goal["yaw_deg"] <= 180.0:
            raise DeploymentProfileError("goal yaw_deg must be from -180 through 180")
        data = json.loads(json.dumps(profile.data))
        data["mission"]["goals"][name] = goal
        candidate = DeploymentProfile(
            path=profile.path,
            workspace_root=profile.workspace_root,
            data=data,
            profile_id=_canonical_sha256(data),
            mapping_configuration_id=profile.mapping_configuration_id,
            map_paths=profile.map_paths,
        )
        _validate_goals_on_map(candidate)
        _atomic_write_yaml(profile.path, data)
        load_deployment_profile(profile.path, workspace_root=profile.workspace_root)
        return profile.path


def list_goals(
    profile_path: Path | str,
    *,
    workspace_root: Path | str | None = None,
) -> dict[str, dict[str, float]]:
    """Return validated mission goals from one deployment profile."""
    profile = load_deployment_profile(profile_path, workspace_root=workspace_root)
    return json.loads(json.dumps(profile.data["mission"]["goals"]))


def validate_mission(
    profile_path: Path | str,
    *,
    workspace_root: Path | str | None = None,
) -> tuple[str, ...]:
    """Require every declared mission role to have a checked map pose."""
    profile = load_deployment_profile(profile_path, workspace_root=workspace_root)
    if not profile.bound:
        raise DeploymentProfileError(
            "mission validation requires a sealed deployment profile"
        )
    required = profile.data["mission"]["required_goal_names"]
    missing = [name for name in required if name not in profile.data["mission"]["goals"]]
    if missing:
        raise DeploymentProfileError(
            f"mission goals are incomplete; missing: {', '.join(missing)}"
        )
    return tuple(required)


def _atomic_write_text(path: Path, text: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(
            mode="w",
            encoding="utf-8",
            dir=path.parent,
            prefix=f".{path.name}.",
            suffix=".tmp",
            delete=False,
        ) as stream:
            temporary = Path(stream.name)
            stream.write(text)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, path)
        temporary = None
    except OSError as error:
        raise DeploymentProfileError(f"cannot write {path}: {error}") from error
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)


@contextmanager
def _exclusive_profile_lock(path: Path):
    """Serialize read-modify-write operations for one deployment profile."""
    lock_path = path.with_name(f".{path.name}.lock")
    flags = os.O_CREAT | os.O_RDWR | getattr(os, "O_CLOEXEC", 0)
    if hasattr(os, "O_NOFOLLOW"):
        flags |= os.O_NOFOLLOW
    try:
        descriptor = os.open(lock_path, flags, 0o600)
    except OSError as error:
        raise DeploymentProfileError(
            f"cannot open deployment profile lock {lock_path}: {error}"
        ) from error
    try:
        with os.fdopen(descriptor, "a+") as stream:
            fcntl.flock(stream.fileno(), fcntl.LOCK_EX)
            yield
    except OSError as error:
        raise DeploymentProfileError(
            f"cannot lock deployment profile {path}: {error}"
        ) from error


def _atomic_write_yaml(path: Path, value: Any) -> None:
    _atomic_write_text(
        path,
        yaml.dump(value, Dumper=_NoAliasSafeDumper, sort_keys=False),
    )


def materialize_deployment_profile(
    profile_path: Path | str,
    mode: str,
    output_dir: Path | str,
    *,
    workspace_root: Path | str | None = None,
) -> Path:
    """Write validated ROS overlays and return the manifest path."""
    profile = load_deployment_profile(profile_path, workspace_root=workspace_root)
    profile.validate_mode(mode)
    output = Path(output_dir).expanduser().resolve()
    overlays = {
        "mount": output / "mount.yaml",
        "octomap": output / "octomap.yaml",
        "planner": output / "planner.yaml",
        "nav2": output / "nav2.yaml",
    }
    values = {
        "mount": profile.mount_overlay(),
        "octomap": profile.octomap_overlay(),
        "planner": profile.planner_overlay(),
        "nav2": profile.nav2_overlay(),
    }
    for name, path in overlays.items():
        _atomic_write_yaml(path, values[name])
    manifest = {
        "schema_version": MANIFEST_VERSION,
        "profile_id": profile.profile_id,
        "mapping_configuration_id": profile.mapping_configuration_id,
        "mode": mode,
        "mapping": {
            "recording_voxel_size_m": profile.data["mapping"][
                "recording_voxel_size_m"
            ],
            "map_saver": profile.data["mapping"]["map_saver"],
        },
        "map": {
            "name": profile.map_name,
            "directory": str(profile.map_paths.directory),
            "bound": profile.bound,
            "odin_map": str(profile.map_paths.odin_map),
            "nav2_map": str(profile.map_paths.nav2_map),
            "image": str(profile.map_paths.image),
            "source_cloud": str(profile.map_paths.source_cloud),
        },
        "overlays": {name: str(path) for name, path in overlays.items()},
    }
    manifest_path = output / "manifest.json"
    _atomic_write_text(manifest_path, json.dumps(manifest, indent=2) + "\n")
    return manifest_path


def _read_pgm(path: Path) -> tuple[int, int, int, list[int]]:
    try:
        data = path.read_bytes()
    except OSError as error:
        raise DeploymentProfileError(f"cannot read PGM image: {error}") from error
    index = 0
    whitespace = b" \t\r\n\v\f"

    def skip_separators() -> None:
        nonlocal index
        while index < len(data):
            if data[index] in whitespace:
                index += 1
            elif data[index] == ord("#"):
                while index < len(data) and data[index] not in b"\r\n":
                    index += 1
            else:
                break

    def token() -> bytes:
        nonlocal index
        skip_separators()
        start = index
        while (
            index < len(data)
            and data[index] not in whitespace
            and data[index] != ord("#")
        ):
            index += 1
        if start == index:
            raise DeploymentProfileError("PGM header is incomplete")
        return data[start:index]

    magic = token()
    try:
        width, height, maximum = (int(token()), int(token()), int(token()))
    except ValueError as error:
        raise DeploymentProfileError("PGM header contains invalid numbers") from error
    if (
        magic not in {b"P2", b"P5"}
        or width <= 0
        or height <= 0
        or not 0 < maximum <= 65535
    ):
        raise DeploymentProfileError("PGM header is invalid or unsupported")
    count = width * height
    if count > 100_000_000:
        raise DeploymentProfileError("PGM raster exceeds the 100-million-pixel limit")
    if magic == b"P2":
        pixels = []
        try:
            for _ in range(count):
                pixels.append(int(token()))
        except ValueError as error:
            raise DeploymentProfileError("PGM pixels contain invalid numbers") from error
        skip_separators()
        if index != len(data):
            raise DeploymentProfileError("PGM ASCII raster has trailing data")
    else:
        if index >= len(data) or data[index] not in whitespace:
            raise DeploymentProfileError("PGM binary header is not terminated")
        if data[index:index + 2] == b"\r\n":
            index += 2
        else:
            index += 1
        bytes_per_pixel = 1 if maximum < 256 else 2
        raster_size = count * bytes_per_pixel
        raster = data[index:]
        if len(raster) != raster_size:
            raise DeploymentProfileError("PGM binary raster has the wrong size")
        if bytes_per_pixel == 1:
            pixels = list(raster)
        else:
            pixels = list(struct.unpack(f">{count}H", raster))
    if len(pixels) != count or any(pixel < 0 or pixel > maximum for pixel in pixels):
        raise DeploymentProfileError("PGM raster has invalid pixel values")
    return width, height, maximum, pixels


def _map_metadata(path: Path) -> dict[str, Any]:
    raw = _exact_keys(
        _load_yaml(path),
        {"image", "mode", "resolution", "origin", "negate", "occupied_thresh", "free_thresh"},
        "nav2_map.yaml",
    )
    image = raw["image"]
    if not isinstance(image, str) or not image:
        raise DeploymentProfileError("nav2_map.yaml image must be a nonempty string")
    if raw["mode"] != "trinary":
        raise DeploymentProfileError("nav2_map.yaml mode must be 'trinary'")
    origin = _vector(raw["origin"], 3, "nav2_map.yaml origin")
    resolution = _positive(raw["resolution"], "nav2_map.yaml resolution")
    if isinstance(raw["negate"], bool) or not isinstance(raw["negate"], int):
        raise DeploymentProfileError("nav2_map.yaml negate must be integer 0 or 1")
    if raw["negate"] not in {0, 1}:
        raise DeploymentProfileError("nav2_map.yaml negate must be integer 0 or 1")
    occupied = _number(raw["occupied_thresh"], "nav2_map.yaml occupied_thresh")
    free = _number(raw["free_thresh"], "nav2_map.yaml free_thresh")
    if not 0.0 <= free < occupied <= 1.0:
        raise DeploymentProfileError("Nav2 free threshold must be below occupied threshold")
    return {
        "image": image,
        "origin": origin,
        "resolution": resolution,
        "negate": bool(raw["negate"]),
        "occupied_thresh": occupied,
        "free_thresh": free,
    }


def _orient(a, b, c):
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def _segments_intersect(a, b, c, d) -> bool:
    values = (_orient(a, b, c), _orient(a, b, d), _orient(c, d, a), _orient(c, d, b))
    return values[0] * values[1] <= 1.0e-12 and values[2] * values[3] <= 1.0e-12


def _polygon_intersects_cell(polygon, x0, y0, x1, y1) -> bool:
    if any(x0 <= p[0] <= x1 and y0 <= p[1] <= y1 for p in polygon):
        return True
    corners = ((x0, y0), (x1, y0), (x1, y1), (x0, y1))
    if any(_point_in_polygon(corner, polygon) for corner in corners):
        return True
    cell_edges = tuple((corners[i], corners[(i + 1) % 4]) for i in range(4))
    return any(
        _segments_intersect(polygon[i], polygon[(i + 1) % len(polygon)], a, b)
        for i in range(len(polygon))
        for a, b in cell_edges
    )


def _validate_goals_on_map(profile: DeploymentProfile) -> None:
    goals = profile.data["mission"]["goals"]
    if not goals:
        return
    metadata = _map_metadata(profile.map_paths.nav2_map)
    width, height, maximum, pixels = _read_pgm(profile.map_paths.image)
    footprint = _offset_convex_polygon(
        profile.data["robot"]["footprint_m"],
        profile.data["robot"]["footprint_padding_m"],
    )
    origin_x, origin_y, origin_yaw = metadata["origin"]
    co, so = math.cos(origin_yaw), math.sin(origin_yaw)
    resolution = metadata["resolution"]
    for name, goal in goals.items():
        yaw = math.radians(goal["yaw_deg"])
        cg, sg = math.cos(yaw), math.sin(yaw)
        polygon = []
        for x, y in footprint:
            world_x = goal["x_m"] + cg * x - sg * y
            world_y = goal["y_m"] + sg * x + cg * y
            dx, dy = world_x - origin_x, world_y - origin_y
            polygon.append([co * dx + so * dy, -so * dx + co * dy])
        # Include cells on both sides of an exact grid boundary. Contact with
        # an occupied or unknown cell is not valid clearance for a footprint.
        boundary_epsilon = 1.0e-9
        minimum_x = math.floor(
            min(point[0] for point in polygon) / resolution - boundary_epsilon
        )
        maximum_x = math.floor(
            max(point[0] for point in polygon) / resolution + boundary_epsilon
        )
        minimum_y = math.floor(
            min(point[1] for point in polygon) / resolution - boundary_epsilon
        )
        maximum_y = math.floor(
            max(point[1] for point in polygon) / resolution + boundary_epsilon
        )
        if minimum_x < 0 or minimum_y < 0 or maximum_x >= width or maximum_y >= height:
            raise DeploymentProfileError(
                f"mission goal '{name}' padded footprint is outside the Nav2 map"
            )
        touched = 0
        for cell_y in range(minimum_y, maximum_y + 1):
            for cell_x in range(minimum_x, maximum_x + 1):
                if not _polygon_intersects_cell(
                    polygon,
                    cell_x * resolution,
                    cell_y * resolution,
                    (cell_x + 1) * resolution,
                    (cell_y + 1) * resolution,
                ):
                    continue
                touched += 1
                row = height - 1 - cell_y
                pixel = pixels[row * width + cell_x]
                occupancy = (
                    pixel / maximum
                    if metadata["negate"]
                    else (maximum - pixel) / maximum
                )
                # Nav2 Map Saver writes unknown trinary cells as gray 205 in
                # an 8-bit PGM. Preserve that meaning even when a permissive
                # free threshold would otherwise classify the gray as free.
                unknown_pixel = round(205 * maximum / 255)
                if pixel == unknown_pixel or not occupancy < metadata["free_thresh"]:
                    raise DeploymentProfileError(
                        f"mission goal '{name}' footprint touches a non-free map cell "
                        f"({cell_x}, {cell_y})"
                    )
        if touched == 0:
            raise DeploymentProfileError(
                f"mission goal '{name}' footprint did not touch a map cell"
            )


def _validate_mode(mode: str) -> str:
    if mode not in MODES:
        raise DeploymentProfileError(
            f"mode must be one of: {', '.join(sorted(MODES))}"
        )
    return mode


def profile_summary(profile: DeploymentProfile, mode: str) -> dict[str, Any]:
    profile.validate_mode(mode)
    unbound_data = json.loads(json.dumps(profile.data))
    unbound_data["map"]["binding"] = None
    return {
        "schema_version": SCHEMA_VERSION,
        "profile_id": profile.profile_id,
        "unbound_profile_id": _canonical_sha256(unbound_data),
        "mapping_configuration_id": profile.mapping_configuration_id,
        "profile_name": profile.name,
        "mode": mode,
        "map_name": profile.map_name,
        "map_directory": str(profile.map_paths.directory),
        "bound": profile.bound,
        "odin_map": str(profile.map_paths.odin_map),
        "nav2_map": str(profile.map_paths.nav2_map),
        "map_image": str(profile.map_paths.image),
        "source_cloud": str(profile.map_paths.source_cloud),
    }


def _shell_summary(summary: Mapping[str, Any]) -> str:
    lines = []
    for key, value in summary.items():
        if isinstance(value, bool):
            value = "true" if value else "false"
        lines.append(f"{key.upper()}={shlex.quote(str(value))}")
    return "\n".join(lines) + "\n"


def make_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    subparsers = parser.add_subparsers(dest="command", required=True)
    validate = subparsers.add_parser("validate", help="validate one profile")
    validate.add_argument("profile")
    validate.add_argument("--mode", choices=sorted(MODES), required=True)
    validate.add_argument("--format", choices=("json", "shell"), default="json")

    materialize = subparsers.add_parser(
        "materialize", help="write resolved ROS parameter overlays"
    )
    materialize.add_argument("profile")
    materialize.add_argument("--mode", choices=sorted(MODES), required=True)
    materialize.add_argument("--output-dir", required=True)

    seal = subparsers.add_parser("seal", help="bind a profile to map artifacts")
    seal.add_argument("profile")
    seal.add_argument(
        "--output",
        help="bound profile path (default: runtime/maps/MAP/deployment.yaml)",
    )
    set_goal_parser = subparsers.add_parser(
        "set-goal", help="add one checked goal to a sealed profile"
    )
    set_goal_parser.add_argument("profile")
    set_goal_parser.add_argument("name")
    set_goal_parser.add_argument("--x-m", type=float, required=True)
    set_goal_parser.add_argument("--y-m", type=float, required=True)
    set_goal_parser.add_argument("--yaw-deg", type=float, required=True)
    list_goal_parser = subparsers.add_parser(
        "list-goals", help="print validated goals from one profile"
    )
    list_goal_parser.add_argument("profile")
    list_goal_parser.add_argument(
        "--format", choices=("json", "yaml"), default="yaml"
    )
    validate_mission_parser = subparsers.add_parser(
        "validate-mission", help="require every declared mission goal"
    )
    validate_mission_parser.add_argument("profile")
    return parser


def main(args: Sequence[str] | None = None) -> int:
    parser = make_parser()
    options = parser.parse_args(args)
    try:
        if options.command == "validate":
            profile = load_deployment_profile(options.profile)
            summary = profile_summary(profile, options.mode)
            if options.format == "shell":
                print(_shell_summary(summary), end="")
            else:
                print(json.dumps(summary, indent=2))
        elif options.command == "materialize":
            path = materialize_deployment_profile(
                options.profile, options.mode, options.output_dir
            )
            print(f"Deployment manifest: {path}")
        elif options.command == "seal":
            path = seal_deployment_profile(options.profile, options.output)
            print(f"Sealed deployment profile: {path}")
        elif options.command == "set-goal":
            path = set_goal(
                options.profile,
                options.name,
                options.x_m,
                options.y_m,
                options.yaw_deg,
            )
            print(f"Saved mission goal '{options.name}' in {path}")
        elif options.command == "list-goals":
            goals = list_goals(options.profile)
            if options.format == "json":
                print(json.dumps(goals, indent=2))
            else:
                print(yaml.safe_dump(goals, sort_keys=False), end="")
        else:
            names = validate_mission(options.profile)
            print(f"Mission goals valid: {', '.join(names)}")
    except DeploymentProfileError as error:
        print(f"deployment profile error: {error}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
