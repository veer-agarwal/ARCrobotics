#!/usr/bin/env python3
"""Convert a project XYZ PCD into a Nav2 trinary occupancy map."""

import argparse
import math
import os
from pathlib import Path

import numpy as np
import yaml


def parse_arguments():
    parser = argparse.ArgumentParser(
        description="Convert source_cloud.pcd into a Nav2 PGM and YAML map."
    )
    parser.add_argument("--input", required=True, type=Path)
    parser.add_argument("--output-image", required=True, type=Path)
    parser.add_argument("--output-yaml", required=True, type=Path)
    parser.add_argument("--config", required=True, type=Path)
    return parser.parse_args()


def load_settings(path):
    with path.open("r", encoding="utf-8") as stream:
        document = yaml.safe_load(stream)

    if not isinstance(document, dict) or not isinstance(
        document.get("map_generation"), dict
    ):
        raise ValueError("config must contain a map_generation mapping")

    settings = document["map_generation"]
    required = ("resolution", "min_height", "max_height", "padding", "max_cells")
    missing = [key for key in required if key not in settings]
    if missing:
        raise ValueError(f"config is missing: {', '.join(missing)}")

    values = {
        "resolution": float(settings["resolution"]),
        "min_height": float(settings["min_height"]),
        "max_height": float(settings["max_height"]),
        "padding": float(settings["padding"]),
        "max_cells": int(settings["max_cells"]),
    }
    for key in ("resolution", "min_height", "max_height", "padding"):
        if not math.isfinite(values[key]):
            raise ValueError(f"{key} must be finite")
    if values["resolution"] <= 0.0:
        raise ValueError("resolution must be greater than zero")
    if values["min_height"] > values["max_height"]:
        raise ValueError("min_height must not exceed max_height")
    if values["padding"] < 0.0:
        raise ValueError("padding must not be negative")
    if values["max_cells"] < 1:
        raise ValueError("max_cells must be positive")
    return values


def load_xyz_pcd(path):
    header = {}
    with path.open("rb") as stream:
        while True:
            line = stream.readline()
            if not line:
                raise ValueError("PCD header does not contain a DATA line")
            try:
                text = line.decode("ascii").strip()
            except UnicodeDecodeError as error:
                raise ValueError("PCD header is not ASCII") from error
            if not text or text.startswith("#"):
                continue
            fields = text.split()
            header[fields[0].upper()] = fields[1:]
            if fields[0].upper() == "DATA":
                payload = stream.read()
                break

    expected_header = {
        "FIELDS": ["x", "y", "z"],
        "SIZE": ["4", "4", "4"],
        "TYPE": ["F", "F", "F"],
        "COUNT": ["1", "1", "1"],
        "DATA": ["binary"],
    }
    for key, expected in expected_header.items():
        if header.get(key) != expected:
            raise ValueError(
                f"unsupported PCD {key}: expected {' '.join(expected)}"
            )

    try:
        point_count = int(header["POINTS"][0])
    except (KeyError, IndexError, ValueError) as error:
        raise ValueError("PCD POINTS value is missing or invalid") from error
    expected_bytes = point_count * 3 * np.dtype("<f4").itemsize
    if len(payload) != expected_bytes:
        raise ValueError(
            f"PCD payload has {len(payload)} bytes; expected {expected_bytes}"
        )

    points = np.frombuffer(payload, dtype="<f4").reshape((-1, 3))
    points = points[np.isfinite(points).all(axis=1)]
    if points.shape[0] == 0:
        raise ValueError("PCD does not contain a finite XYZ point")
    return points


def create_grid(points, settings):
    min_height = settings["min_height"]
    max_height = settings["max_height"]
    obstacle_mask = (points[:, 2] >= min_height) & (points[:, 2] <= max_height)
    obstacle_points = points[obstacle_mask]
    if obstacle_points.shape[0] == 0:
        raise ValueError(
            "no point is inside the configured obstacle height band; "
            "adjust min_height and max_height"
        )

    padding = settings["padding"]
    resolution = settings["resolution"]
    min_x = float(np.min(obstacle_points[:, 0])) - padding
    max_x = float(np.max(obstacle_points[:, 0])) + padding
    min_y = float(np.min(obstacle_points[:, 1])) - padding
    max_y = float(np.max(obstacle_points[:, 1])) + padding
    width = math.floor((max_x - min_x) / resolution) + 1
    height = math.floor((max_y - min_y) / resolution) + 1
    cell_count = width * height
    if cell_count > settings["max_cells"]:
        raise ValueError(
            f"map needs {cell_count} cells, above the {settings['max_cells']} limit; "
            "check for SLAM drift or increase the configured resolution"
        )

    grid_x = np.floor((points[:, 0] - min_x) / resolution).astype(np.int64)
    grid_y = np.floor((points[:, 1] - min_y) / resolution).astype(np.int64)
    inside = (
        (grid_x >= 0) & (grid_x < width) & (grid_y >= 0) & (grid_y < height)
    )

    observed = np.zeros((height, width), dtype=bool)
    observed[grid_y[inside], grid_x[inside]] = True

    occupied = np.zeros((height, width), dtype=bool)
    occupied_inside = inside & obstacle_mask
    occupied[grid_y[occupied_inside], grid_x[occupied_inside]] = True

    # ROS map_server uses 0 for occupied, 254 for free, and 205 for unknown.
    image = np.full((height, width), 205, dtype=np.uint8)
    image[observed] = 254
    image[occupied] = 0
    return image, (min_x, min_y), int(np.count_nonzero(occupied))


def atomic_write(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary_path = path.with_suffix(path.suffix + ".tmp")
    with temporary_path.open("wb") as stream:
        stream.write(data)
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(temporary_path, path)


def write_map(image, origin, settings, image_path, yaml_path):
    # PGM rows start at the top. Occupancy-grid rows start at the minimum Y.
    raster = np.flipud(image)
    header = (
        "P5\n"
        "# Generated from the paired Odin1 map cloud\n"
        f"{image.shape[1]} {image.shape[0]}\n"
        "255\n"
    )
    atomic_write(image_path, header.encode("ascii") + raster.tobytes())

    map_document = {
        "image": image_path.name,
        "mode": "trinary",
        "resolution": settings["resolution"],
        "origin": [origin[0], origin[1], 0.0],
        "negate": 0,
        "occupied_thresh": 0.65,
        "free_thresh": 0.25,
    }
    yaml_text = yaml.safe_dump(map_document, sort_keys=False)
    atomic_write(yaml_path, yaml_text.encode("utf-8"))


def main():
    arguments = parse_arguments()
    if arguments.output_image.resolve() == arguments.output_yaml.resolve():
        raise ValueError("image and YAML outputs must be different files")

    settings = load_settings(arguments.config)
    points = load_xyz_pcd(arguments.input)
    image, origin, occupied_cells = create_grid(points, settings)
    write_map(
        image,
        origin,
        settings,
        arguments.output_image,
        arguments.output_yaml,
    )
    print(
        f"Created {image.shape[1]} x {image.shape[0]} map at "
        f"{settings['resolution']:.3f} m/cell from {points.shape[0]} points "
        f"({occupied_cells} occupied cells)."
    )


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, yaml.YAMLError) as error:
        raise SystemExit(f"Map conversion failed: {error}") from error
