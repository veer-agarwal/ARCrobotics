"""Load the camera block (config/camera.yaml) and build the camera pose, for the detector, the metrics
and the Gazebo camera alike."""
import math

import numpy as np
import yaml

from sentry_autoaim_sim import geometry as g


def load_camera_config(path):
    """(Intrinsics, max_range_m, max_view_angle_rad) from config/camera.yaml."""
    with open(path, encoding='utf-8') as f:
        data = yaml.safe_load(f)
    c = data['camera_intrinsics']
    gate = data.get('detection_gate', {})
    return (g.Intrinsics(c['width'], c['height'], c['fx'], c['fy'], c['cx'], c['cy']),
            float(gate.get('max_range_m', 8.0)), math.radians(float(gate.get('max_view_angle_deg', 75.0))))


def parse_camera_pose(text):
    """camera_pose 'x y z yaw' (world, metres / radians; zero pitch and roll) -> (position, R_world_optical)."""
    values = [float(v) for v in text.split()]
    if len(values) != 4:
        raise ValueError(f"camera_pose must be 'x y z yaw', got {text!r}")
    x, y, z, yaw = values
    return np.array([x, y, z]), g.camera_rotation_in_world(g.rot_z(yaw))
