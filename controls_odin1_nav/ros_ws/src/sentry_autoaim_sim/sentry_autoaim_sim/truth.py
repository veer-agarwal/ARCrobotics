"""Armor-panel ground truth from Gazebo, and the aim error measured against it.

Gazebo already knows exactly where every armor panel is. This module turns that into panel records
and into numbers, with no ROS and no Gazebo imports, so every rule here is unit-tested
(test/test_truth.py). The nodes around it are thin:

  armor_truth_publisher.py   Gazebo plate pose -> panel records -> vision_msgs/Detection3DArray
                             on PANEL_TRUTH_TOPIC
  aim_truth_eval.py          production aim_solution + panel records -> angular error, miss distance
                             in metres, range error, which panel was selected

Frames and conventions follow the rest of the package:
  * a panel's pose is the pose Gazebo publishes for the plate link, which is CV_Detection's plate
    frame: x right, y down, +z INTO the robot, origin at the centre of the front face. The outward
    normal is therefore -R[:, 2] (`panel_normal`).
  * poses are in the simulation world frame, which the launch publishes as `odom`.
  * times are simulation seconds, taken from the message that carried the pose. Nothing here reads a
    wall clock.

A panel record is a plain dict so it can be logged, compared and serialised without a ROS type:
  key           stable unique id, '<robot>/armor_<index>'
  robot         model name in Gazebo, e.g. 'aim_target'
  index         panel index on that robot, 0-based
  team          'red' | 'blue' | '' when unknown
  armor_number  the number painted on the plate (armor_number in CV_Detection's Armor), 0 if unknown
  class_id      '<team>:<armor_number>', the class string the truth message carries
  position      (3,) world position of the panel origin
  rotation      (3, 3) world rotation of the panel frame
  size          (width, height, thickness) of the plate body, metres
  stamp         simulation time of the pose, seconds
"""
import math

import numpy as np
import xml.etree.ElementTree as ET

from sentry_autoaim_sim import geometry as g

# One topic for every robot's panels, as an array. Adding robots or panels adds entries, never fields.
PANEL_TRUTH_TOPIC = '/sim/armor_truth'
DEFAULT_ROBOT = 'aim_target'


def plate_panel_size(model_sdf_path):
    """(width, height, thickness) of the armor_plate body box, from the model file."""
    root = ET.parse(model_sdf_path).getroot()
    for visual in root.iter('visual'):
        if visual.get('name') == 'plate_body_v':
            return tuple(float(v) for v in visual.find('geometry/box/size').text.split())
    raise ValueError(f'plate_body_v not found in {model_sdf_path}')


def panel_record(position, rotation, size, stamp, robot=DEFAULT_ROBOT, index=0, team='',
                 armor_number=0):
    """One panel record (see the module docstring) from a plate pose Gazebo published."""
    return {
        'key': f'{robot}/armor_{int(index)}',
        'robot': robot,
        'index': int(index),
        'team': team,
        'armor_number': int(armor_number),
        'class_id': f'{team}:{int(armor_number)}',
        'position': np.asarray(position, dtype=float),
        'rotation': np.asarray(rotation, dtype=float),
        'size': tuple(float(v) for v in size),
        'stamp': float(stamp),
    }


def panel_normal(rotation):
    """Outward normal of a panel: the plate frame's +z points INTO the robot."""
    return -np.asarray(rotation, dtype=float)[:, 2]


def line_of_sight(origin, yaw, pitch, flight_time=0.0, gravity_comp=False, range_m=None,
                  gravity=g.GRAVITY):
    """Unit vector the solver actually aimed along, in the world frame.

    `yaw`/`pitch` are the commanded gimbal angles (radians, CV_Detection's gimbal_inertial
    convention). When the solver compensated gravity it raised its aim point by 0.5 g t^2 at the
    target's range; taking that back out gives the line of sight it meant, which is what an angular
    error against the true panel centre should be measured from. `range_m` is the distance to use for
    that correction (the true range; None keeps the raised aim).

    aim_metrics.py scores runs with the same correction inline. Keep the two in step; this is the
    version to migrate to.
    """
    direction = g.direction_from_attitude(yaw, pitch)
    if not gravity_comp or not range_m:
        return direction
    point = np.asarray(origin, dtype=float) + direction * float(range_m)
    point[2] -= 0.5 * gravity * flight_time * flight_time
    delta = point - np.asarray(origin, dtype=float)
    norm = float(np.linalg.norm(delta))
    return direction if norm < 1e-12 else delta / norm


def aim_truth_error(origin, direction, panel):
    """How far a commanded ray is from a panel's ground truth.

    Returns angle_deg (between the ray and the direction to the panel centre), miss_m (distance from
    the panel centre to where the ray crosses the panel plane, in the plane), local_x / local_y (that
    crossing point in the panel frame), hit (inside the plate rectangle) and range_m (true distance to
    the centre). miss_m, local_x and local_y are nan when the ray never reaches the plane, which is
    what a ray pointing away from the panel does.
    """
    origin = np.asarray(origin, dtype=float)
    direction = np.asarray(direction, dtype=float)
    center = np.asarray(panel['position'], dtype=float)
    rotation = np.asarray(panel['rotation'], dtype=float)
    width, height = panel['size'][0], panel['size'][1]
    to_center = center - origin
    range_m = float(np.linalg.norm(to_center))
    result = {'angle_deg': math.degrees(g.angle_between(direction, to_center)), 'range_m': range_m,
              'miss_m': math.nan, 'local_x': math.nan, 'local_y': math.nan, 'hit': False}
    normal = rotation[:, 2]
    denominator = float(np.dot(direction, normal))
    if abs(denominator) < 1e-9:
        return result
    distance = float(np.dot(to_center, normal)) / denominator
    if distance <= 0.0:
        return result
    local = rotation.T @ (origin + distance * direction - center)
    result['local_x'], result['local_y'] = float(local[0]), float(local[1])
    result['miss_m'] = float(math.hypot(local[0], local[1]))
    result['hit'] = bool(abs(local[0]) <= width / 2.0 and abs(local[1]) <= height / 2.0)
    return result


def nearest_panel(origin, direction, panels):
    """Index into `panels` of the panel a ray points closest to, or None when `panels` is empty.

    "Closest" is the smallest angle between the ray and the direction to the panel centre, which is
    how a solver aiming at one panel of several can be compared with the one it selected.
    """
    if not panels:
        return None
    angles = [aim_truth_error(origin, direction, panel)['angle_deg'] for panel in panels]
    return int(np.argmin(angles))


def most_face_on_panel(origin, panels):
    """Index of the panel facing the camera most squarely (the one a detector sees best), or None."""
    if not panels:
        return None
    scores = []
    for panel in panels:
        to_camera = np.asarray(origin, dtype=float) - np.asarray(panel['position'], dtype=float)
        norm = float(np.linalg.norm(to_camera))
        scores.append(-1.0 if norm < 1e-9 else float(np.dot(panel_normal(panel['rotation']),
                                                            to_camera / norm)))
    return int(np.argmax(scores))


def interpolate(samples, t):
    """(rotation, position) at simulation time `t` from a time-ordered list of (t, rotation, position).

    The position is interpolated between the two samples around `t`; the rotation is the nearer
    sample's. Returns None when `t` is past the last sample, so a caller waits for truth to catch up
    instead of extrapolating. This is the convention aim_metrics.py uses, so the numbers compare.
    """
    if not samples or samples[-1][0] < t:
        return None
    after = next((i for i, s in enumerate(samples) if s[0] >= t), None)
    if after is None or after == 0:
        return samples[after or 0][1:]
    (ta, ra, pa), (tb, rb, pb) = samples[after - 1], samples[after]
    weight = 0.0 if tb <= ta else (t - ta) / (tb - ta)
    return (rb if weight >= 0.5 else ra), pa + weight * (pb - pa)
