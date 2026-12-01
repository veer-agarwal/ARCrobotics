"""Dashboard-shaped state, from the latest simulation messages. Pure Python, no
ROS and no numpy, so it is unit-tested on the host (tests/unit/test_dashboard_state.py).

dashboard_bridge.py (the ROS side) stores the latest message of each topic
here; snapshot() turns them into what the dashboard draws, in the world
(arena) frame, metres and radians:

  sentry    truth: x, y, yaw from /robot/odometry (the world pose: odom is the
            arena frame, except on a saved map, where the bridge moves it into the
            map frame first), and the gimbal's world yaw from TF world -> pitch_link
  opponent  truth: centre = mean of the four plate positions, heading = plate
            0's outward facing (as check_robot_target.py does); each plate's
            position, facing, and whether the ideal detector sees it
  estimate  CV_Detection's processor/target and tracker/target, converted from
            gimbal_inertial (or the camera optical frame) to the world with the
            camera pose: the same conventions as aim_metrics.py and
            aim_truth_eval.py (geometry.py, "Frames"). Estimate, not truth.
  aim       aim_solution (has_solution, yaw, pitch, suggest_fire) and the world
            ray the gimbal points along
  trails    the last TRAIL_S simulation seconds of both robots, every TRAIL_DT_S

Truth and estimate are kept apart in the output on purpose: the page draws
them differently and labels them.
"""
import math
import os
from collections import deque, namedtuple

TRAIL_S = 20.0
TRAIL_DT_S = 0.2
# v_world = WORLD_TO_INERTIAL^T v_inertial (geometry.py): x_w = z_i, y_w = -x_i, z_w = -y_i.
CAMERA_OFFSET_M = (0.05, 0.0, 0.06)     # the camera mount on pitch_link (gt_armor_detector default)


def quat_to_matrix(x, y, z, w):
    return [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]


def yaw_of_quat(x, y, z, w):
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def mat_vec(m, v):
    return [sum(m[i][k] * v[k] for k in range(3)) for i in range(3)]


def inertial_to_world(v):
    """A gimbal_inertial vector in world axes (rotation only)."""
    return [v[2], -v[0], -v[1]]


def optical_to_world(r_world_from_link, v):
    """A camera-optical vector (x right, y down, z forward) in world axes, for a
    camera aligned with the link (x forward, y left, z up)."""
    link = [v[2], -v[0], -v[1]]
    return mat_vec(r_world_from_link, link)


# geometry.WORLD_TO_INERTIAL (and LINK_TO_OPTICAL): x_i = -y_w, y_i = -z_w, z_i = x_w.
M = [[0.0, -1.0, 0.0], [0.0, 0.0, -1.0], [1.0, 0.0, 0.0]]


def mat_mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def transpose(a):
    return [[a[j][i] for j in range(3)] for i in range(3)]


def attitude_of_link(r_world_from_link):
    """geometry.attitude_of_link, in pure Python: the (yaw, pitch) the gimbal IMU
    reports for this link (+yaw right, +pitch up, radians)."""
    r = mat_mul(M, mat_mul(r_world_from_link, transpose(M)))
    pitch = math.asin(max(-1.0, min(1.0, -r[1][2])))
    yaw = math.atan2(r[0][2], r[2][2])
    return yaw, pitch


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def _round(v, digits=3):
    return None if v is None else round(v, digits)


# ---- the camera views: the detector's own pinhole and the one the POV image is rendered with ------
# Both sit at CAMERA_OFFSET_M on pitch_link and look along it, so a pixel of one is a pixel of the
# other scaled about the principal point; no depth is needed.
Pinhole = namedtuple('Pinhole', 'width height fx fy cx cy')
_HERE = os.path.dirname(os.path.abspath(__file__))
DETECTOR_CAMERA_YAML = os.path.join(_HERE, '..', 'sentry_autoaim_sim', 'config', 'camera.yaml')
PLATE_MODEL_SDF = os.path.join(_HERE, '..', 'sentry_sim', 'models', 'armor_plate', 'model.sdf')
# A box is drawn on a frame only when its detection is this close to the frame in simulation time:
# two frames of the 30 Hz camera. Older than that, nothing is drawn rather than a box in the wrong place.
POV_MATCH_S = 2.0 / 30.0
OPTICAL_IN_LINK = (-0.5, 0.5, -0.5, 0.5)       # the camera optical axes in pitch_link, as a quaternion (x, y, z, w)


def load_pinhole(path=DETECTOR_CAMERA_YAML):
    """The detector's camera (the camera_intrinsics block gt_armor_detector.py loads)."""
    import yaml
    with open(path, encoding='utf-8') as handle:
        c = yaml.safe_load(handle)['camera_intrinsics']
    return Pinhole(int(c['width']), int(c['height']), float(c['fx']), float(c['fy']), float(c['cx']), float(c['cy']))


def plate_geometry(path=PLATE_MODEL_SDF):
    """From the armor plate model: the body's (width, height) and the four light-bar keypoints the
    detector reports, in the plate frame (x right, y down, z into the robot), in the detector's order."""
    import xml.etree.ElementTree as ET
    size, bars = None, {}
    for visual in ET.parse(path).getroot().iter('visual'):
        name, box = visual.get('name', ''), visual.findtext('geometry/box/size')
        if name == 'plate_body_v':
            size = tuple(float(v) for v in box.split()[:2])
        elif name in ('bar_left_v', 'bar_right_v'):
            bars[name] = (float(visual.findtext('pose').split()[0]), float(box.split()[1]))
    (xl, hl), (xr, hr) = bars['bar_left_v'], bars['bar_right_v']
    return {'body': size, 'keypoints': [(xl, hl / 2, 0.0), (xl, -hl / 2, 0.0), (xr, -hr / 2, 0.0), (xr, hr / 2, 0.0)]}


def rescale_pixel(u, v, source, target):
    """The pixel of `target` that sees what pixel (u, v) of `source` sees: same place, same axis."""
    return (target.cx + (u - source.cx) * target.fx / source.fx,
            target.cy + (v - source.cy) * target.fy / source.fy)


def project(points, camera, near=0.05):
    """Pixels of camera-optical points (x right, y down, z forward), or None when any of them is
    behind the camera or nearer than `near`: such a shape has no box."""
    if any(p[2] < near for p in points):
        return None
    return [(camera.cx + camera.fx * p[0] / p[2], camera.cy + camera.fy * p[1] / p[2]) for p in points]


def pixel_box(pixels, camera):
    """[x1, y1, x2, y2] around the pixels, clipped to the image; None when none of it is in the image."""
    if not pixels:
        return None
    x1, y1 = min(p[0] for p in pixels), min(p[1] for p in pixels)
    x2, y2 = max(p[0] for p in pixels), max(p[1] for p in pixels)
    if x2 <= 0 or y2 <= 0 or x1 >= camera.width or y1 >= camera.height:
        return None
    return [_round(max(x1, 0.0), 1), _round(max(y1, 0.0), 1),
            _round(min(x2, float(camera.width)), 1), _round(min(y2, float(camera.height)), 1)]


def world_to_optical(camera_position, r_world_from_link, point):
    """A world point in the camera optical frame of a camera aligned with the link."""
    d = mat_vec(transpose(r_world_from_link), [point[i] - camera_position[i] for i in range(3)])
    return [-d[1], -d[2], d[0]]


def quat_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz)


def pose_in(frame, pose):
    """`pose` (x, y, z, qx, qy, qz, qw) given in a frame, in that frame's parent; `frame` is the
    frame's own pose in the parent. On a saved map the odometry starts again at the spawn point
    while the arena (map) frame does not, so the robot's odom pose is moved by odom's pose in the
    map before the dashboard draws it."""
    p = mat_vec(quat_to_matrix(*frame[3:]), pose[:3])
    return (frame[0] + p[0], frame[1] + p[1], frame[2] + p[2]) + tuple(quat_mul(frame[3:], pose[3:]))


def pose_between(history, stamp):
    """The pose at `stamp` from (stamp, (x, y, z, qx, qy, qz, qw)) samples in time order: interpolated
    between the two around it, the nearest one at the ends, None without samples."""
    if not history:
        return None
    before = after = None
    for sample in reversed(history):            # the frame is near the newest end
        if sample[0] > stamp:
            after = sample
        else:
            before = sample
            break
    if before is None or after is None:
        return (before or after)[1]
    t = (stamp - before[0]) / (after[0] - before[0])
    a, b = before[1], after[1]
    sign = 1.0 if sum(a[i] * b[i] for i in range(3, 7)) >= 0 else -1.0     # the short way round
    q = [a[i] + t * (sign * b[i] - a[i]) for i in range(3, 7)]
    norm = math.sqrt(sum(v * v for v in q)) or 1.0
    return tuple(a[i] + t * (b[i] - a[i]) for i in range(3)) + tuple(v / norm for v in q)


def overlap(a, b):
    """Intersection over union of two [x1, y1, x2, y2] boxes."""
    w, h = min(a[2], b[2]) - max(a[0], b[0]), min(a[3], b[3]) - max(a[1], b[1])
    if w <= 0 or h <= 0:
        return 0.0
    area = lambda r: (r[2] - r[0]) * (r[3] - r[1])      # noqa: E731
    return w * h / (area(a) + area(b) - w * h)


# action_msgs/GoalStatus codes, in the dashboard's words.
GOAL_STATUS = {1: 'accepted', 2: 'accepted', 3: 'canceling', 4: 'arrived', 5: 'canceled', 6: 'failed'}
# Nav2 can report a goal succeeded when a newer goal replaced an almost-finished one (seen live with
# goals sent about a second apart). "Arrived" is only said when the robot is this close to the goal.
ARRIVAL_SLACK_M = 0.5


class State:
    """Latest values; the ROS callbacks write, snapshot() reads."""

    def __init__(self, plate_count=4):
        self.sim_time = None
        self.sentry_pose = None          # (x, y, z, qx, qy, qz, qw)
        self.sentry_twist = None         # (vx, vy, wz), body frame
        self.link = None                 # (tx, ty, tz, qx, qy, qz, qw) odom -> pitch_link
        self.plates = [None] * plate_count   # (x, y, z, qx, qy, qz, qw)
        self.plate_visible = None        # bool, any plate passes the ideal detector's gate
        self.armors = None               # number of armors in the last detector/armors
        self.processor = None            # dict, see set_target
        self.tracker = None
        self.aim = None                  # dict
        self.gimbal = None               # (yaw, pitch) gimbal/attitude
        self.autonomy = {'enabled': False, 'localization': '', 'mission': '', 'map_cells': 0,
                         'goal': None}
        # For the POV overlay and the RViz markers: what the detector published, kept by its stamp.
        self.detections = deque(maxlen=64)       # (stamp s, [armor dict]) as /detector/armors carried them
        self.tracker_picks = deque(maxlen=64)    # the observations the tracker selected: stamp, bbox, track_id
        self.detector_camera = None              # Pinhole of the detector's image (config/camera.yaml)
        self.pov_camera = None                   # Pinhole of /camera/image (/camera/camera_info)
        # (stamp s, pose): the plates publish at about 160 Hz, so this is a second and a half of them.
        self.plate_history = [deque(maxlen=256) for _ in range(plate_count)]
        self.plate_model = None                  # plate_geometry(), for the true outline and the markers
        self.shooting = {'enabled': False, 'firing': False, 'shots': 0, 'impacts': []}
        self.camera_frames = 0
        self.trails = {'sentry': [], 'opponent': []}
        self._last_trail = None

    # ---- the operator's navigation goal --------------------------------
    # What Nav2 says about the goal the dashboard last sent, so the page never
    # shows a goal as accepted or reached on its own guess.
    def goal_sent(self, x, y, sim_time):
        previous = self.autonomy['goal']
        self.autonomy['goal'] = {'seq': (previous['seq'] if previous else 0) + 1, 'x': _round(x), 'y': _round(y),
                                 'sent_sim_time': _round(sim_time, 3), 'status': 'sent'}
        return self.autonomy['goal']['seq']

    def goal_statuses(self, entries):
        """entries: (acceptance stamp in sim seconds, action_msgs GoalStatus code) of Nav2's
        NavigateToPose goals. The newest one accepted since the dashboard's goal was sent
        is that goal, or a later one that replaced it."""
        goal = self.autonomy['goal']
        ours = [entry for entry in entries if goal and entry[0] >= goal['sent_sim_time']]
        if ours:
            word = GOAL_STATUS.get(max(ours)[1], 'unknown')
            pose = self.sentry_pose
            if (word == 'arrived' and pose is not None
                    and math.hypot(goal['x'] - pose[0], goal['y'] - pose[1]) > ARRIVAL_SLACK_M):
                word = 'short'
            goal['status'] = word

    # ---- detections, for the POV overlay and RViz ------------------------
    def add_detection(self, stamp, armors):
        """One /detector/armors message. armors: dicts with bbox [x1, y1, x2, y2] and corners
        [(u, v) x 4] in the detector's pixels, confidence, number, and position / orientation of
        pose_camera (None without a pose)."""
        self.armors = len(armors)
        self.detections.append((stamp, list(armors)))

    def set_tracker_pick(self, has_target, stamp, bbox, track_id, coasting=False):
        """One /tracker/target message: which observation the tracker selected, by that observation's stamp."""
        if has_target:
            self.tracker_picks.append({'stamp': stamp, 'bbox': list(bbox), 'track_id': track_id,
                                       'coasting': bool(coasting)})
        else:
            self.tracker_picks.clear()

    def add_plate(self, index, stamp, pose):
        self.plates[index] = pose
        history = self.plate_history[index]
        if not history or stamp > history[-1][0]:
            history.append((stamp, pose))

    def detection_near(self, stamp, tolerance=POV_MATCH_S):
        """(stamp, armors) of the detection closest to `stamp`, or None when none is within tolerance."""
        best = min(self.detections, key=lambda d: abs(d[0] - stamp), default=None)
        return best if best is not None and abs(best[0] - stamp) <= tolerance else None

    def detection_at(self, stamp, tolerance=POV_MATCH_S):
        """(stamp of the nearest detection, armors as they stood at `stamp`), or None.

        The detector samples the plates out of step with the camera (here, half a frame), so a
        frame usually falls between two detections. An armor that is in both of them is placed
        between its two boxes by time; one that is in only the nearer detection is left as that
        detection has it. Nothing is made up past the detections: with only one side within
        tolerance, that one is used as it is."""
        near = self.detection_near(stamp, tolerance)
        if near is None:
            return None
        other = None
        for found in self.detections:
            if (found[0] - stamp) * (near[0] - stamp) < 0 and abs(found[0] - stamp) <= tolerance:
                if other is None or abs(found[0] - stamp) < abs(other[0] - stamp):
                    other = found
        if other is None:
            return near
        t = (stamp - near[0]) / (other[0] - near[0])              # 0 at the nearer detection, at most 0.5
        mix = lambda a, b: a + t * (b - a)                        # noqa: E731
        centre = lambda a: ((a['bbox'][0] + a['bbox'][2]) / 2.0, (a['bbox'][1] + a['bbox'][3]) / 2.0)   # noqa: E731
        armors, free = [], list(other[1])
        for armor in near[1]:
            cx, cy = centre(armor)
            twin = min(free, key=lambda a: math.hypot(centre(a)[0] - cx, centre(a)[1] - cy), default=None)
            # The same plate one detection apart is close by; a plate that turned into view has no twin.
            if twin is None or math.hypot(centre(twin)[0] - cx, centre(twin)[1] - cy) > 2.0 * (armor['bbox'][2] - armor['bbox'][0] + 8):
                armors.append(armor)
                continue
            free.remove(twin)
            placed = dict(armor, bbox=[mix(a, b) for a, b in zip(armor['bbox'], twin['bbox'])], between=True)
            if len(armor.get('corners') or []) == len(twin.get('corners') or []):
                placed['corners'] = [(mix(a[0], b[0]), mix(a[1], b[1])) for a, b in zip(armor['corners'], twin['corners'])]
            armors.append(placed)
        return near[0], armors

    def _aimed(self, stamp, armors):
        """Index of the armor the tracker selected, or None: its own copy of that observation's box."""
        # The tracker answers a detection a little after it; its pick for this stamp, or the nearest one.
        pick = min(self.tracker_picks, key=lambda p: abs(p['stamp'] - stamp), default=None)
        if pick is None or not armors or abs(pick['stamp'] - stamp) > POV_MATCH_S:
            return None
        scores = [overlap(a['bbox'], pick['bbox']) for a in armors]
        best = max(range(len(armors)), key=scores.__getitem__)
        return best if scores[best] >= 0.5 else None

    def true_plates(self, stamp, camera_pose):
        """The simulator's plates at `stamp`, as the POV camera would see their light-bar keypoints:
        the same shape the detector reports, from the truth. Only plates that face the camera."""
        if self.pov_camera is None or self.plate_model is None or camera_pose is None:
            return []
        position, r_link = camera_pose
        out = []
        for index, history in enumerate(self.plate_history):
            pose = pose_between(history, stamp)
            if pose is None:
                continue
            r = quat_to_matrix(*pose[3:])
            towards_camera = [position[i] - pose[i] for i in range(3)]
            if sum(-r[i][2] * towards_camera[i] for i in range(3)) <= 0:     # outward is plate -z
                continue
            world = [[pose[i] + sum(r[i][k] * point[k] for k in range(3)) for i in range(3)]
                     for point in self.plate_model['keypoints']]
            pixels = project([world_to_optical(position, r_link, w) for w in world], self.pov_camera)
            box = pixel_box(pixels, self.pov_camera) if pixels else None
            if box:
                out.append({'plate': index, 'box': box})
        return out

    def pov_overlay(self, frame_stamp, camera_pose=None):
        """What to draw over the POV frame taken at `frame_stamp`: the detector's boxes for that
        frame in the POV image's pixels, and the true plates. Sent with the frame itself."""
        pov, detector = self.pov_camera, self.detector_camera
        out = {'stamp': _round(frame_stamp, 3), 'boxes': [], 'truth': [], 'note': ''}
        if pov is None or detector is None:
            out['note'] = 'waiting for the camera calibration'
            return out
        out.update(w=pov.width, h=pov.height, truth=self.true_plates(frame_stamp, camera_pose))
        found = self.detection_at(frame_stamp)
        if found is None:
            newest = self.detections[-1][0] if self.detections else None
            out['note'] = ('no detection yet' if newest is None else
                           f'no detection for this frame (the nearest is {abs(newest - frame_stamp) * 1000:.0f} ms away)')
            return out
        stamp, armors = found
        aimed = self._aimed(stamp, self.detection_near(frame_stamp)[1])
        out['lag_ms'] = _round((frame_stamp - stamp) * 1000, 1)
        out['between'] = any(a.get('between') for a in armors)
        for index, armor in enumerate(armors):
            corners = [rescale_pixel(u, v, detector, pov) for u, v in
                       [(armor['bbox'][0], armor['bbox'][1]), (armor['bbox'][2], armor['bbox'][3])]]
            box = pixel_box(corners, pov)
            if box is None:
                continue
            out['boxes'].append({
                'box': box, 'points': [[_round(c, 1) for c in rescale_pixel(u, v, detector, pov)]
                                       for u, v in armor.get('corners') or []],
                'confidence': _round(armor.get('confidence'), 2), 'number': armor.get('number'),
                'aimed': index == aimed})
        return out

    def detection_markers(self):
        """The newest detection as outlines for RViz: each plate's body outline at the pose the
        detector solved, in pitch_link (the camera's mount; the detector's own frame is not in TF)."""
        if not self.detections or self.plate_model is None:
            return None
        stamp, armors = self.detections[-1]
        aimed = self._aimed(stamp, armors)
        w, h = self.plate_model['body']
        outline = [(-w / 2, -h / 2, 0.0), (w / 2, -h / 2, 0.0), (w / 2, h / 2, 0.0), (-w / 2, h / 2, 0.0),
                   (-w / 2, -h / 2, 0.0)]
        plates = []
        for index, armor in enumerate(armors):
            if not armor.get('position'):
                continue
            x, y, z = armor['position']
            number, confidence = armor.get('number'), armor.get('confidence')
            label = ' '.join(part for part in (
                'AIMED' if index == aimed else '', '' if number is None or number < 0 else f'#{number}',
                '' if confidence is None else f'{confidence:.2f}') if part)
            plates.append({'position': (CAMERA_OFFSET_M[0] + z, CAMERA_OFFSET_M[1] - x, CAMERA_OFFSET_M[2] - y),
                           'orientation': quat_mul(OPTICAL_IN_LINK, armor['orientation']),
                           'outline': outline, 'label': label, 'aimed': index == aimed})
        return {'stamp': stamp, 'frame': 'pitch_link', 'plates': plates}

    # ---- writers (ROS callbacks) --------------------------------------
    def set_target(self, which, frame_id, has_target, state, position, robot_center, tracking,
                   suggest_fire):
        setattr(self, which, {'frame_id': frame_id, 'has_target': has_target, 'state': state,
                              'position': position, 'robot_center': robot_center,
                              'tracking': tracking, 'suggest_fire': suggest_fire})

    # ---- derived values ----------------------------------------------
    def camera_pose(self):
        """(position, R_world_from_link) of the camera, or None without TF."""
        if self.link is None:
            return None
        tx, ty, tz, qx, qy, qz, qw = self.link
        r = quat_to_matrix(qx, qy, qz, qw)
        offset = mat_vec(r, CAMERA_OFFSET_M)
        return [tx + offset[0], ty + offset[1], tz + offset[2]], r

    def opponent(self):
        plates = [p for p in self.plates if p is not None]
        if len(plates) < len(self.plates):
            return None
        cx = sum(p[0] for p in plates) / len(plates)
        cy = sum(p[1] for p in plates) / len(plates)
        out = []
        for index, (x, y, z, qx, qy, qz, qw) in enumerate(plates):
            r = quat_to_matrix(qx, qy, qz, qw)
            # Plate frame +z points into the robot: outward is -z.
            facing = math.atan2(-r[1][2], -r[0][2])
            out.append({'index': index, 'x': _round(x), 'y': _round(y), 'z': _round(z),
                        'facing': _round(facing, 4)})
        return {'x': _round(cx), 'y': _round(cy), 'yaw': out[0]['facing'], 'plates': out}

    def _estimate(self, target):
        if not target or not target['has_target'] or target['position'] is None:
            return None
        camera = self.camera_pose()
        if camera is None:
            return None
        origin, r_link = camera
        if target['frame_id'] == 'gimbal_inertial':
            convert = inertial_to_world
        elif target['frame_id'] in ('camera_optical_frame', 'camera_optical'):
            def convert(v):
                return optical_to_world(r_link, v)
        else:
            return {'unsupported_frame': target['frame_id']}
        out = {'state': target['state'], 'tracking': target['tracking'],
               'suggest_fire': target['suggest_fire']}
        for key in ('position', 'robot_center'):
            v = target[key]
            if v is not None:
                w = convert(v)
                out[key] = {'x': _round(origin[0] + w[0]), 'y': _round(origin[1] + w[1]),
                            'z': _round(origin[2] + w[2])}
        return out

    def evaluation(self, opponent):
        """Production estimates against truth (evaluation only, never fed back):
        the tracked robot centre and target plate against the opponent's truth,
        and the reported gimbal attitude against the attitude TF gives."""
        out = {'target_center_error_m': None, 'target_plate_error_m': None,
               'gimbal_yaw_error_deg': None, 'gimbal_pitch_error_deg': None}
        estimate = self._estimate(self.processor)
        if opponent and estimate and not estimate.get('unsupported_frame'):
            centre = estimate.get('robot_center')
            if centre:
                out['target_center_error_m'] = _round(math.hypot(centre['x'] - opponent['x'],
                                                                 centre['y'] - opponent['y']), 4)
            plate = estimate.get('position')
            if plate:
                out['target_plate_error_m'] = _round(min(
                    math.dist((plate['x'], plate['y'], plate['z']), (p['x'], p['y'], p['z']))
                    for p in opponent['plates']), 4)
        if self.gimbal is not None and self.link is not None:
            r = quat_to_matrix(*self.link[3:])
            yaw, pitch = attitude_of_link(r)
            out['gimbal_yaw_error_deg'] = _round(math.degrees(wrap(self.gimbal[0] - yaw)), 4)
            out['gimbal_pitch_error_deg'] = _round(math.degrees(self.gimbal[1] - pitch), 4)
        return out

    def _trail_step(self, sentry, opponent):
        if self.sim_time is None:
            return
        if self._last_trail is not None and self.sim_time - self._last_trail < TRAIL_DT_S - 1e-6:
            if self.sim_time >= self._last_trail:
                return
            self.trails = {'sentry': [], 'opponent': []}     # simulation time went back
        self._last_trail = self.sim_time
        for name, robot in (('sentry', sentry), ('opponent', opponent)):
            if robot:
                trail = self.trails[name]
                trail.append([round(self.sim_time, 2), robot['x'], robot['y']])
                while trail and trail[0][0] < self.sim_time - TRAIL_S:
                    trail.pop(0)

    def snapshot(self):
        sentry = None
        if self.sentry_pose is not None:
            x, y, z, qx, qy, qz, qw = self.sentry_pose
            sentry = {'x': _round(x), 'y': _round(y), 'yaw': _round(yaw_of_quat(qx, qy, qz, qw), 4)}
            if self.sentry_twist is not None:
                sentry['speed'] = _round(math.hypot(self.sentry_twist[0], self.sentry_twist[1]), 2)
                sentry['yaw_rate'] = _round(self.sentry_twist[2], 3)
        camera = self.camera_pose()
        if sentry is not None and camera is not None:
            r = camera[1]
            sentry['gimbal_yaw'] = _round(math.atan2(r[1][0], r[0][0]), 4)
            sentry['camera'] = {'x': _round(camera[0][0]), 'y': _round(camera[0][1]),
                                'z': _round(camera[0][2])}
        opponent = self.opponent()
        self._trail_step(sentry, opponent)
        aim = dict(self.aim) if self.aim else None
        if aim is not None and camera is not None and aim.get('has_solution'):
            # The commanded ray: aim_solution yaw/pitch are gimbal_inertial
            # attitudes (+yaw right, +pitch up), attitude zero along world +x.
            yaw, pitch = aim['yaw'], aim['pitch']
            aim['ray_world_yaw'] = _round(-yaw, 4)
            aim['ray_world_pitch'] = _round(pitch, 4)
        return {
            'sim_time': _round(self.sim_time, 3),
            'truth': {'sentry': sentry, 'opponent': opponent},
            'estimate': {'processor': self._estimate(self.processor),
                         'tracker': self._estimate(self.tracker)},
            'detection': {'plate_visible': self.plate_visible, 'armors': self.armors},
            'aim': aim,
            'gimbal': None if self.gimbal is None else {
                'yaw': _round(self.gimbal[0], 4), 'pitch': _round(self.gimbal[1], 4)},
            'trails': {k: list(v) for k, v in self.trails.items()},
            'evaluation': self.evaluation(opponent),
            'camera_frames': self.camera_frames,
            'shooting': dict(self.shooting),
            'autonomy': dict(self.autonomy, goal=dict(self.autonomy['goal']) if self.autonomy['goal'] else None),
        }
