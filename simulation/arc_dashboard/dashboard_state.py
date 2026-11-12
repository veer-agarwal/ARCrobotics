"""Dashboard-shaped state, from the latest simulation messages. Pure Python, no
ROS and no numpy, so it is unit-tested on the host (tests/unit/test_dashboard_state.py).

dashboard_bridge.py (the ROS side) stores the latest message of each topic
here; snapshot() turns them into what the dashboard draws, in the world
(arena) frame, metres and radians:

  sentry    truth: x, y, yaw from /robot/odometry (the world pose: odom is the
            arena frame), and the gimbal's world yaw from TF odom -> pitch_link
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
