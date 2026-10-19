"""Frames, target geometry, trajectories and ballistics shared by the auto-aim simulation nodes.

Frames
  world           Gazebo world = the sentry_sim "odom" frame (ROS axes: x forward, y left, z up).
  gimbal_inertial CV_Detection's tracking frame (yolo_cpp/include/yolo_cpp/aim_geometry.hpp): camera
                  optical axes (x right, y down, z forward) at controller attitude zero, origin at the
                  gimbal pivot, rotation only. Here attitude zero looks along world +x, so a world vector
                  v maps to M @ v with M = WORLD_TO_INERTIAL.
  camera optical  x right, y down, z along the barrel. On the robot the camera mount parameters are zero
                  (camera at the pivot, aligned with the barrel); the simulation does the same by default.

Attitude convention (cv_auto_aim_interfaces/msg/GimbalAttitude.msg): radians, +yaw right, +pitch up,
+roll clockwise, R_inertial_from_camera = Ry(yaw) @ Rx(pitch) @ Rz(roll) as in camera_to_inertial_rotation()
(yolo_cpp/src/aim_geometry.cpp).

Armor plate object frame (PnP model points in yolo_cpp/src/pnp_solver.cpp): corners at (+-w/2, +-h/2, 0),
x right and y down as seen by a camera facing the plate, +z pointing into the robot.
"""
import math

import numpy as np

GRAVITY = 9.80665

# v_inertial = WORLD_TO_INERTIAL @ v_world: x_i = -y_w, y_i = -z_w, z_i = x_w.
WORLD_TO_INERTIAL = np.array([[0.0, -1.0, 0.0],
                              [0.0, 0.0, -1.0],
                              [1.0, 0.0, 0.0]])
# A link frame (x forward, y left, z up) maps to optical axes the same way.
LINK_TO_OPTICAL = WORLD_TO_INERTIAL


def rot_x(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def camera_to_inertial_rotation(yaw, pitch, roll=0.0):
    """Same matrix as yolo_cpp camera_to_inertial_rotation()."""
    return rot_y(yaw) @ rot_x(pitch) @ rot_z(roll)


def attitude_from_rotation(r_inertial_from_camera):
    """Inverse of camera_to_inertial_rotation: (yaw, pitch, roll) with yaw in (-pi, pi]."""
    r = r_inertial_from_camera
    pitch = math.asin(max(-1.0, min(1.0, -r[1, 2])))
    yaw = math.atan2(r[0, 2], r[2, 2])
    roll = math.atan2(r[1, 0], r[1, 1])
    return yaw, pitch, roll


def camera_rotation_in_world(r_world_from_link):
    """R_world_from_optical for a camera aligned with a link (x forward along the barrel)."""
    return r_world_from_link @ LINK_TO_OPTICAL.T


def attitude_of_link(r_world_from_link):
    """Gimbal attitude (yaw, pitch, roll) that the IMU on this link reports, in gimbal_inertial terms."""
    r_inertial_from_camera = WORLD_TO_INERTIAL @ camera_rotation_in_world(r_world_from_link)
    return attitude_from_rotation(r_inertial_from_camera)


def quaternion_to_matrix(x, y, z, w):
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def matrix_to_quaternion(m):
    """(x, y, z, w) of a rotation matrix."""
    trace = m[0, 0] + m[1, 1] + m[2, 2]
    if trace > 0:
        s = 0.5 / math.sqrt(trace + 1.0)
        return ((m[2, 1] - m[1, 2]) * s, (m[0, 2] - m[2, 0]) * s, (m[1, 0] - m[0, 1]) * s, 0.25 / s)
    i = int(np.argmax([m[0, 0], m[1, 1], m[2, 2]]))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = 2.0 * math.sqrt(1.0 + m[i, i] - m[j, j] - m[k, k])
    q = [0.0, 0.0, 0.0, 0.0]
    q[i] = 0.25 * s
    q[j] = (m[j, i] + m[i, j]) / s
    q[k] = (m[k, i] + m[i, k]) / s
    q[3] = (m[k, j] - m[j, k]) / s
    return tuple(q)


def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


class Plate:
    """One armor plate in world coordinates."""

    __slots__ = ('index', 'center', 'normal', 'rotation', 'width', 'height')

    def __init__(self, index, center, normal, rotation, width, height):
        self.index = index
        self.center = center          # (3,) world position of the plate centre
        self.normal = normal          # (3,) outward unit normal
        self.rotation = rotation      # (3, 3) R_world_from_object (object +z into the robot)
        self.width = width
        self.height = height

    def corners(self):
        """World positions of the PnP model corners, in yolo_cpp make_armor_points() order."""
        hw, hh = self.width / 2.0, self.height / 2.0
        local = np.array([[-hw, hh, 0.0], [-hw, -hh, 0.0], [hw, -hh, 0.0], [hw, hh, 0.0]])
        return (self.rotation @ local.T).T + self.center


class TargetGeometry:
    """A robot with `count` armor plates around a vertical axis, like the real targets.

    Plates alternate between radius_a / radius_b and height 0 / height_offset_b (most robots are not
    perfectly round), and lean back by `tilt` so they face slightly upward.
    """

    def __init__(self, count=4, radius_a=0.26, radius_b=0.26, height_offset_b=0.0,
                 tilt=math.radians(15.0), width=0.135, height=0.055):
        self.count = int(count)
        self.radius_a = radius_a
        self.radius_b = radius_b
        self.height_offset_b = height_offset_b
        self.tilt = tilt
        self.width = width
        self.height = height

    def plates(self, x, y, z, yaw):
        """Plates of a target whose centre is (x, y, z) and whose body yaw is `yaw` (world, rad)."""
        result = []
        for i in range(self.count):
            angle = yaw + 2.0 * math.pi * i / self.count
            radius = self.radius_b if i % 2 else self.radius_a
            dz = self.height_offset_b if i % 2 else 0.0
            ca, sa = math.cos(angle), math.sin(angle)
            ct, st = math.cos(self.tilt), math.sin(self.tilt)
            normal = np.array([ca * ct, sa * ct, st])
            center = np.array([x + radius * ca, y + radius * sa, z + dz])
            z_obj = -normal
            down = np.array([0.0, 0.0, -1.0])
            y_obj = down - np.dot(down, z_obj) * z_obj
            y_obj /= np.linalg.norm(y_obj)
            x_obj = np.cross(y_obj, z_obj)
            rotation = np.column_stack([x_obj, y_obj, z_obj])
            result.append(Plate(i, center, normal, rotation, self.width, self.height))
        return result


class Trajectory:
    """Target centre and body yaw as a function of time, in the world frame.

    The target starts `distance` metres in front of the sentry (along the sentry's heading) at
    height `z`. "Lateral" is perpendicular to that line of sight.

    kinds
      static    stays put
      constant  constant lateral speed `speed`, reversing at +-`amplitude` (triangle wave)
      strafe    lateral sinusoid: amplitude `amplitude`, frequency `frequency` Hz
      circle    circle of radius `amplitude` through the start point, `frequency` revolutions/s
      spin      static centre, spinning at `spin_rate` (the spinning top)
      keyboard  starts like static; aim_target_driver.py then moves it from velocity commands
                (KeyboardTarget, /aim_target/cmd_vel)
    `spin_rate` (rad/s) adds body rotation to any kind.
    """

    KINDS = ('static', 'constant', 'strafe', 'circle', 'spin', 'keyboard')

    def __init__(self, kind, origin_x, origin_y, heading, distance=3.0, z=0.35, speed=1.0,
                 amplitude=1.0, frequency=0.5, spin_rate=0.0, yaw0=None):
        if kind not in self.KINDS:
            raise ValueError(f'trajectory must be one of {", ".join(self.KINDS)}, not {kind!r}')
        self.kind = kind
        self.speed = speed
        self.amplitude = amplitude
        self.frequency = frequency
        self.spin_rate = spin_rate
        self.z = z
        ch, sh = math.cos(heading), math.sin(heading)
        self.center0 = np.array([origin_x + distance * ch, origin_y + distance * sh])
        self.lateral = np.array([-sh, ch])
        # By default the target faces the sentry with plate 0.
        self.yaw0 = wrap_angle(heading + math.pi) if yaw0 is None else yaw0

    def state(self, t):
        """(x, y, z, yaw) at time t seconds after the start."""
        offset = np.zeros(2)
        if self.kind == 'constant' and self.amplitude > 0 and self.speed > 0:
            period = 4.0 * self.amplitude / self.speed
            phase = (t % period) / period
            s = 4.0 * phase if phase < 0.25 else (2.0 - 4.0 * phase if phase < 0.75 else 4.0 * phase - 4.0)
            offset = self.lateral * self.amplitude * s
        elif self.kind == 'strafe':
            offset = self.lateral * self.amplitude * math.sin(2.0 * math.pi * self.frequency * t)
        elif self.kind == 'circle':
            w = 2.0 * math.pi * self.frequency
            radial = -np.array([self.lateral[1], -self.lateral[0]])
            offset = self.amplitude * (math.cos(w * t) * radial + math.sin(w * t) * self.lateral) \
                - self.amplitude * radial
        x, y = self.center0 + offset
        return float(x), float(y), self.z, self.yaw0 + self.spin_rate * t


def visible(plate, camera_position, max_view_angle=math.radians(75.0)):
    """A plate is visible when its face points at the camera within max_view_angle."""
    to_camera = camera_position - plate.center
    distance = np.linalg.norm(to_camera)
    if distance < 1e-6:
        return False
    return float(np.dot(plate.normal, to_camera / distance)) > math.cos(max_view_angle)


def project(points_camera, fx, fy, cx, cy):
    """Pinhole projection of (N, 3) optical-frame points; None if any point is behind the camera."""
    z = points_camera[:, 2]
    if np.any(z <= 1e-3):
        return None
    return np.column_stack([fx * points_camera[:, 0] / z + cx, fy * points_camera[:, 1] / z + cy])


def direction_from_attitude(yaw, pitch):
    """World unit vector of the barrel for a gimbal_inertial attitude."""
    d_inertial = camera_to_inertial_rotation(yaw, pitch) @ np.array([0.0, 0.0, 1.0])
    return WORLD_TO_INERTIAL.T @ d_inertial


def ideal_aim(pivot, plate_at, bullet_speed, gravity=GRAVITY, iterations=8):
    """Yaw/pitch (gimbal_inertial) that hits a moving point, given plate_at(dt) -> world centre after dt.

    Exact target motion, no latency: the reference the real predictor is trying to reach.
    Returns (yaw, pitch, flight_time).
    """
    flight = 0.0
    aim_point = plate_at(0.0)
    for _ in range(iterations):
        target = plate_at(flight)
        rel = target - pivot
        flight = float(np.linalg.norm(rel)) / bullet_speed
        aim_point = target + np.array([0.0, 0.0, 0.5 * gravity * flight * flight])
    v_inertial = WORLD_TO_INERTIAL @ (aim_point - pivot)
    yaw = math.atan2(v_inertial[0], v_inertial[2])
    pitch = math.atan2(-v_inertial[1], math.hypot(v_inertial[0], v_inertial[2]))
    return yaw, pitch, flight


def angle_between(a, b):
    na, nb = np.linalg.norm(a), np.linalg.norm(b)
    if na < 1e-9 or nb < 1e-9:
        return math.pi
    return math.acos(max(-1.0, min(1.0, float(np.dot(a, b) / (na * nb)))))


def projectile_hits(pivot, direction, bullet_speed, plates_at, gravity=GRAVITY, max_time=1.0, step=0.002):
    """Fly a projectile from pivot along direction; return the index of the first plate it passes
    through (inside the plate rectangle), or None. plates_at(dt) -> list of Plate after dt seconds."""
    direction = direction / np.linalg.norm(direction)
    g = np.array([0.0, 0.0, -gravity])

    def position(t):
        return pivot + bullet_speed * t * direction + 0.5 * g * t * t

    # Only search around the flight time to the plates: (range +- 0.6 m) / speed.
    ranges = [float(np.linalg.norm(pl.center - pivot)) for pl in plates_at(0.0)]
    t = max(0.0, (min(ranges) - 0.6) / bullet_speed)
    end = min(max_time, (max(ranges) + 0.6) / bullet_speed)
    previous = None
    while t <= end:
        plates = plates_at(t)
        p = position(t)
        signs = [float(np.dot(pl.normal, p - pl.center)) for pl in plates]
        if previous is not None:
            for i, (s0, s1) in enumerate(zip(previous, signs)):
                if s0 > 0.0 >= s1:
                    plate = plates[i]
                    local = plate.rotation.T @ (p - plate.center)
                    if abs(local[0]) <= plate.width / 2.0 and abs(local[1]) <= plate.height / 2.0:
                        return plate.index
        previous = signs
        t += step
    return None


# ---- camera model and occlusion (fixed-camera auto-aim) ------------------------------------------------
class Intrinsics:
    """Pinhole camera: image size and fx, fy, cx, cy in pixels."""

    def __init__(self, width, height, fx, fy, cx, cy):
        self.width, self.height = int(width), int(height)
        self.fx, self.fy, self.cx, self.cy = float(fx), float(fy), float(cx), float(cy)

    def hfov(self):
        return 2.0 * math.atan(self.width / (2.0 * self.fx))

    def vfov(self):
        return 2.0 * math.atan(self.height / (2.0 * self.fy))

    def project(self, points_camera):
        return project(points_camera, self.fx, self.fy, self.cx, self.cy)

    def inside(self, pixels):
        return pixels is not None and bool(np.all((pixels[:, 0] >= 0) & (pixels[:, 0] < self.width)
                                                  & (pixels[:, 1] >= 0) & (pixels[:, 1] < self.height)))


class Box:
    """Oriented box (a collision box of the arena): centre, rotation (world from box), half sizes."""

    __slots__ = ('name', 'center', 'rotation', 'half')

    def __init__(self, name, center, rotation, half):
        self.name, self.center, self.rotation, self.half = name, center, rotation, half


def _pose_matrix(text):
    v = [float(x) for x in text.split()] + [0.0] * 6
    x, y, z, roll, pitch, yaw = v[:6]
    return np.array([x, y, z]), rot_z(yaw) @ rot_y(pitch) @ rot_x(roll)


def world_collision_boxes(world_sdf_path, skip_prefixes=('floor', 'tile')):
    """Collision boxes of the static models in a world SDF, in world coordinates. The floor and floor
    tiles are skipped: sight lines run above them."""
    import xml.etree.ElementTree as ET
    root = ET.parse(world_sdf_path).getroot()
    boxes = []
    for model in root.iter('model'):
        m_pos, m_rot = _pose_matrix(model.findtext('pose') or '')
        for link in model.findall('link'):
            l_pos, l_rot = _pose_matrix(link.findtext('pose') or '')
            for collision in link.findall('collision'):
                name = collision.get('name', '')
                size = collision.find('geometry/box/size')
                if size is None or name.startswith(skip_prefixes):
                    continue
                c_pos, c_rot = _pose_matrix(collision.findtext('pose') or '')
                rotation = m_rot @ l_rot @ c_rot
                center = m_pos + m_rot @ (l_pos + l_rot @ c_pos)
                half = np.array([float(s) for s in size.text.split()]) / 2.0
                boxes.append(Box(name, center, rotation, half))
    return boxes


def segment_blocker(boxes, start, end):
    """Name of the first box the segment start->end passes through, or None (slab test per box)."""
    for box in boxes:
        a = box.rotation.T @ (start - box.center)
        d = box.rotation.T @ (end - start)
        t0, t1 = 0.0, 1.0
        hit = True
        for i in range(3):
            if abs(d[i]) < 1e-12:
                if abs(a[i]) > box.half[i]:
                    hit = False
                    break
            else:
                ta, tb = (-box.half[i] - a[i]) / d[i], (box.half[i] - a[i]) / d[i]
                t0, t1 = max(t0, min(ta, tb)), min(t1, max(ta, tb))
                if t0 > t1:
                    hit = False
                    break
        if hit:
            return box.name
    return None


def detection_gate(keypoints_world, normal, camera_position, r_world_from_camera, intrinsics,
                   max_range_m, max_view_angle, boxes=()):
    """Why a plate would not be detected, or None if it would. keypoints_world: (4, 3) light-bar
    keypoints; normal: outward plate normal (toward a camera that sees its face)."""
    center = keypoints_world.mean(axis=0)
    to_camera = camera_position - center
    distance = float(np.linalg.norm(to_camera))
    if distance > max_range_m:
        return f'range {distance:.2f} m > {max_range_m:.2f} m'
    if float(np.dot(normal, to_camera / distance)) <= math.cos(max_view_angle):
        return 'facing away'
    pixels = intrinsics.project((r_world_from_camera.T @ (keypoints_world - camera_position).T).T)
    if not intrinsics.inside(pixels):
        return 'outside the field of view'
    for point in keypoints_world:
        blocker = segment_blocker(boxes, camera_position, point)
        if blocker is not None:
            return f'occluded by {blocker}'
    return None


def point_box_distance(box, point):
    """Distance from a point to an oriented box (0 inside)."""
    local = box.rotation.T @ (point - box.center)
    outside = np.maximum(np.abs(local) - box.half, 0.0)
    return float(np.linalg.norm(outside))


def field_bounds(boxes, margin):
    """(x_min, x_max, y_min, y_max) of the arena's collision boxes (axis-aligned hull), shrunk by margin."""
    if not boxes:
        raise ValueError('no collision boxes')
    corners = np.array([box.center + box.rotation @ (box.half * (2 * np.array(index) - 1))
                        for box in boxes for index in np.ndindex(2, 2, 2)])
    return (float(corners[:, 0].min() + margin), float(corners[:, 0].max() - margin),
            float(corners[:, 1].min() + margin), float(corners[:, 1].max() - margin))


class KeyboardTarget:
    """Target pose driven by velocity commands (trajectory:=keyboard).

    Commands are geometry_msgs/Twist, in one of two frames:
      body   (/aim_target/cmd_vel) linear.x along the direction the plate faces, linear.y to its left
      world  (/aim_target/cmd_vel_world) linear.x / linear.y along world x / y, so a spinning robot 2
             still drives in a straight line
    angular.z is counter-clockwise either way. A command holds for `timeout` seconds, then the target
    stops (teleop_twist_keyboard repeats while a key is held). The centre stays inside `bounds`
    (x_min, x_max, y_min, y_max), if given.
    """

    FRAMES = ('body', 'world')

    def __init__(self, x, y, yaw, bounds=None, timeout=0.5):
        self.x, self.y, self.yaw = x, y, yaw
        self.bounds = bounds
        self.timeout = timeout
        self.velocity = (0.0, 0.0, 0.0)
        self.frame = 'body'
        self.command_time = None
        self.time = None

    def command(self, t, vx, vy, wz, frame='body'):
        if frame not in self.FRAMES:
            raise ValueError(f'frame must be one of {", ".join(self.FRAMES)}')
        self.velocity = (vx, vy, wz)
        self.frame = frame
        self.command_time = t

    def limit_to(self, x, y, yaw, max_lead_m, max_lead_rad):
        """Keep the commanded pose within max_lead_m / max_lead_rad of a measured one (anti-windup for a
        target that can be blocked, target:=robot): a robot driven into a wall does not build up a
        reference far inside it, so it does not lurch when it is let go."""
        dx, dy = self.x - x, self.y - y
        lead = math.hypot(dx, dy)
        if lead > max_lead_m > 0:
            self.x, self.y = x + dx * max_lead_m / lead, y + dy * max_lead_m / lead
        dyaw = self.yaw - yaw
        if abs(dyaw) > max_lead_rad > 0:
            self.yaw = yaw + math.copysign(max_lead_rad, dyaw)

    def step(self, t):
        """Advance to time t; returns (x, y, yaw)."""
        if self.time is not None and t > self.time:
            dt = t - self.time
            vx, vy, wz = self.velocity
            if self.command_time is None or t - self.command_time > self.timeout:
                vx = vy = wz = 0.0
            if self.frame == 'world':
                self.x += vx * dt
                self.y += vy * dt
            else:
                c, s = math.cos(self.yaw), math.sin(self.yaw)
                self.x += (c * vx - s * vy) * dt
                self.y += (s * vx + c * vy) * dt
            self.yaw += wz * dt
            if self.bounds is not None:
                x_min, x_max, y_min, y_max = self.bounds
                self.x = min(max(self.x, x_min), x_max)
                self.y = min(max(self.y, y_min), y_max)
        self.time = t
        return self.x, self.y, self.yaw


def trajectory_envelope(trajectory, duration, boxes, body_radius, keypoints_at=None, camera=None,
                        intrinsics=None, step=0.05):
    """Sample a trajectory: x/y range, smallest clearance between the target body (radius body_radius)
    and the arena boxes, and whether every sampled plate stays inside the camera image.
    keypoints_at(x, y, z, yaw) -> (4, 3) world keypoints; camera = (position, R_world_optical)."""
    xs, ys, clearance, in_view = [], [], math.inf, True
    t = 0.0
    while t <= duration:
        x, y, z, yaw = trajectory.state(t)
        xs.append(x)
        ys.append(y)
        centre = np.array([x, y, z])
        for box in boxes:
            clearance = min(clearance, point_box_distance(box, centre) - body_radius)
        if keypoints_at is not None and camera is not None:
            position, r_cam = camera
            kp = keypoints_at(x, y, z, yaw)
            if not intrinsics.inside(intrinsics.project((r_cam.T @ (kp - position).T).T)):
                in_view = False
        t += step
    return {'x': (min(xs), max(xs)), 'y': (min(ys), max(ys)), 'clearance_m': clearance, 'in_view': in_view}
