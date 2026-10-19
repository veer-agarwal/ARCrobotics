#!/usr/bin/env python3
"""Score an auto-aim run: every solution the aimer commands is checked against the TRUE plate at the
time the predictor aimed for. RViz arrows, plottable topics, per-run CSV, one summary row per run.

For each aim_solution the serial bridge would accept (has_solution, absolute, gimbal_inertial, finite):
  target time   t* = solution stamp (the detection's capture time) + prediction_horizon_s
  origin        the camera: camera_pose (gimbal_mode fixed) or the Sentry camera mount from TF at the
                solution stamp (tracking)
  direction     the commanded yaw/pitch. If the solver compensated gravity (gravity_comp=1), the drop it
                added (0.5 g flight_time^2 at the plate's range) is taken back out, so the ray is the line
                of sight it aimed along. Fixed mode runs with compensate_gravity:=false (gravity_comp=0).
  hit           the ray meets the TRUE plate plane at t* inside the plate body rectangle (plate_width x
                plate_body_height, from the armor_plate model); the plate pose is Gazebo's
                (/aim_target/plate_pose), interpolated at t*
  aim_error_deg angle between the ray and the direction to the true plate centre at t*
Several plates (robot 2, plate_topics): every plate is checked at t*; the solution hits when the ray hits
any of them, and the aim error is to the plate centre nearest the ray. With one plate this is the
single-plate scoring above, number for number.
Run-level: time_to_lock_s (aim error under lock_threshold_deg for lock_hold_s, from run start),
mean / RMS / p95 aim error, hit %, plate_visible_frac (share of detector ticks where the plate passed
the detection gate, /aim/plate_visible).

Topics: /aim/markers (yellow: camera -> true plate centre now; cyan: commanded aim; white: the barrel
in tracking mode), /aim/error (geometry_msgs/Vector3Stamped deg: x yaw, y pitch, z aim_error_deg),
/aim/hit (std_msgs/Bool).
Files in log_dir: run_<time>_<label>.csv (one row per solution) and summary.csv (schema_version 2, one row
per run; an older summary.csv without schema_version is moved to summary_v1.csv untouched).
After duration_s of run time (0 = until shutdown) the summary is written and the node exits.
"""
from collections import deque
import csv
import datetime
import math
import os
import sys

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from cv_auto_aim_interfaces.msg import AimSolution
from geometry_msgs.msg import Point, Vector3Stamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Bool, ColorRGBA, Float64
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from sentry_autoaim_sim import geometry as g
from sentry_autoaim_sim.camera import parse_camera_pose
from sentry_autoaim_sim.params import T0_TOPIC
from sentry_autoaim_sim.target_model import PLATE_POSE_TOPIC, plate_body_size

SCHEMA_VERSION = 2
SUMMARY_FIELDS = [
    'schema_version', 'run', 'gimbal_mode', 'team', 'trajectory', 'target_speed_scale', 'gravity_comp',
    'duration_s', 'solutions', 'time_to_lock_s', 'aim_error_deg_mean', 'aim_error_deg_rms',
    'aim_error_deg_p95', 'hit_pct', 'plate_visible_frac', 'camera_pose', 'world', 'firmware_variant',
    'barrel_error_deg_mean']
COLORS = {'yellow': (1.0, 0.9, 0.0), 'cyan': (0.0, 0.9, 1.0), 'white': (1.0, 1.0, 1.0)}


def move_v1_summary(log_dir):
    """Keep an old (schema 1) summary.csv: move it to summary_v1.csv (or _2, _3 ...) unchanged."""
    path = os.path.join(log_dir, 'summary.csv')
    if not os.path.exists(path):
        return None
    with open(path, newline='') as f:
        header = next(csv.reader(f), [])
    if header and header[0] == 'schema_version':
        return None
    target, n = os.path.join(log_dir, 'summary_v1.csv'), 1
    while os.path.exists(target):
        n += 1
        target = os.path.join(log_dir, f'summary_v1_{n}.csv')
    os.rename(path, target)
    return target


class AimMetrics(Node):
    def __init__(self):
        super().__init__('aim_metrics')
        sim_share = get_package_share_directory('sentry_sim')
        params = {'gimbal_mode': 'fixed', 'camera_pose': '', 'camera_offset_m': [0.05, 0.0, 0.06],
                  'gravity_comp': False, 'gravity': g.GRAVITY, 'rate': 50.0, 'lock_threshold_deg': 1.0,
                  'lock_hold_s': 0.3, 'duration_s': 0.0, 'log_dir': '~/sentry_autoaim_runs',
                  'run_label': '', 'world_frame': 'odom', 'gimbal_link': 'pitch_link', 'team': 'red',
                  'trajectory': 'static', 'target_speed_scale': 1.0, 'world': '', 'firmware_variant': '',
                  'plate_model': os.path.join(sim_share, 'models', 'armor_plate', 'model.sdf'),
                  'plate_topics': [PLATE_POSE_TOPIC]}
        for name, value in params.items():
            self.declare_parameter(name, value)
        self.p = {name: self.get_parameter(name).value for name in params}
        self.fixed = self.p['gimbal_mode'] == 'fixed'
        self.camera_fixed = parse_camera_pose(self.p['camera_pose']) if self.fixed else None
        self.plate_w, self.plate_h = plate_body_size(self.p['plate_model'])

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.t0 = None
        self.plate_topics = list(self.p['plate_topics'])
        # One buffer per plate: (t, R_world_plate, position), 200 Hz -> 10 s.
        self.plates = [deque(maxlen=2000) for _ in self.plate_topics]
        self.pending = deque()                    # accepted solutions waiting for the plate at t*
        self.last_solution_ns = 0
        self.latest_command = None
        self.visible = [0, 0]                     # ticks passing the gate, all ticks (after t0)
        self.rows = []
        self.barrel_errors = []
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Float64, T0_TOPIC, self.on_t0, latched)
        for index, topic in enumerate(self.plate_topics):
            self.create_subscription(Odometry, topic, lambda msg, i=index: self.on_plate(msg, i), 50)
        self.create_subscription(AimSolution, 'aim_solution', self.on_solution, 50)
        self.create_subscription(Bool, '/aim/plate_visible', self.on_visible, 50)
        self.marker_pub = self.create_publisher(MarkerArray, '/aim/markers', 10)
        self.error_pub = self.create_publisher(Vector3Stamped, '/aim/error', 10)
        self.hit_pub = self.create_publisher(Bool, '/aim/hit', 10)

        self.finished = False
        self.log_dir = os.path.expanduser(self.p['log_dir'])
        os.makedirs(self.log_dir, exist_ok=True)
        moved = move_v1_summary(self.log_dir)
        if moved:
            self.get_logger().info(f'moved the schema-1 summary.csv to {moved}')
        stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
        label = self.p['run_label'] or f"{self.p['gimbal_mode']}_{self.p['trajectory']}"
        self.run_name = f'run_{stamp}_{label}'
        self.csv_file = open(os.path.join(self.log_dir, self.run_name + '.csv'), 'w', newline='')
        self.csv = csv.writer(self.csv_file)
        self.csv.writerow(['t', 't_target', 'command_yaw_deg', 'command_pitch_deg', 'plate_x', 'plate_y',
                           'plate_z', 'aim_error_deg', 'error_yaw_deg', 'error_pitch_deg', 'hit'])
        self.create_timer(1.0 / self.p['rate'], self.tick)
        self.get_logger().info(f'{self.p["gimbal_mode"]} mode, gravity_comp={int(self.p["gravity_comp"])}; '
                               f'logging to {os.path.join(self.log_dir, self.run_name)}.csv')

    # ---- inputs -----------------------------------------------------------------------------------
    def on_t0(self, msg):
        self.t0 = msg.data

    def on_plate(self, msg, index=0):
        p = msg.pose.pose
        r = g.quaternion_to_matrix(p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w)
        self.plates[index].append((Time.from_msg(msg.header.stamp).nanoseconds * 1e-9, r,
                                   np.array([p.position.x, p.position.y, p.position.z])))

    def on_visible(self, msg):
        if self.t0 is not None and self.get_clock().now().nanoseconds * 1e-9 >= self.t0:
            self.visible[0] += int(msg.data)
            self.visible[1] += 1

    def on_solution(self, msg):
        stamp_ns = Time.from_msg(msg.header.stamp).nanoseconds
        valid = (msg.has_solution and msg.output_mode == 'absolute' and msg.header.frame_id == 'gimbal_inertial'
                 and stamp_ns > self.last_solution_ns and math.isfinite(msg.yaw) and math.isfinite(msg.pitch))
        if not valid or self.t0 is None:
            return
        self.last_solution_ns = stamp_ns
        origin, r_cam = self.camera_at(Time(nanoseconds=stamp_ns))
        if origin is None:
            return
        t = stamp_ns * 1e-9
        self.pending.append((t, t + msg.prediction_horizon_s, msg.yaw, msg.pitch, msg.flight_time, origin, r_cam))

    def camera_at(self, stamp):
        if self.fixed:
            return self.camera_fixed
        try:
            link = self.tf_buffer.lookup_transform(self.p['world_frame'], self.p['gimbal_link'], stamp)
        except TransformException:
            try:
                link = self.tf_buffer.lookup_transform(self.p['world_frame'], self.p['gimbal_link'], Time())
            except TransformException:
                return None, None
        q, t = link.transform.rotation, link.transform.translation
        r_link = g.quaternion_to_matrix(q.x, q.y, q.z, q.w)
        return (np.array([t.x, t.y, t.z]) + r_link @ np.array(self.p['camera_offset_m']),
                g.camera_rotation_in_world(r_link))

    def plate_at(self, t, index=0):
        """True plate (R, position) at time t: position interpolated, orientation of the nearest sample."""
        samples = self.plates[index]
        if not samples or samples[-1][0] < t:
            return None
        after = next((i for i, s in enumerate(samples) if s[0] >= t), None)
        if after is None or after == 0:
            return samples[after or 0][1:]
        (ta, ra, pa), (tb, rb, pb) = samples[after - 1], samples[after]
        w = 0.0 if tb <= ta else (t - ta) / (tb - ta)
        return (rb if w >= 0.5 else ra), pa + w * (pb - pa)

    # ---- scoring ----------------------------------------------------------------------------------
    def score_plate(self, plate, origin, aimed, flight):
        """(aim error deg, hit, direction, centre) of one solution against one plate. `aimed` is the
        commanded direction; with gravity compensation the drop the solver added at this plate's range
        is taken back out first."""
        r_plate, center = plate
        direction = aimed
        to_plate = center - origin
        if self.p['gravity_comp']:
            # The solver raised its aim point by 0.5 g t^2; take that back out to get its line of sight.
            point = origin + direction * float(np.linalg.norm(to_plate))
            point[2] -= 0.5 * self.p['gravity'] * flight * flight
            direction = (point - origin) / np.linalg.norm(point - origin)
        error = math.degrees(g.angle_between(direction, to_plate))
        normal = r_plate[:, 2]
        hit = False
        denominator = float(np.dot(direction, normal))
        if abs(denominator) > 1e-9:
            distance = float(np.dot(center - origin, normal)) / denominator
            if distance > 0:
                local = r_plate.T @ (origin + distance * direction - center)
                hit = abs(local[0]) <= self.plate_w / 2.0 and abs(local[1]) <= self.plate_h / 2.0
        return error, hit, direction, center

    def score(self, solution):
        t, t_target, yaw, pitch, flight, origin, _ = solution
        plates = [self.plate_at(t_target, i) for i in range(len(self.plates))]
        if any(plate is None for plate in plates):
            return False
        aimed = g.direction_from_attitude(yaw, pitch)
        scores = [self.score_plate(plate, origin, aimed, flight) for plate in plates]
        error, _, direction, center = min(scores, key=lambda s: s[0])   # the plate nearest the ray
        hit = any(s[1] for s in scores)
        to_plate = center - origin
        v_true = g.WORLD_TO_INERTIAL @ to_plate
        true_yaw = math.atan2(v_true[0], v_true[2])
        true_pitch = math.atan2(-v_true[1], math.hypot(v_true[0], v_true[2]))
        v_cmd = g.WORLD_TO_INERTIAL @ direction
        cmd_yaw = math.atan2(v_cmd[0], v_cmd[2])
        cmd_pitch = math.atan2(-v_cmd[1], math.hypot(v_cmd[0], v_cmd[2]))
        err_yaw = math.degrees(g.wrap_angle(cmd_yaw - true_yaw))
        err_pitch = math.degrees(cmd_pitch - true_pitch)
        row = [t - self.t0, t_target - self.t0, math.degrees(yaw), math.degrees(pitch), *center, error,
               err_yaw, err_pitch, hit]
        self.csv.writerow([f'{v:.5f}' if isinstance(v, float) else v for v in row])
        self.rows.append(row)
        stamp = Time(nanoseconds=int(t * 1e9)).to_msg()
        msg = Vector3Stamped()
        msg.header.stamp = stamp
        msg.vector.x, msg.vector.y, msg.vector.z = err_yaw, err_pitch, error
        self.error_pub.publish(msg)
        self.hit_pub.publish(Bool(data=bool(hit)))
        self.latest_command = (origin, direction)
        return True

    def tick(self):
        if self.t0 is None or self.finished:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        while self.pending and self.score(self.pending[0]):
            self.pending.popleft()
        # Solutions whose target time never got a plate sample (shutdown) are dropped after 2 s.
        latest = self.latest_plate_time()
        while self.pending and latest is not None and latest - self.pending[0][1] > 2.0:
            self.pending.popleft()
        self.publish_markers(now)
        if self.p['duration_s'] > 0 and now - self.t0 >= self.p['duration_s']:
            self.finish()

    # ---- visualisation ----------------------------------------------------------------------------
    def arrow(self, marker_id, start, end, color, width):
        m = Marker()
        m.header.frame_id = self.p['world_frame']
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = 'aim', marker_id, Marker.ARROW, Marker.ADD
        m.points = [Point(x=float(start[0]), y=float(start[1]), z=float(start[2])),
                    Point(x=float(end[0]), y=float(end[1]), z=float(end[2]))]
        m.scale.x, m.scale.y, m.scale.z = width, width * 2.5, width * 4.0
        r, gr, b = COLORS[color]
        m.color = ColorRGBA(r=r, g=gr, b=b, a=1.0)
        return m

    def latest_plate_time(self):
        """Time of the newest sample every plate has (None before all have reported)."""
        if any(not samples for samples in self.plates):
            return None
        return min(samples[-1][0] for samples in self.plates)

    def nearest_plate_center(self, origin, direction):
        """Latest centre of the plate closest to the ray from origin along direction (plate 0 alone)."""
        centers = [samples[-1][2] for samples in self.plates]
        if direction is None or len(centers) == 1:
            return centers[0]
        return min(centers, key=lambda c: g.angle_between(direction, c - origin))

    def publish_markers(self, now):
        if any(not samples for samples in self.plates):
            return
        origin, r_cam = self.camera_at(Time())
        if origin is None:
            return
        aimed = self.latest_command[1] if self.latest_command is not None else None
        if not self.fixed:
            aimed = r_cam @ np.array([0.0, 0.0, 1.0])
        center = self.nearest_plate_center(origin, aimed)
        length = float(np.linalg.norm(center - origin))
        markers = MarkerArray()
        markers.markers.append(self.arrow(0, origin, center, 'yellow', 0.02))
        if self.latest_command is not None:
            o, d = self.latest_command
            markers.markers.append(self.arrow(1, o, o + d * length, 'cyan', 0.02))
        if not self.fixed:
            barrel = r_cam @ np.array([0.0, 0.0, 1.0])
            markers.markers.append(self.arrow(2, origin, origin + barrel * length, 'white', 0.008))
            self.barrel_errors.append(math.degrees(g.angle_between(barrel, center - origin)))
        self.marker_pub.publish(markers)

    # ---- summary ----------------------------------------------------------------------------------
    def summary(self):
        errors = np.array([r[7] for r in self.rows]) if self.rows else np.array([])
        t = np.array([r[0] for r in self.rows]) if self.rows else np.array([])
        hits = np.array([bool(r[10]) for r in self.rows]) if self.rows else np.array([])
        lock = math.nan
        if len(errors):
            below = errors < self.p['lock_threshold_deg']
            start = None
            for i, ok in enumerate(below):
                if not ok:
                    start = None
                elif start is None:
                    start = i
                if start is not None and t[i] - t[start] >= self.p['lock_hold_s']:
                    lock = float(t[start])
                    break
        nan_or = lambda f: float(f(errors)) if len(errors) else math.nan  # noqa: E731
        return {
            'schema_version': SCHEMA_VERSION, 'run': self.run_name, 'gimbal_mode': self.p['gimbal_mode'],
            'team': self.p['team'], 'trajectory': self.p['trajectory'],
            'target_speed_scale': self.p['target_speed_scale'], 'gravity_comp': int(bool(self.p['gravity_comp'])),
            'duration_s': float(t[-1]) if len(t) else 0.0, 'solutions': len(self.rows), 'time_to_lock_s': lock,
            'aim_error_deg_mean': nan_or(np.mean), 'aim_error_deg_rms': nan_or(lambda e: np.sqrt(np.mean(e ** 2))),
            'aim_error_deg_p95': nan_or(lambda e: np.percentile(e, 95)),
            'hit_pct': float(100.0 * hits.mean()) if len(hits) else math.nan,
            'plate_visible_frac': self.visible[0] / self.visible[1] if self.visible[1] else math.nan,
            'camera_pose': self.p['camera_pose'] if self.fixed else 'gimbal', 'world': self.p['world'],
            'firmware_variant': '' if self.fixed else self.p['firmware_variant'],
            'barrel_error_deg_mean': float(np.mean(self.barrel_errors)) if self.barrel_errors else math.nan,
        }

    def write_summary(self):
        summary = self.summary()
        path = os.path.join(self.log_dir, 'summary.csv')
        new_file = not os.path.exists(path)
        with open(path, 'a', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=SUMMARY_FIELDS)
            if new_file:
                writer.writeheader()
            writer.writerow({k: (f'{v:.4f}' if isinstance(v, float) else v) for k, v in summary.items()})
        return summary

    def finish(self):
        if self.finished:
            return
        self.finished = True
        self.csv_file.close()
        summary = self.write_summary()
        text = ', '.join(f'{k}={v:.3f}' if isinstance(v, float) else f'{k}={v}' for k, v in summary.items())
        self.get_logger().info('RUN SUMMARY ' + text)
        raise SystemExit(0)


def main():
    rclpy.init(args=sys.argv)
    node = AimMetrics()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        if not node.finished:
            node.finished = True
            node.csv_file.close()
            node.write_summary()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
