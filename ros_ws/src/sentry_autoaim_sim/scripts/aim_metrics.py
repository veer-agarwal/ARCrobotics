#!/usr/bin/env python3
"""Score an auto-aim run against the exact target motion: RViz arrows, plottable errors, CSV logs.

Reference ("truth"): the yaw/pitch that hits the centre of the plate facing the gimbal most squarely,
with exact target motion, bullet flight time and gravity, and zero latency
(sentry_autoaim_sim.geometry.ideal_aim). The real predictor is trying to reach this.

Topics (rates in simulation time, `rate` Hz):
  /aim/markers        visualization_msgs/MarkerArray in the world frame
                        yellow  gimbal pivot -> centre of the plate being scored (where the plate is now)
                        cyan    the solver command (aim_solution yaw/pitch): where the aimer wants to point
                        green   the truth aim (where it should point to hit)
                        white   the barrel (where the gimbal points)
  /aim/error          geometry_msgs/Vector3Stamped, degrees: x yaw, y pitch, z total angle, barrel vs truth
  /aim/command_error  same for the solver command vs truth (predictor quality without gimbal dynamics)
  /aim/hit            std_msgs/Bool: a projectile fired now along the barrel would hit a plate

Files in log_dir: run_<stamp>.csv (one row per tick) and summary.csv (one row per run, appended),
with time_to_lock_s (error under lock_threshold_deg for lock_hold_s), steady-state RMS / p95 error and
overshoot after lock, RMS error and hit rate after settle_s, and hit rates; see write_summary().
After duration_s of run time (0 = until shutdown) the summary is written and the node exits, which
ends autoaim_sim.launch.py when exit_after_run is true.
"""
import csv
import datetime
import math
import os
import sys

import numpy as np
import rclpy
from cv_auto_aim_interfaces.msg import AimSolution
from geometry_msgs.msg import Point, Vector3Stamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Bool, ColorRGBA, Float64
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from sentry_autoaim_sim import geometry as g
from sentry_autoaim_sim.params import (declare_target_geometry_params, declare_trajectory_params, T0_TOPIC,
                                       target_geometry_from_params, trajectory_from_params)

COLORS = {'yellow': (1.0, 0.9, 0.0), 'cyan': (0.0, 0.9, 1.0), 'green': (0.1, 0.9, 0.2), 'white': (1.0, 1.0, 1.0)}


class AimMetrics(Node):
    def __init__(self):
        super().__init__('aim_metrics')
        declare_trajectory_params(self)
        declare_target_geometry_params(self)
        params = {'rate': 50.0, 'bullet_speed': 18.0, 'gravity': g.GRAVITY, 'lock_threshold_deg': 1.0,
                  'lock_hold_s': 0.3, 'settle_s': 2.0, 'duration_s': 0.0, 'log_dir': '~/sentry_autoaim_runs',
                  'run_label': '', 'world_frame': 'odom', 'gimbal_link': 'pitch_link',
                  'hit_check_every': 2}
        for name, value in params.items():
            self.declare_parameter(name, value)
        self.p = {name: self.get_parameter(name).value for name in params}
        self.trajectory = trajectory_from_params(self)
        self.geometry = target_geometry_from_params(self)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.t0 = None
        self.solution = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Float64, T0_TOPIC, self.on_t0, latched)
        self.create_subscription(AimSolution, 'aim_solution', self.on_solution, 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/aim/markers', 10)
        self.error_pub = self.create_publisher(Vector3Stamped, '/aim/error', 10)
        self.command_error_pub = self.create_publisher(Vector3Stamped, '/aim/command_error', 10)
        self.hit_pub = self.create_publisher(Bool, '/aim/hit', 10)

        self.rows = []
        self.tick_count = 0
        self.last_hit = False
        self.finished = False
        stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
        self.log_dir = os.path.expanduser(self.p['log_dir'])
        os.makedirs(self.log_dir, exist_ok=True)
        label = self.p['run_label'] or f'{self.trajectory.kind}'
        self.run_name = f'run_{stamp}_{label}'
        self.csv_file = open(os.path.join(self.log_dir, self.run_name + '.csv'), 'w', newline='')
        self.csv = csv.writer(self.csv_file)
        self.csv.writerow(['t', 'target_x', 'target_y', 'target_yaw', 'plate', 'truth_yaw_deg', 'truth_pitch_deg',
                           'gimbal_yaw_deg', 'gimbal_pitch_deg', 'command_valid', 'command_yaw_deg',
                           'command_pitch_deg', 'error_yaw_deg', 'error_pitch_deg', 'error_deg',
                           'command_error_deg', 'hit'])
        self.create_timer(1.0 / self.p['rate'], self.tick)
        self.get_logger().info(f'logging to {os.path.join(self.log_dir, self.run_name)}.csv')

    def on_t0(self, msg):
        self.t0 = msg.data

    def on_solution(self, msg):
        self.solution = msg

    def plates_at(self, t_run):
        x, y, z, yaw = self.trajectory.state(t_run)
        return self.geometry.plates(x, y, z, yaw)

    def tick(self):
        if self.t0 is None or self.finished:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        t_run = now - self.t0
        if t_run < 0:
            return
        try:
            link = self.tf_buffer.lookup_transform(self.p['world_frame'], self.p['gimbal_link'], Time())
        except TransformException:
            return
        q, tr = link.transform.rotation, link.transform.translation
        r_link = g.quaternion_to_matrix(q.x, q.y, q.z, q.w)
        pivot = np.array([tr.x, tr.y, tr.z])
        barrel = r_link[:, 0]
        gimbal_yaw, gimbal_pitch, _ = g.attitude_of_link(r_link)

        plates = self.plates_at(t_run)
        facing = [float(np.dot(pl.normal, (pivot - pl.center) / np.linalg.norm(pivot - pl.center)))
                  for pl in plates]
        index = int(np.argmax(facing))
        truth_yaw, truth_pitch, _ = g.ideal_aim(
            pivot, lambda dt: self.plates_at(t_run + dt)[index].center, self.p['bullet_speed'], self.p['gravity'])
        truth_dir = g.direction_from_attitude(truth_yaw, truth_pitch)
        error = (math.degrees(g.wrap_angle(gimbal_yaw - truth_yaw)), math.degrees(gimbal_pitch - truth_pitch),
                 math.degrees(g.angle_between(barrel, truth_dir)))

        command = None
        sol = self.solution
        if sol is not None and sol.has_solution and \
                now - Time.from_msg(sol.header.stamp).nanoseconds * 1e-9 <= 0.25:
            command = (sol.yaw, sol.pitch)
        command_error = math.nan
        if command is not None:
            command_error = math.degrees(g.angle_between(g.direction_from_attitude(*command), truth_dir))

        self.tick_count += 1
        if self.tick_count % max(1, int(self.p['hit_check_every'])) == 0:
            self.last_hit = g.projectile_hits(pivot, barrel, self.p['bullet_speed'],
                                              lambda dt: self.plates_at(t_run + dt), self.p['gravity']) is not None
        x, y, _, yaw = self.trajectory.state(t_run)
        row = [t_run, x, y, yaw, index, math.degrees(truth_yaw), math.degrees(truth_pitch),
               math.degrees(gimbal_yaw), math.degrees(gimbal_pitch), command is not None,
               math.degrees(command[0]) if command else math.nan,
               math.degrees(command[1]) if command else math.nan, *error, command_error, self.last_hit]
        self.csv.writerow([f'{v:.5f}' if isinstance(v, float) else v for v in row])
        self.rows.append(row)

        stamp = self.get_clock().now().to_msg()
        self.error_pub.publish(self.vector(stamp, *error))
        if command is not None:
            dy = math.degrees(g.wrap_angle(command[0] - truth_yaw))
            dp = math.degrees(command[1] - truth_pitch)
            self.command_error_pub.publish(self.vector(stamp, dy, dp, command_error))
        self.hit_pub.publish(Bool(data=bool(self.last_hit)))
        self.publish_markers(stamp, pivot, barrel, plates[index].center, truth_dir, command)

        if self.p['duration_s'] > 0 and t_run >= self.p['duration_s']:
            self.finish()

    @staticmethod
    def vector(stamp, x, y, z):
        msg = Vector3Stamped()
        msg.header.stamp = stamp
        msg.vector.x, msg.vector.y, msg.vector.z = float(x), float(y), float(z)
        return msg

    def arrow(self, marker_id, stamp, start, end, color, width):
        m = Marker()
        m.header.frame_id = self.p['world_frame']
        m.header.stamp = stamp
        m.ns = 'aim'
        m.id = marker_id
        m.type = Marker.ARROW
        m.action = Marker.ADD
        m.points = [Point(x=float(start[0]), y=float(start[1]), z=float(start[2])),
                    Point(x=float(end[0]), y=float(end[1]), z=float(end[2]))]
        m.scale.x, m.scale.y, m.scale.z = width, width * 2.5, width * 4.0
        r, gr, b = COLORS[color]
        m.color = ColorRGBA(r=r, g=gr, b=b, a=1.0)
        return m

    def publish_markers(self, stamp, pivot, barrel, plate_center, truth_dir, command):
        length = float(np.linalg.norm(plate_center - pivot))
        markers = MarkerArray()
        markers.markers.append(self.arrow(0, stamp, pivot, plate_center, 'yellow', 0.02))
        markers.markers.append(self.arrow(1, stamp, pivot, pivot + truth_dir * length, 'green', 0.012))
        markers.markers.append(self.arrow(2, stamp, pivot, pivot + barrel * length, 'white', 0.008))
        if command is not None:
            markers.markers.append(self.arrow(3, stamp, pivot, pivot + g.direction_from_attitude(*command) * length,
                                              'cyan', 0.02))
        else:
            gone = Marker()
            gone.header.frame_id = self.p['world_frame']
            gone.ns, gone.id, gone.action = 'aim', 3, Marker.DELETE
            markers.markers.append(gone)
        self.marker_pub.publish(markers)

    def write_summary(self):
        if not self.rows:
            return None
        t = np.array([r[0] for r in self.rows])
        err = np.array([r[14] for r in self.rows])
        cmd_err = np.array([r[15] for r in self.rows], dtype=float)
        hit = np.array([bool(r[16]) for r in self.rows])
        valid = np.array([bool(r[9]) for r in self.rows])
        dt = 1.0 / self.p['rate']
        need = max(1, int(round(self.p['lock_hold_s'] / dt)))
        below = err < self.p['lock_threshold_deg']
        lock_index = None
        run = 0
        for i, ok in enumerate(below):
            run = run + 1 if ok else 0
            if run >= need:
                lock_index = i - need + 1
                break
        summary = {
            'run': self.run_name, 'trajectory': self.trajectory.kind, 'duration_s': float(t[-1]),
            'time_to_lock_s': float(t[lock_index]) if lock_index is not None else math.nan,
            'steady_rms_deg': math.nan, 'steady_p95_deg': math.nan, 'overshoot_deg': math.nan,
            'hit_rate_after_lock': math.nan, 'hit_rate': float(hit.mean()),
            # Always defined, also when the 1-degree lock is never held (fast targets):
            'rms_after_settle_deg': float(np.sqrt(np.mean(err[t >= self.p['settle_s']] ** 2)))
            if np.any(t >= self.p['settle_s']) else math.nan,
            'hit_rate_after_settle': float(hit[t >= self.p['settle_s']].mean())
            if np.any(t >= self.p['settle_s']) else math.nan,
            'command_rms_deg': float(np.sqrt(np.nanmean(cmd_err ** 2))) if np.any(valid) else math.nan,
            'solution_rate': float(valid.mean()),
        }
        if lock_index is not None:
            steady = err[lock_index:]
            summary['steady_rms_deg'] = float(np.sqrt(np.mean(steady ** 2)))
            summary['steady_p95_deg'] = float(np.percentile(steady, 95))
            summary['overshoot_deg'] = float(max(0.0, steady.max() - self.p['lock_threshold_deg']))
            summary['hit_rate_after_lock'] = float(hit[lock_index:].mean())
        params = {name: self.get_parameter(name).value for name in (
            'distance', 'speed', 'amplitude', 'frequency', 'spin_rate', 'bullet_speed')}
        summary.update(params)
        path = os.path.join(self.log_dir, 'summary.csv')
        new_file = not os.path.exists(path)
        with open(path, 'a', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=list(summary))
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
        if summary:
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
