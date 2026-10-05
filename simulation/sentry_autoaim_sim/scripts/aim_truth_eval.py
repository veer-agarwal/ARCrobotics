#!/usr/bin/env python3
"""Measure the production aim solution against the armor-panel ground truth, in degrees and in metres.

This complements aim_metrics.py; it does not replace it. aim_metrics.py is the scorer: it writes the
per-run CSV and the summary row from the plate pose. This node answers the narrower question "how far
from the truth is the solver right now, and in what units", from the published truth array
(/sim/armor_truth), so it also exercises that channel:

  angular error      angle between the line the solver aimed along and the direction to the true panel
                     centre, at the time the predictor aimed for (t* = solution stamp +
                     prediction_horizon_s), the same convention aim_metrics.py scores with
  miss distance      where that line crosses the panel plane, measured from the panel centre, in
                     metres. "0.4 degrees" becomes "2.1 cm at 3 m", which is the number to compare
                     with the 140 x 125 mm plate
  range error        solution.range minus the true distance to the panel: how well the solver knows
                     how far away the target is
  panel selection    solution.selected_slot (the plate slot CV_Detection's robot-state estimator
                     chose) next to the truth panel the aim line points at, and the panel that faces
                     the camera most squarely. With one simulated panel and a four-slot estimator
                     model these index spaces do not line up; the fields are reported, not judged, and
                     become a real check when the target gains panels.

When the solver compensated gravity, the drop it added is taken back out before the comparison
(truth.line_of_sight), so the error is the aiming error and not the intended ballistic lift.

Publishes /aim/truth_error (geometry_msgs/Vector3Stamped: x angular error deg, y miss distance m,
z range error m) per scored solution, logs a running line every report_period_s, and logs one final
summary. Needs ros-humble-vision-msgs for the truth array.
"""
from collections import defaultdict, deque
import math
import sys

import numpy as np
import rclpy
from cv_auto_aim_interfaces.msg import AimSolution
from geometry_msgs.msg import Vector3Stamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Float64
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection3DArray

from sentry_autoaim_sim import geometry as g
from sentry_autoaim_sim import truth as t
from sentry_autoaim_sim.camera import parse_camera_pose
from sentry_autoaim_sim.params import T0_TOPIC


class AimTruthEval(Node):
    def __init__(self):
        super().__init__('aim_truth_eval')
        params = {'gimbal_mode': 'fixed', 'camera_pose': '', 'camera_offset_m': [0.05, 0.0, 0.06],
                  'gravity_comp': False, 'gravity': g.GRAVITY, 'rate': 50.0, 'report_period_s': 5.0,
                  'world_frame': 'odom', 'gimbal_link': 'pitch_link', 'history': 2000}
        for name, value in params.items():
            self.declare_parameter(name, value)
        self.p = {name: self.get_parameter(name).value for name in params}
        self.fixed = self.p['gimbal_mode'] == 'fixed'
        self.camera_fixed = parse_camera_pose(self.p['camera_pose']) if self.fixed else None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.t0 = None
        # Per-panel history of (t, rotation, position), so each panel is interpolated on its own.
        self.history = defaultdict(lambda: deque(maxlen=int(self.p['history'])))
        self.panels = {}                 # key -> the latest record, for size / team / index
        self.pending = deque()           # solutions waiting for truth to reach t*
        self.last_solution_ns = 0
        self.angles = []
        self.misses = []
        self.range_errors = []
        self.hits = 0
        self.slot_matches = 0
        self.slot_known = 0
        self.last_report = None
        self.aimed_at = -1
        self.face_on = -1
        self.panel_count = 0

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Detection3DArray, t.PANEL_TRUTH_TOPIC, self.on_truth, 50)
        self.create_subscription(AimSolution, 'aim_solution', self.on_solution, 50)
        self.create_subscription(Float64, T0_TOPIC, self.on_t0, latched)
        self.error_pub = self.create_publisher(Vector3Stamped, '/aim/truth_error', 10)
        self.create_timer(1.0 / float(self.p['rate']), self.tick)
        self.get_logger().info(f'comparing aim_solution with {t.PANEL_TRUTH_TOPIC} '
                               f"({self.p['gimbal_mode']} mode, gravity_comp="
                               f"{int(bool(self.p['gravity_comp']))})")

    # ---- inputs -------------------------------------------------------------------------------------
    def on_t0(self, msg):
        self.t0 = msg.data

    def on_truth(self, msg):
        stamp = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        for detection in msg.detections:
            pose = detection.bbox.center
            rotation = g.quaternion_to_matrix(pose.orientation.x, pose.orientation.y,
                                              pose.orientation.z, pose.orientation.w)
            position = np.array([pose.position.x, pose.position.y, pose.position.z])
            key = detection.id or 'panel'
            self.history[key].append((stamp, rotation, position))
            class_id = detection.results[0].hypothesis.class_id if detection.results else ''
            team, _, number = class_id.partition(':')
            self.panels[key] = {
                'key': key, 'robot': key.rsplit('/', 1)[0], 'index': self.index_of(key), 'team': team,
                'armor_number': int(number) if number.isdigit() else 0, 'class_id': class_id,
                'position': position, 'rotation': rotation,
                'size': (detection.bbox.size.x, detection.bbox.size.y, detection.bbox.size.z),
                'stamp': stamp,
            }

    @staticmethod
    def index_of(key):
        tail = key.rsplit('_', 1)[-1]
        return int(tail) if tail.isdigit() else 0

    def on_solution(self, msg):
        stamp_ns = Time.from_msg(msg.header.stamp).nanoseconds
        accepted = (msg.has_solution and msg.output_mode == 'absolute'
                    and msg.header.frame_id == 'gimbal_inertial' and stamp_ns > self.last_solution_ns
                    and math.isfinite(msg.yaw) and math.isfinite(msg.pitch))
        if not accepted or self.t0 is None:
            return
        self.last_solution_ns = stamp_ns
        origin, _ = self.camera_at(Time(nanoseconds=stamp_ns))
        if origin is None:
            return
        t_solution = stamp_ns * 1e-9
        self.pending.append({'t': t_solution, 't_target': t_solution + msg.prediction_horizon_s,
                             'yaw': msg.yaw, 'pitch': msg.pitch, 'flight_time': msg.flight_time,
                             'range': msg.range, 'slot': msg.selected_slot, 'origin': origin})

    def camera_at(self, stamp):
        """(position, rotation) of the camera in the world frame: camera_pose in fixed mode, the Sentry
        camera mount on the gimbal link from TF in tracking mode."""
        if self.fixed:
            return self.camera_fixed
        for request in (stamp, Time()):
            try:
                link = self.tf_buffer.lookup_transform(self.p['world_frame'], self.p['gimbal_link'],
                                                       request)
            except TransformException:
                continue
            q, translation = link.transform.rotation, link.transform.translation
            r_link = g.quaternion_to_matrix(q.x, q.y, q.z, q.w)
            return (np.array([translation.x, translation.y, translation.z])
                    + r_link @ np.array(self.p['camera_offset_m']), g.camera_rotation_in_world(r_link))
        return None, None

    # ---- scoring ------------------------------------------------------------------------------------
    def panels_at(self, t_target):
        """Every known panel interpolated at t_target, or None while the truth has not reached it."""
        panels = []
        for key, samples in self.history.items():
            state = t.interpolate(list(samples), t_target)
            if state is None:
                return None
            rotation, position = state
            panel = dict(self.panels[key])
            panel['rotation'], panel['position'], panel['stamp'] = rotation, position, t_target
            panels.append(panel)
        return panels or None

    def score(self, solution):
        panels = self.panels_at(solution['t_target'])
        if panels is None:
            return False
        direction = t.line_of_sight(solution['origin'], solution['yaw'], solution['pitch'],
                                    flight_time=solution['flight_time'],
                                    gravity_comp=bool(self.p['gravity_comp']),
                                    range_m=self.true_range(solution['origin'], panels),
                                    gravity=self.p['gravity'])
        aimed_at = t.nearest_panel(solution['origin'], direction, panels)
        face_on = t.most_face_on_panel(solution['origin'], panels)
        error = t.aim_truth_error(solution['origin'], direction, panels[aimed_at])
        range_error = float(solution['range']) - error['range_m'] if solution['range'] else math.nan
        self.angles.append(error['angle_deg'])
        if math.isfinite(error['miss_m']):
            self.misses.append(error['miss_m'])
        if math.isfinite(range_error):
            self.range_errors.append(range_error)
        self.hits += int(error['hit'])
        if solution['slot'] >= 0:
            self.slot_known += 1
            self.slot_matches += int(solution['slot'] == panels[aimed_at]['index'])
        message = Vector3Stamped()
        message.header.stamp = Time(nanoseconds=int(solution['t'] * 1e9)).to_msg()
        message.header.frame_id = self.p['world_frame']
        message.vector.x = float(error['angle_deg'])
        message.vector.y = float(error['miss_m'])
        message.vector.z = float(range_error)
        self.error_pub.publish(message)
        self.aimed_at, self.face_on, self.panel_count = aimed_at, face_on, len(panels)
        return True

    def true_range(self, origin, panels):
        """Distance to the panel closest to the camera: the range the gravity correction used."""
        distances = [float(np.linalg.norm(np.asarray(p['position']) - np.asarray(origin)))
                     for p in panels]
        return min(distances) if distances else None

    def tick(self):
        if self.t0 is None:
            return
        while self.pending and self.score(self.pending[0]):
            self.pending.popleft()
        # Drop solutions whose target time no truth sample will ever cover (the run ended).
        newest = max((samples[-1][0] for samples in self.history.values() if samples), default=None)
        while self.pending and newest is not None and newest - self.pending[0]['t_target'] > 2.0:
            self.pending.popleft()
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.last_report is None:
            self.last_report = now
        if self.p['report_period_s'] > 0 and now - self.last_report >= self.p['report_period_s']:
            self.last_report = now
            if self.angles:
                self.get_logger().info(self.line('truth eval'))

    def statistics(self):
        angles = np.array(self.angles) if self.angles else np.array([])
        misses = np.array(self.misses) if self.misses else np.array([])
        ranges = np.array(self.range_errors) if self.range_errors else np.array([])
        nan_or = lambda values, f: float(f(values)) if len(values) else math.nan  # noqa: E731
        return {
            'samples': len(self.angles),
            'angle_deg_mean': nan_or(angles, np.mean),
            'angle_deg_rms': nan_or(angles, lambda v: np.sqrt(np.mean(v ** 2))),
            'angle_deg_max': nan_or(angles, np.max),
            'miss_m_mean': nan_or(misses, np.mean),
            'miss_m_p95': nan_or(misses, lambda v: np.percentile(v, 95)),
            'range_error_m_mean': nan_or(ranges, np.mean),
            'hit_pct': 100.0 * self.hits / len(self.angles) if self.angles else math.nan,
            'panels': self.panel_count,
            'aimed_at_panel': self.aimed_at,
            'most_face_on_panel': self.face_on,
            'slot_agree_pct': (100.0 * self.slot_matches / self.slot_known if self.slot_known
                               else math.nan),
            'solutions_with_slot': self.slot_known,
        }

    def line(self, prefix):
        return prefix + ' ' + ', '.join(
            f'{k}={v:.4g}' if isinstance(v, float) else f'{k}={v}'
            for k, v in self.statistics().items())


def main():
    rclpy.init(args=sys.argv)
    node = AimTruthEval()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.get_logger().info(node.line('TRUTH EVAL SUMMARY'))
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
