#!/usr/bin/env python3
"""Ground-truth armor detector: publishes what CV_Detection's armor_detector_node would publish if its
detections were perfect, so the real tracker / processor / solver run unchanged on simulated targets.

The plate pose comes from the armor_plate model in Gazebo (/aim_target/plate_pose, the plate frame:
x right, y down, +z into the robot); the light-bar keypoints come from the model file
(target_model.light_bar_keypoints). The camera is either
  camera_source=fixed   camera_pose 'x y z yaw' (world; zero pitch and roll), or
  camera_source=gimbal  the Sentry camera mount on pitch_link (camera_offset_m in pitch_link), from TF.

Detection gate (geometry.detection_gate): the plate is published only when it is within max_range_m,
faces the camera (within max_view_angle_deg of face-on), all four keypoints project inside the image
(camera_intrinsics, config/camera.yaml) and no arena collision box (world_sdf) blocks the line of sight
to any keypoint. Otherwise nothing is published, like a real detector that lost the target. Every new captured
frame also publishes /aim/plate_visible (std_msgs/Bool) for the metrics.

Several plates (robot 2, target:=robot): plate_topics lists one pose topic per plate (default: the one
plate, /aim_target/plate_pose). Each plate is gated on its own and every plate that passes is in the same
Armors message, in plate order, all with the same armor_number, as the real detector reports the plates
of one robot. /aim/plate_visible is true when at least one plate passes. The dropout draw is once per
frame and the noise draws are per plate in order, so a single-plate run draws exactly as before.

Output: cv_auto_aim_interfaces/msg/Armors on detector/armors with pose_camera (camera optical frame,
PnP object convention), the keypoints projected with the intrinsics, bbox and centre; header.stamp =
the shared panel/camera source time. Delivery adds latency_s to the natural
Gazebo-to-ROS transport delay. Error injection (0 = ideal): latency_s, rate, position_noise_m,
angle_noise_deg, dropout. Nothing is published before the run starts (/aim_target/t0).
"""
from collections import OrderedDict, deque
import math
import os
import sys

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from cv_auto_aim_interfaces.msg import Armor, Armors
from geometry_msgs.msg import Point32
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Bool, Float64
from tf2_ros import Buffer, TransformException, TransformListener

from sentry_autoaim_sim import geometry as g
from sentry_autoaim_sim.camera import load_camera_config, parse_camera_pose
from sentry_autoaim_sim.params import T0_TOPIC
from sentry_autoaim_sim.target_model import PLATE_POSE_TOPIC, light_bar_keypoints


def capture_snapshot(histories, camera_stamp_ns, after_ns):
    """Newest complete Gazebo sample covered by camera TF, never extrapolated.

    Each history maps the source message timestamp to its pose. All panels
    must describe the same physics instant; the ROS delivery clock is not a
    capture timestamp. Gazebo publishes the mounted panels in the same tick.
    """
    if not histories or any(not history for history in histories):
        return None
    common = set(histories[0]).intersection(*(set(h) for h in histories[1:]))
    stamp = max((s for s in common if after_ns < s <= camera_stamp_ns), default=None)
    return None if stamp is None else (stamp, [history[stamp] for history in histories])


class GroundTruthArmorDetector(Node):
    def __init__(self):
        super().__init__('gt_armor_detector')
        share = get_package_share_directory('sentry_autoaim_sim')
        sim_share = get_package_share_directory('sentry_sim')
        params = {
            'rate': 100.0, 'latency_s': 0.0, 'position_noise_m': 0.0, 'angle_noise_deg': 0.0,
            'dropout': 0.0, 'seed': 1,
            'camera_config': os.path.join(share, 'config', 'camera.yaml'),
            'camera_source': 'fixed', 'camera_pose': '', 'camera_offset_m': [0.05, 0.0, 0.06],
            'world_frame': 'odom', 'gimbal_link': 'pitch_link',
            'world_sdf': os.path.join(sim_share, 'worlds', 'arc_arena.sdf'),
            'plate_model': os.path.join(sim_share, 'models', 'armor_plate', 'model.sdf'),
            'frame_id': 'camera_optical_frame', 'armor_number': 3, 'armor_type': 0, 'class_id': 1,
            'confidence': 0.95, 'plate_topics': [PLATE_POSE_TOPIC],
        }
        for name, value in params.items():
            self.declare_parameter(name, value)
        self.p = {name: self.get_parameter(name).value for name in params}
        self.intrinsics, self.max_range, self.max_view_angle = load_camera_config(self.p['camera_config'])
        self.keypoints = np.array(light_bar_keypoints(self.p['plate_model']))
        self.boxes = g.world_collision_boxes(self.p['world_sdf']) if self.p['world_sdf'] else []
        self.fixed_camera = None
        if self.p['camera_source'] == 'fixed':
            self.fixed_camera = parse_camera_pose(self.p['camera_pose'])
        elif self.p['camera_source'] != 'gimbal':
            raise ValueError('camera_source must be fixed or gimbal')
        self.camera_offset = np.array(self.p['camera_offset_m'], dtype=float)
        self.rng = np.random.default_rng(int(self.p['seed']))

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.plate_topics = list(self.p['plate_topics'])
        self.plates = [OrderedDict() for _ in self.plate_topics]
        self.t0 = None
        for index, topic in enumerate(self.plate_topics):
            self.create_subscription(Odometry, topic, lambda msg, i=index: self.on_plate(msg, i), 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Float64, T0_TOPIC, self.on_t0, latched)
        self.pub = self.create_publisher(Armors, 'detector/armors', 10)
        self.visible_pub = self.create_publisher(Bool, '/aim/plate_visible', 10)
        self.pending = deque()
        self.last_stamp_ns = 0
        self.last_capture_ns = 0
        self.last_reason = 'start'
        self.create_timer(1.0 / self.p['rate'], self.capture)
        # Delivery is checked at 1 kHz so injected latency is not rounded to the frame period.
        self.create_timer(0.001, self.deliver)
        self.get_logger().info(
            f"camera {self.p['camera_source']} {self.p['camera_pose']}; {self.intrinsics.width}x"
            f"{self.intrinsics.height} fx {self.intrinsics.fx:g}; gate range {self.max_range:g} m, "
            f"{math.degrees(self.max_view_angle):g} deg, {len(self.boxes)} occluding boxes; "
            f"{len(self.plate_topics)} plate(s): {', '.join(self.plate_topics)}")

    def on_t0(self, msg):
        self.t0 = msg.data

    def on_plate(self, msg, index=0):
        p = msg.pose.pose
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        history = self.plates[index]
        if stamp <= 0 or (history and stamp <= next(reversed(history))):
            return
        history[stamp] = (
            g.quaternion_to_matrix(p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w),
            np.array([p.position.x, p.position.y, p.position.z]))
        while len(history) > 200:
            history.popitem(last=False)

    def camera(self, stamp=None):
        if self.fixed_camera is not None:
            return (*self.fixed_camera, self.get_clock().now().nanoseconds)
        transform = self.tf_buffer.lookup_transform(self.p['world_frame'], self.p['gimbal_link'],
                                                    Time() if stamp is None else stamp)
        q, t = transform.transform.rotation, transform.transform.translation
        r_link = g.quaternion_to_matrix(q.x, q.y, q.z, q.w)
        return (np.array([t.x, t.y, t.z]) + r_link @ self.camera_offset,
                g.camera_rotation_in_world(r_link), Time.from_msg(transform.header.stamp).nanoseconds)

    def gate(self, plate, p_cam, r_cam):
        """None when the plate passes the detection gate, else the reason it does not."""
        r_plate, t_plate = plate
        keypoints_world = (r_plate @ self.keypoints.T).T + t_plate
        normal = -r_plate[:, 2]
        return g.detection_gate(keypoints_world, normal, p_cam, r_cam, self.intrinsics,
                                self.max_range, self.max_view_angle, self.boxes)

    def capture(self):
        now = self.get_clock().now()
        if self.t0 is None or any(not plate for plate in self.plates) or now.nanoseconds * 1e-9 < self.t0:
            return
        try:
            _, _, camera_stamp_ns = self.camera()
            snapshot = capture_snapshot(self.plates, min(camera_stamp_ns, now.nanoseconds),
                                        max(self.last_capture_ns, int(self.t0 * 1e9) - 1))
            if snapshot is None:
                return
            stamp_ns, plates = snapshot
            stamp = Time(nanoseconds=stamp_ns, clock_type=self.get_clock().clock_type)
            p_cam, r_cam, _ = self.camera(stamp)
        except TransformException:
            return
        self.last_capture_ns = stamp_ns
        reasons = [self.gate(plate, p_cam, r_cam) for plate in plates]
        passing = [i for i, reason in enumerate(reasons) if reason is None]
        self.visible_pub.publish(Bool(data=bool(passing)))
        if len(self.plates) == 1:
            reason = reasons[0]
            summary = 'plate visible' if reason is None else f'plate not detected: {reason}'
        else:
            summary = (f'plates visible: {passing}' if passing
                       else 'no plate detected: ' + '; '.join(f'{i} {r}' for i, r in enumerate(reasons)))
        if summary != self.last_reason:
            self.get_logger().info(summary)
            self.last_reason = summary
        if not passing or self.rng.random() < self.p['dropout']:
            return
        msg = Armors()
        msg.header.stamp = stamp.to_msg()
        msg.header.frame_id = self.p['frame_id']
        msg.source_id = self.p['frame_id']
        for index in passing:
            armor = self.make_armor(*plates[index], p_cam, r_cam)
            if armor is not None:
                msg.armors.append(armor)
        if not msg.armors:
            return
        self.pending.append((now.nanoseconds + int(self.p['latency_s'] * 1e9), msg))

    def make_armor(self, r_plate, t_plate, p_cam, r_cam):
        if self.p['position_noise_m'] > 0:
            t_plate = t_plate + self.rng.normal(0.0, self.p['position_noise_m'], 3)
        if self.p['angle_noise_deg'] > 0:
            noise = np.radians(self.rng.normal(0.0, self.p['angle_noise_deg'], 3))
            r_plate = g.rot_z(noise[2]) @ g.rot_y(noise[1]) @ g.rot_x(noise[0]) @ r_plate
        keypoints_cam = (r_cam.T @ ((r_plate @ self.keypoints.T).T + t_plate - p_cam).T).T
        pixels = self.intrinsics.project(keypoints_cam)
        if not self.intrinsics.inside(pixels):
            return None
        position = r_cam.T @ (t_plate - p_cam)
        qx, qy, qz, qw = g.matrix_to_quaternion(r_cam.T @ r_plate)

        armor = Armor()
        x1, y1 = pixels.min(axis=0)
        x2, y2 = pixels.max(axis=0)
        armor.bbox_xyxy = [int(math.floor(x1)), int(math.floor(y1)), int(math.ceil(x2)), int(math.ceil(y2))]
        armor.center_x = float((x1 + x2) / 2.0)
        armor.center_y = float((y1 + y2) / 2.0)
        armor.confidence = float(self.p['confidence'])
        armor.class_id = int(self.p['class_id'])
        armor.is_enemy = True
        armor.image_width = self.intrinsics.width
        armor.image_height = self.intrinsics.height
        armor.has_corners = True
        armor.corners_are_keypoints = True
        armor.corners = [Point32(x=float(u), y=float(v), z=0.0) for u, v in pixels]
        armor.armor_type = int(self.p['armor_type'])
        armor.armor_number = int(self.p['armor_number'])
        armor.has_pose = True
        armor.pose_normal_reliable = True
        armor.reprojection_rms_px = 0.0
        armor.pose_camera.position.x, armor.pose_camera.position.y, armor.pose_camera.position.z = \
            (float(v) for v in position)
        armor.pose_camera.orientation.x = float(qx)
        armor.pose_camera.orientation.y = float(qy)
        armor.pose_camera.orientation.z = float(qz)
        armor.pose_camera.orientation.w = float(qw)
        return armor

    def deliver(self):
        now_ns = self.get_clock().now().nanoseconds
        while self.pending and self.pending[0][0] <= now_ns:
            _, msg = self.pending.popleft()
            stamp_ns = Time.from_msg(msg.header.stamp).nanoseconds
            if stamp_ns > self.last_stamp_ns:  # the tracker drops out-of-order frames
                self.last_stamp_ns = stamp_ns
                self.pub.publish(msg)


def main():
    rclpy.init(args=sys.argv)
    node = GroundTruthArmorDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
