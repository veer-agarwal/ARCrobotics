#!/usr/bin/env python3
"""Ground-truth armor detector: publishes what CV_Detection's armor_detector_node would publish if its
detections were perfect, so the real tracker / processor / solver run unchanged on simulated targets.

Output: cv_auto_aim_interfaces/msg/Armors on detector/armors, one Armor per visible plate, with
  - pose_camera in the camera optical frame using the PnP object convention (yolo_cpp pnp_solver.cpp:
    corners at (+-w/2, +-h/2, 0), x right, y down, +z into the robot), has_pose and pose_normal_reliable
  - corners projected with the configured pinhole intrinsics, bbox and centre from the corners
  - header.stamp = capture time (simulation time); the message is delivered `latency_s` later
The camera sits on pitch_link at `camera_offset_m` (pitch_link frame) and looks along the barrel; the
default offset 0 matches the robot's tracker parameters (camera_translation_m = 0).

Error injection (all 0 by default = ideal): latency_s, rate (Hz cap, like the camera frame rate),
position_noise_m and angle_noise_deg (per-plate Gaussian), dropout (probability a frame is empty).
Nothing is published before the run starts (/aim_target/t0).
"""
from collections import deque
import math
import sys

import numpy as np
import rclpy
from cv_auto_aim_interfaces.msg import Armor, Armors
from geometry_msgs.msg import Point32
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from tf2_ros import Buffer, TransformException, TransformListener

from sentry_autoaim_sim import geometry as g
from sentry_autoaim_sim.params import declare_target_geometry_params, T0_TOPIC, target_geometry_from_params
from sentry_autoaim_sim.target_model import JOINT_NAMES, JOINT_STATE_TOPIC


def transform_to_matrix(transform):
    q = transform.transform.rotation
    t = transform.transform.translation
    return g.quaternion_to_matrix(q.x, q.y, q.z, q.w), np.array([t.x, t.y, t.z])


class GroundTruthArmorDetector(Node):
    def __init__(self):
        super().__init__('gt_armor_detector')
        declare_target_geometry_params(self)
        params = {
            'rate': 100.0, 'latency_s': 0.0, 'position_noise_m': 0.0, 'angle_noise_deg': 0.0,
            'dropout': 0.0, 'seed': 1, 'max_view_angle_deg': 75.0, 'height': 0.35,
            'image_width': 640, 'image_height': 640, 'fx': 387.0, 'fy': 387.0, 'cx': 320.0, 'cy': 320.0,
            'camera_offset_m': [0.0, 0.0, 0.0], 'world_frame': 'odom', 'gimbal_link': 'pitch_link',
            'frame_id': 'camera_optical_frame', 'armor_number': 3, 'armor_type': 0, 'class_id': 1,
            'confidence': 0.95,
        }
        for name, value in params.items():
            self.declare_parameter(name, value)
        self.p = {name: self.get_parameter(name).value for name in params}
        self.geometry = target_geometry_from_params(self)
        self.rng = np.random.default_rng(int(self.p['seed']))
        self.camera_offset = np.array(self.p['camera_offset_m'], dtype=float)

        self.tf_buffer = Buffer(cache_time=Duration(seconds=5.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.target_state = None
        self.t0 = None
        self.create_subscription(JointState, JOINT_STATE_TOPIC, self.on_joint_state, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Float64, T0_TOPIC, self.on_t0, latched)
        self.pub = self.create_publisher(Armors, 'detector/armors', 10)
        self.pending = deque()
        self.last_stamp_ns = 0
        self.create_timer(1.0 / self.p['rate'], self.capture)
        # Delivery is checked at 1 kHz so injected latency is not rounded to the frame period.
        self.create_timer(0.001, self.deliver)

    def on_t0(self, msg):
        self.t0 = msg.data

    def on_joint_state(self, msg):
        positions = dict(zip(msg.name, msg.position))
        try:
            self.target_state = (positions[JOINT_NAMES['x']], positions[JOINT_NAMES['y']],
                                 positions[JOINT_NAMES['yaw']])
        except KeyError:
            pass

    def camera_pose(self, stamp):
        transform = self.tf_buffer.lookup_transform(self.p['world_frame'], self.p['gimbal_link'], stamp)
        r_link, t_link = transform_to_matrix(transform)
        return g.camera_rotation_in_world(r_link), t_link + r_link @ self.camera_offset

    def capture(self):
        now = self.get_clock().now()
        if self.t0 is None or self.target_state is None or now.nanoseconds * 1e-9 < self.t0:
            return
        try:
            r_cam, p_cam = self.camera_pose(Time())
        except TransformException:
            return
        msg = Armors()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = self.p['frame_id']
        msg.source_id = self.p['frame_id']
        if self.rng.random() >= self.p['dropout']:
            x, y, yaw = self.target_state
            for plate in self.geometry.plates(x, y, self.p['height'], yaw):
                armor = self.make_armor(plate, r_cam, p_cam)
                if armor is not None:
                    msg.armors.append(armor)
        self.pending.append((now.nanoseconds + int(self.p['latency_s'] * 1e9), msg))

    def make_armor(self, plate, r_cam, p_cam):
        if not g.visible(plate, p_cam, math.radians(self.p['max_view_angle_deg'])):
            return None
        center = plate.center.copy()
        rotation = plate.rotation
        if self.p['position_noise_m'] > 0:
            center = center + self.rng.normal(0.0, self.p['position_noise_m'], 3)
        if self.p['angle_noise_deg'] > 0:
            noise = np.radians(self.rng.normal(0.0, self.p['angle_noise_deg'], 3))
            rotation = g.rot_z(noise[2]) @ g.rot_y(noise[1]) @ g.rot_x(noise[0]) @ rotation
        noisy = g.Plate(plate.index, center, plate.normal, rotation, plate.width, plate.height)
        corners_cam = (r_cam.T @ (noisy.corners() - p_cam).T).T
        pixels = g.project(corners_cam, self.p['fx'], self.p['fy'], self.p['cx'], self.p['cy'])
        if pixels is None:
            return None
        w, h = self.p['image_width'], self.p['image_height']
        if np.any(pixels[:, 0] < 0) or np.any(pixels[:, 0] >= w) or \
                np.any(pixels[:, 1] < 0) or np.any(pixels[:, 1] >= h):
            return None
        position = r_cam.T @ (center - p_cam)
        qx, qy, qz, qw = g.matrix_to_quaternion(r_cam.T @ rotation)

        armor = Armor()
        x1, y1 = pixels.min(axis=0)
        x2, y2 = pixels.max(axis=0)
        armor.bbox_xyxy = [int(math.floor(x1)), int(math.floor(y1)), int(math.ceil(x2)), int(math.ceil(y2))]
        armor.center_x = float((x1 + x2) / 2.0)
        armor.center_y = float((y1 + y2) / 2.0)
        armor.confidence = float(self.p['confidence'])
        armor.class_id = int(self.p['class_id'])
        armor.is_enemy = True
        armor.image_width = int(w)
        armor.image_height = int(h)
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
