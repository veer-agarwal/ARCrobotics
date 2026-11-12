#!/usr/bin/env python3
"""Simulated Odin1 device output for mapping and paired-map relocalization.

This is the sole autonomy consumer of Gazebo pose truth. During a saved-map
run its odometry restarts locally, begins unlocalized, validates the paired
simulation map, then publishes the same odom/map relationship expected from
the device. It does not claim physical scan matching or firmware equivalence.
"""
import copy
import hashlib
import json
from pathlib import Path

import numpy as np
import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.time import Time
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformBroadcaster, StaticTransformBroadcaster
from tf_transformations import quaternion_from_matrix, quaternion_matrix, quaternion_multiply


def _pose_matrix(position, quaternion):
    matrix = quaternion_matrix(quaternion)
    matrix[:3, 3] = position
    return matrix


def _transform_from_matrix(matrix, parent, child, stamp):
    result = TransformStamped()
    result.header.stamp = stamp
    result.header.frame_id, result.child_frame_id = parent, child
    result.transform.translation.x, result.transform.translation.y, \
        result.transform.translation.z = map(float, matrix[:3, 3])
    q = quaternion_from_matrix(matrix)
    result.transform.rotation.x, result.transform.rotation.y, \
        result.transform.rotation.z, result.transform.rotation.w = map(float, q)
    return result


def _sha256(path):
    digest = hashlib.sha256()
    with open(path, 'rb') as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b''):
            digest.update(chunk)
    return digest.hexdigest()


class OdinOutput(Node):
    def __init__(self):
        super().__init__('simulated_odin_localization_output')
        self.declare_parameter('saved_map', '')
        self.declare_parameter('simulated_odin_map', '')
        self.declare_parameter('relocalization_delay_s', 1.0)
        self.saved_map = str(self.get_parameter('saved_map').value)
        self.simulated_odin_map = str(self.get_parameter('simulated_odin_map').value)
        self.relocalization_delay = float(self.get_parameter('relocalization_delay_s').value)
        self.model = Buffer()
        self.tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        self.previous = None
        self.pubs = [self.create_publisher(Odometry, topic, 10) for topic in
                     ('/odin1/odometry', '/odin1/odometry_highfreq')]
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.source = self.create_publisher(String, '/odin1/localization_source', latched)
        self.odom_anchor = None
        self.first_stamp = None
        self.localized = not bool(self.saved_map)
        self.localization_error = ''
        self.map_from_world = np.eye(4)
        self.static_transforms = {}
        if self.saved_map:
            self.localization_error = self._load_saved_map_pair()
            state = ('SIMULATED ODIN1 RELOCALIZATION FAILED: ' + self.localization_error
                     if self.localization_error else
                     'SIMULATED ODIN1 UNLOCALIZED: matching the paired saved map')
            self.source.publish(String(data=state))
        else:
            self.source.publish(String(data='SIMULATED ODIN1 MAPPING OUTPUT: map frame is the Gazebo world; physical onboard estimator is NOT running'))
            identity = TransformStamped()
            identity.header.frame_id, identity.child_frame_id = 'map', 'odom'
            identity.transform.rotation.w = 1.0
            self.static_transforms['odom'] = identity
            self.static_tf.sendTransform([identity])
        self.create_subscription(TFMessage, '/arc/odin/model_tf_static', self.static_model, latched)
        self.create_subscription(TFMessage, '/arc/odin/model_tf', self.dynamic_model, 100)
        self.create_subscription(Odometry, '/arc/odin/pose_truth', self.pose, 20)
        self.get_logger().warning('Device-emulated Odin output. Physical Odin SLAM is NOT running.')

    def _load_saved_map_pair(self):
        """Validate the simulated Odin sidecar before any global TF is published."""
        try:
            with open(self.saved_map, encoding='utf-8') as handle:
                nav = yaml.safe_load(handle)
            with open(self.simulated_odin_map, encoding='utf-8') as handle:
                odin = json.load(handle)
            image = Path(self.saved_map).parent / str(nav['image'])
            if odin.get('schema') != 'arc-simulated-odin-map/1':
                return 'unsupported simulated Odin map schema'
            if [float(v) for v in nav['origin']] != [float(v) for v in odin['nav2_origin']]:
                return 'Nav2 origin does not match the saved Odin frame'
            if abs(float(nav['resolution']) - float(odin['resolution'])) > 1e-12:
                return 'Nav2 resolution does not match the saved Odin map'
            if _sha256(image) != odin['image_sha256']:
                return 'Nav2 occupancy image does not match the saved Odin map'
            x, y, yaw = [float(v) for v in odin.get('map_from_world', [0, 0, 0])]
            q = [0.0, 0.0, np.sin(yaw / 2.0), np.cos(yaw / 2.0)]
            self.map_from_world = _pose_matrix([x, y, 0.0], q)
        except Exception as error:
            return str(error)
        return ''

    def static_model(self, message):
        for t in message.transforms:
            self.model.set_transform_static(t, 'robot_model')
        # Production owns imu -> turret_link; driver emulation owns odom -> imu.
        keep = [t for t in message.transforms if t.child_frame_id not in ('turret_link', 'imu')]
        if keep:
            # Humble's Python broadcaster retains only its last message, not
            # the union of previous calls. Late lifecycle subscribers need
            # map -> odom and every model static in that same retained sample.
            self.static_transforms.update((t.child_frame_id, t) for t in keep)
            self.static_tf.sendTransform(list(self.static_transforms.values()))

    def dynamic_model(self, message):
        for t in message.transforms:
            self.model.set_transform(t, 'robot_model')
        keep = [t for t in message.transforms if t.child_frame_id not in ('turret_link', 'imu')]
        if keep:
            self.tf.sendTransform(keep)

    def pose(self, msg):
        try:
            mount = self.model.lookup_transform('base_footprint', 'imu', Time())
        except Exception:
            return  # model TF must be received first
        q = msg.pose.pose.orientation
        qb = np.array([q.x, q.y, q.z, q.w])
        t, r = mount.transform.translation, mount.transform.rotation
        p = msg.pose.pose.position
        world_base = _pose_matrix([p.x, p.y, p.z], qb)
        if self.saved_map and self.odom_anchor is None:
            self.odom_anchor = world_base.copy()
        odom_base = (np.linalg.inv(self.odom_anchor) @ world_base
                     if self.saved_map else world_base)
        base_imu = _pose_matrix([t.x, t.y, t.z], [r.x, r.y, r.z, r.w])
        odom_imu = odom_base @ base_imu
        position = odom_imu[:3, 3]
        qi = np.asarray(quaternion_from_matrix(odom_imu), dtype=float)
        result = Odometry()
        result.header = copy.deepcopy(msg.header)
        result.header.frame_id, result.child_frame_id = 'odom', 'imu'
        result.pose.pose.position.x, result.pose.pose.position.y, result.pose.pose.position.z = map(float, position)
        result.pose.pose.orientation.x, result.pose.pose.orientation.y, result.pose.pose.orientation.z, result.pose.pose.orientation.w = map(float, qi)
        # Derive sensor-origin twist from stamped poses. This avoids assuming the
        # Gazebo odometry plugin's twist frame or ignoring the IMU lever arm.
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.first_stamp is None:
            self.first_stamp = stamp
        if (self.saved_map and not self.localized and not self.localization_error
                and stamp - self.first_stamp >= self.relocalization_delay):
            self.localized = True
            self.source.publish(String(data='SIMULATED ODIN1 LOCALIZED: paired saved-map frame; physical onboard estimator is NOT running'))
            self.get_logger().info('Simulated Odin relocalization succeeded against the paired map.')
        if self.previous is not None:
            last_t, last_p, last_q = self.previous
            dt = stamp - last_t
            if 0 < dt < 0.5:
                inverse = quaternion_matrix(qi)[:3, :3].T
                v = inverse @ ((position - last_p) / dt)
                dq = np.asarray(quaternion_multiply(
                    qi, [-last_q[0], -last_q[1], -last_q[2], last_q[3]]), dtype=float)
                if dq[3] < 0:
                    dq = -dq
                norm = np.linalg.norm(dq[:3])
                w = inverse @ (dq[:3] * (2 * np.arctan2(norm, dq[3]) / (norm * dt))) if norm > 1e-10 else np.zeros(3)
                result.twist.twist.linear.x, result.twist.twist.linear.y, result.twist.twist.linear.z = map(float, v)
                result.twist.twist.angular.x, result.twist.twist.angular.y, result.twist.twist.angular.z = map(float, w)
            elif dt <= 0:
                self.previous = None
                return
        self.previous = stamp, position, qi
        transforms = [_transform_from_matrix(odom_imu, 'odom', 'imu', result.header.stamp)]
        if self.saved_map and self.localized:
            # The physical driver publishes odom -> map after matching.  The
            # navigation odom frame starts at this run's first pose, so this
            # edge is non-identity whenever the restart spawn is different.
            odom_from_map = np.linalg.inv(self.odom_anchor) @ np.linalg.inv(self.map_from_world)
            transforms.append(_transform_from_matrix(
                odom_from_map, 'odom', 'map', result.header.stamp))
        self.tf.sendTransform(transforms)
        for publisher in self.pubs:
            publisher.publish(result)


def main():
    rclpy.init()
    node = OdinOutput()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
