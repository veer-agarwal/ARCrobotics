#!/usr/bin/env python3
"""Ideal simulated Odin1 localization OUTPUT, not the physical onboard estimator.

The sole autonomy consumer of Gazebo pose truth. Produces sensor-origin odometry
for unchanged Jetson consumers. No claim of drift, relocalization, scan matching,
USB timing, or firmware equivalence. Production owns planar robot odometry.
"""
import copy

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.time import Time
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformBroadcaster, StaticTransformBroadcaster
from tf_transformations import quaternion_matrix, quaternion_multiply


class OdinOutput(Node):
    def __init__(self):
        super().__init__('simulated_odin_localization_output')
        self.model = Buffer()
        self.tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        self.previous = None
        self.pubs = [self.create_publisher(Odometry, topic, 10) for topic in
                     ('/odin1/odometry', '/odin1/odometry_highfreq')]
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.source = self.create_publisher(String, '/odin1/localization_source', latched)
        self.source.publish(String(data='SIMULATED ODIN1 LOCALIZATION OUTPUT: ideal Gazebo device pose; physical onboard estimator is NOT running'))
        identity = TransformStamped()
        identity.header.frame_id, identity.child_frame_id = 'map', 'odom'
        identity.transform.rotation.w = 1.0
        self.static_transforms = {'odom': identity}
        self.static_tf.sendTransform(list(self.static_transforms.values()))
        self.create_subscription(TFMessage, '/arc/odin/model_tf_static', self.static_model, latched)
        self.create_subscription(TFMessage, '/arc/odin/model_tf', self.dynamic_model, 100)
        self.create_subscription(Odometry, '/arc/odin/pose_truth', self.pose, 20)
        self.get_logger().warning('Device-emulated ideal Odin pose. Physical Odin SLAM/relocalization is NOT tested.')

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
        qi = np.asarray(quaternion_multiply(qb, [r.x, r.y, r.z, r.w]), dtype=float)
        p = msg.pose.pose.position
        position = np.array([p.x, p.y, p.z]) + quaternion_matrix(qb)[:3, :3] @ [t.x, t.y, t.z]
        result = Odometry()
        result.header = copy.deepcopy(msg.header)
        result.header.frame_id, result.child_frame_id = 'odom', 'imu'
        result.pose.pose.position.x, result.pose.pose.position.y, result.pose.pose.position.z = map(float, position)
        result.pose.pose.orientation.x, result.pose.pose.orientation.y, result.pose.pose.orientation.z, result.pose.pose.orientation.w = map(float, qi)
        # Derive sensor-origin twist from stamped poses. This avoids assuming the
        # Gazebo odometry plugin's twist frame or ignoring the IMU lever arm.
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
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
        transform = TransformStamped()
        transform.header, transform.child_frame_id = result.header, 'imu'
        transform.transform.translation.x, transform.transform.translation.y, transform.transform.translation.z = map(float, position)
        transform.transform.rotation = result.pose.pose.orientation
        self.tf.sendTransform(transform)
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
