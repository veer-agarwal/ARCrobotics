#!/usr/bin/env python3
"""Publish the gravity-aligned robot pose from the rolled Odin1 IMU pose."""

import numpy as np
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from mount_geometry import normalized_quaternion, planar_body_pose, planar_twist


class PlanarRobotFrame(Node):
    """Keep vendor frames intact and add a yaw-only Nav2 body frame."""

    def __init__(self):
        super().__init__("planar_robot_frame")
        self.declare_parameter("input_topic", "/odin1/odometry_highfreq")
        self.declare_parameter("covariance_topic", "/odin1/odometry")
        self.declare_parameter("output_topic", "/robot/odometry")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("imu_frame", "imu")
        self.declare_parameter("rigid_body_frame", "turret_link")
        self.declare_parameter("planar_body_frame", "base_footprint")
        self.declare_parameter(
            "imu_to_body_translation",
            [-0.141174, -0.128623, 0.008805],
        )
        self.declare_parameter(
            "imu_to_body_quaternion_xyzw",
            [-0.730084, -0.031323, 0.033541, 0.681814],
        )
        self.declare_parameter("publish_rate", 50.0)

        self.input_topic = self.get_parameter("input_topic").value
        self.covariance_topic = self.get_parameter("covariance_topic").value
        self.output_topic = self.get_parameter("output_topic").value
        self.odom_frame = self.get_parameter("odom_frame").value
        self.imu_frame = self.get_parameter("imu_frame").value
        self.rigid_body_frame = self.get_parameter("rigid_body_frame").value
        self.planar_body_frame = self.get_parameter("planar_body_frame").value
        self.imu_to_body_translation = np.asarray(
            self.get_parameter("imu_to_body_translation").value,
            dtype=np.float64,
        )
        self.imu_to_body_quaternion = normalized_quaternion(
            self.get_parameter("imu_to_body_quaternion_xyzw").value
        )
        publish_rate = float(self.get_parameter("publish_rate").value)

        if self.imu_to_body_translation.shape != (3,):
            raise ValueError("imu_to_body_translation must contain X, Y, and Z")
        if publish_rate <= 0.0:
            raise ValueError("publish_rate must be positive")
        self.minimum_period_ns = int(1.0e9 / publish_rate)
        self.last_publish_ns = None
        self.frame_warning_sent = False
        self.pose_covariance = [0.0] * 36
        self.twist_covariance = [0.0] * 36

        self.dynamic_broadcaster = TransformBroadcaster(self)
        self.static_broadcaster = StaticTransformBroadcaster(self)
        self.publisher = self.create_publisher(
            Odometry,
            self.output_topic,
            qos_profile_sensor_data,
        )
        self.subscription = self.create_subscription(
            Odometry,
            self.input_topic,
            self.odometry_received,
            qos_profile_sensor_data,
        )
        self.covariance_subscription = self.create_subscription(
            Odometry,
            self.covariance_topic,
            self.covariance_received,
            qos_profile_sensor_data,
        )
        self.publish_mount_transform()
        self.get_logger().info(
            "Using the calibrated front-center Odin mount and publishing "
            f"{self.odom_frame} -> {self.planar_body_frame}."
        )

    def publish_mount_transform(self):
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = self.imu_frame
        transform.child_frame_id = self.rigid_body_frame
        (
            transform.transform.translation.x,
            transform.transform.translation.y,
            transform.transform.translation.z,
        ) = self.imu_to_body_translation.tolist()
        (
            transform.transform.rotation.x,
            transform.transform.rotation.y,
            transform.transform.rotation.z,
            transform.transform.rotation.w,
        ) = self.imu_to_body_quaternion.tolist()
        self.static_broadcaster.sendTransform(transform)

    def covariance_received(self, source):
        pose_covariance = np.asarray(source.pose.covariance, dtype=np.float64)
        twist_covariance = np.asarray(source.twist.covariance, dtype=np.float64)
        if (
            np.isfinite(pose_covariance).all()
            and np.max(np.abs(pose_covariance)) < 1.0e6
        ):
            self.pose_covariance = pose_covariance.tolist()
        if (
            np.isfinite(twist_covariance).all()
            and np.max(np.abs(twist_covariance)) < 1.0e6
        ):
            self.twist_covariance = twist_covariance.tolist()

    def odometry_received(self, source):
        if source.header.frame_id != self.odom_frame or source.child_frame_id != self.imu_frame:
            if not self.frame_warning_sent:
                self.get_logger().error(
                    f"Expected {self.odom_frame} -> {self.imu_frame} odometry; "
                    f"got {source.header.frame_id} -> {source.child_frame_id}."
                )
                self.frame_warning_sent = True
            return

        now_ns = self.get_clock().now().nanoseconds
        if (
            self.last_publish_ns is not None
            and now_ns - self.last_publish_ns < self.minimum_period_ns
        ):
            return
        self.last_publish_ns = now_ns

        position = source.pose.pose.position
        orientation = source.pose.pose.orientation
        odom_imu_translation = [position.x, position.y, position.z]
        odom_imu_quaternion = [
            orientation.x,
            orientation.y,
            orientation.z,
            orientation.w,
        ]

        try:
            body_translation, body_yaw, body_quaternion = planar_body_pose(
                odom_imu_translation,
                odom_imu_quaternion,
                self.imu_to_body_translation,
                self.imu_to_body_quaternion,
            )
        except ValueError as error:
            self.get_logger().error(f"Rejected invalid Odin odometry: {error}")
            return

        transform = TransformStamped()
        transform.header = source.header
        transform.child_frame_id = self.planar_body_frame
        (
            transform.transform.translation.x,
            transform.transform.translation.y,
            transform.transform.translation.z,
        ) = body_translation.tolist()
        (
            transform.transform.rotation.x,
            transform.transform.rotation.y,
            transform.transform.rotation.z,
            transform.transform.rotation.w,
        ) = body_quaternion.tolist()
        self.dynamic_broadcaster.sendTransform(transform)

        linear = source.twist.twist.linear
        angular = source.twist.twist.angular
        linear_body, angular_body = planar_twist(
            [linear.x, linear.y, linear.z],
            [angular.x, angular.y, angular.z],
            odom_imu_quaternion,
            self.imu_to_body_translation,
            body_yaw,
        )

        output = Odometry()
        output.header = source.header
        output.child_frame_id = self.planar_body_frame
        output.pose.pose.position.x = float(body_translation[0])
        output.pose.pose.position.y = float(body_translation[1])
        output.pose.pose.position.z = float(body_translation[2])
        output.pose.pose.orientation.x = float(body_quaternion[0])
        output.pose.pose.orientation.y = float(body_quaternion[1])
        output.pose.pose.orientation.z = float(body_quaternion[2])
        output.pose.pose.orientation.w = float(body_quaternion[3])
        output.pose.covariance = self.pose_covariance
        output.twist.twist.linear.x = float(linear_body[0])
        output.twist.twist.linear.y = float(linear_body[1])
        output.twist.twist.linear.z = 0.0
        output.twist.twist.angular.x = 0.0
        output.twist.twist.angular.y = 0.0
        output.twist.twist.angular.z = float(angular_body[2])
        output.twist.covariance = self.twist_covariance
        self.publisher.publish(output)


def main():
    rclpy.init()
    node = PlanarRobotFrame()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:
        # Humble can surface a pybind error after SIGINT invalidates the context.
        if rclpy.ok(context=node.context):
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
