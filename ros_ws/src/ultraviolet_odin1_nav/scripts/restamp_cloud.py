#!/usr/bin/env python3
"""Republish the filtered obstacle cloud with host ROS time."""

from sensor_msgs.msg import PointCloud2
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy
from rclpy.qos import HistoryPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy


LATEST_SENSOR_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
)


class CloudRestamper(Node):
    """Replace the device-uptime stamp without changing point coordinates."""

    def __init__(self):
        super().__init__("odin_cloud_restamper")
        self.declare_parameter("input_topic", "/odin1/cloud_obstacles")
        self.declare_parameter("output_topic", "/odin1/cloud_obstacles_host_time")
        input_topic = self.get_parameter("input_topic").value
        output_topic = self.get_parameter("output_topic").value
        self.publisher = self.create_publisher(
            PointCloud2,
            output_topic,
            LATEST_SENSOR_QOS,
        )
        self.subscription = self.create_subscription(
            PointCloud2,
            input_topic,
            self.cloud_received,
            LATEST_SENSOR_QOS,
        )
        self.get_logger().info(
            f"Restamping {input_topic} as {output_topic} for Collision Monitor."
        )

    def cloud_received(self, cloud):
        cloud.header.stamp = self.get_clock().now().to_msg()
        self.publisher.publish(cloud)


def main():
    rclpy.init()
    node = CloudRestamper()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
