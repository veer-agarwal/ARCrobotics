#!/usr/bin/env python3
"""Retain the live mapping grid without latching every OctoMap output."""

from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)


class MappingOccupancyRelay(Node):
    """Convert OctoMap's volatile grid output to transient-local durability."""

    def __init__(self):
        super().__init__("mapping_occupancy_relay")
        self.declare_parameter("input_topic", "/mapping/occupancy_volatile")
        self.declare_parameter("output_topic", "/mapping/occupancy")
        input_topic = self.get_parameter("input_topic").value
        output_topic = self.get_parameter("output_topic").value

        input_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        output_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.publisher = self.create_publisher(
            OccupancyGrid,
            output_topic,
            output_qos,
        )
        self.subscription = self.create_subscription(
            OccupancyGrid,
            input_topic,
            self.publisher.publish,
            input_qos,
        )
        self.get_logger().info(
            f"Retaining {input_topic} as {output_topic} for RViz and Map Saver."
        )


def main():
    rclpy.init()
    node = MappingOccupancyRelay()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
