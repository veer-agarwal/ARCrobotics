#!/usr/bin/env python3
"""Activate the Nav2 navigation stack after Odin1 localization is ready."""

from nav2_msgs.srv import ManageLifecycleNodes
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


class NavigationActivationGate(Node):
    """Wait for map localization before starting navigation lifecycle nodes."""

    def __init__(self):
        super().__init__("navigation_activation_gate")
        self.exit_code = 0
        self.request_pending = False
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.lifecycle_client = self.create_client(
            ManageLifecycleNodes,
            "/navigation_lifecycle_manager/manage_nodes",
        )
        self.timer = self.create_timer(0.5, self.check_localization)
        self.get_logger().info(
            "Waiting for Odin1 localization before activating Nav2 navigation."
        )

    def check_localization(self):
        if self.request_pending:
            return
        if not self.tf_buffer.can_transform(
            "map",
            "base_footprint",
            Time(),
            timeout=Duration(seconds=0.1),
        ):
            return
        if not self.lifecycle_client.service_is_ready():
            return

        self.request_pending = True
        self.get_logger().info("Odin1 localization is ready. Activating Nav2.")
        request = ManageLifecycleNodes.Request()
        request.command = ManageLifecycleNodes.Request.STARTUP
        future = self.lifecycle_client.call_async(request)
        future.add_done_callback(self.activation_finished)

    def activation_finished(self, future):
        try:
            response = future.result()
        except Exception as error:  # rclpy service errors vary by middleware.
            self.get_logger().error(f"Nav2 activation call failed: {error}")
            self.exit_code = 1
        else:
            if response.success:
                self.get_logger().info("Nav2 navigation is active.")
            else:
                self.get_logger().error("Nav2 navigation activation failed.")
                self.exit_code = 1
        rclpy.shutdown()


def main():
    rclpy.init()
    node = NavigationActivationGate()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        exit_code = node.exit_code
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    raise SystemExit(exit_code)


if __name__ == "__main__":
    main()
