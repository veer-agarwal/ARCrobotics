#!/usr/bin/env python3
"""Convert a restricted Foxglove pose topic into Nav2 goals."""

import math

from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node


def valid_goal(pose):
    values = (
        pose.pose.position.x,
        pose.pose.position.y,
        pose.pose.position.z,
        pose.pose.orientation.x,
        pose.pose.orientation.y,
        pose.pose.orientation.z,
        pose.pose.orientation.w,
    )
    quaternion_norm = math.sqrt(sum(value * value for value in values[3:]))
    return (
        pose.header.frame_id == "map"
        and all(math.isfinite(value) for value in values)
        and quaternion_norm > 0.99
        and quaternion_norm < 1.01
    )


class FoxgloveNavGoal(Node):
    """Forward validated map-frame poses to the Nav2 action server."""

    def __init__(self):
        super().__init__("foxglove_nav_goal")
        self.client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.subscription = self.create_subscription(
            PoseStamped,
            "/foxglove/goal_pose",
            self.goal_received,
            10,
        )
        self.get_logger().info(
            "Foxglove goal input is ready on /foxglove/goal_pose."
        )

    def goal_received(self, pose):
        if not valid_goal(pose):
            self.get_logger().error(
                "Rejected Foxglove goal: use frame 'map', finite values, and a "
                "normalized quaternion."
            )
            return
        if not self.client.server_is_ready():
            self.get_logger().warning(
                "Nav2 is not active. Wait for Odin1 relocalization."
            )
            return

        goal = NavigateToPose.Goal()
        goal.pose = pose
        goal.behavior_tree = ""
        future = self.client.send_goal_async(goal)
        future.add_done_callback(self.goal_response_received)

    def goal_response_received(self, future):
        try:
            goal_handle = future.result()
        except Exception as error:  # rclpy action errors vary by middleware.
            self.get_logger().error(f"Foxglove goal failed: {error}")
            return
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error("Nav2 rejected the Foxglove goal.")
            return
        self.get_logger().info("Nav2 accepted the Foxglove goal.")


def main():
    rclpy.init()
    node = FoxgloveNavGoal()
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
