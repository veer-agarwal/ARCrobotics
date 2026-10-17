#!/usr/bin/env python3
"""Convert RViz goal poses into planner-only Nav2 path requests."""

import math

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node


def path_length(path):
    """Return the planar length of a path."""
    length = 0.0
    for previous, current in zip(path.poses, path.poses[1:]):
        dx = current.pose.position.x - previous.pose.position.x
        dy = current.pose.position.y - previous.pose.position.y
        length += math.hypot(dx, dy)
    return length


class GoalPosePlanner(Node):
    """Request one global path for each RViz goal pose."""

    def __init__(self):
        super().__init__("goal_pose_planner")
        self.request_pending = False
        self.client = ActionClient(self, ComputePathToPose, "compute_path_to_pose")
        self.subscription = self.create_subscription(
            PoseStamped,
            "goal_pose",
            self.goal_received,
            10,
        )
        self.get_logger().info("RViz goal planning is ready on /goal_pose.")

    def goal_received(self, pose):
        if pose.header.frame_id != "map":
            self.get_logger().error(
                f"Rejected goal in '{pose.header.frame_id}'. RViz must use map."
            )
            return
        if self.request_pending:
            self.get_logger().warning("A path request is already in progress.")
            return
        if not self.client.server_is_ready():
            self.get_logger().warning(
                "Planner Server is not active. Wait for Odin1 relocalization."
            )
            return

        goal = ComputePathToPose.Goal()
        goal.goal = pose
        goal.planner_id = "GridBased"
        goal.use_start = False

        self.request_pending = True
        future = self.client.send_goal_async(goal)
        future.add_done_callback(self.goal_response_received)

    def goal_response_received(self, future):
        try:
            goal_handle = future.result()
        except Exception as error:  # rclpy action errors vary by middleware.
            self.get_logger().error(f"Path request failed: {error}")
            self.request_pending = False
            return
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error("Planner Server rejected the goal.")
            self.request_pending = False
            return

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.path_received)

    def path_received(self, future):
        self.request_pending = False
        try:
            wrapped_result = future.result()
        except Exception as error:  # rclpy action errors vary by middleware.
            self.get_logger().error(f"Planning failed: {error}")
            return
        if wrapped_result is None or wrapped_result.status != GoalStatus.STATUS_SUCCEEDED:
            status = "unknown" if wrapped_result is None else wrapped_result.status
            self.get_logger().error(f"Planning failed with action status {status}.")
            return

        path = wrapped_result.result.path
        self.get_logger().info(
            f"Path ready: {len(path.poses)} poses, {path_length(path):.2f} m."
        )


def main():
    rclpy.init()
    node = GoalPosePlanner()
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
