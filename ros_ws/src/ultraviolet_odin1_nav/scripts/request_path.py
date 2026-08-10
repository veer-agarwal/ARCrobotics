#!/usr/bin/env python3
"""Request one Nav2 path from the current Odin-localized pose."""

import argparse
import math

from action_msgs.msg import GoalStatus
from nav2_msgs.action import ComputePathToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node


def parse_arguments():
    parser = argparse.ArgumentParser(
        description="Plan from the current robot pose to a map-frame goal."
    )
    parser.add_argument("x", type=float, help="Goal X coordinate in metres.")
    parser.add_argument("y", type=float, help="Goal Y coordinate in metres.")
    parser.add_argument(
        "yaw_degrees",
        nargs="?",
        type=float,
        default=0.0,
        help="Goal yaw in degrees. Default: 0.",
    )
    parser.add_argument("--timeout", type=float, default=30.0)
    return parser.parse_args()


def path_length(path):
    length = 0.0
    for previous, current in zip(path.poses, path.poses[1:]):
        dx = current.pose.position.x - previous.pose.position.x
        dy = current.pose.position.y - previous.pose.position.y
        length += math.hypot(dx, dy)
    return length


class PathRequester(Node):
    """Own the ComputePathToPose action client."""

    def __init__(self):
        super().__init__("path_requester")
        self.client = ActionClient(self, ComputePathToPose, "compute_path_to_pose")

    def request(self, x, y, yaw_degrees, timeout):
        if not all(math.isfinite(value) for value in (x, y, yaw_degrees, timeout)):
            raise ValueError("goal values and timeout must be finite")
        if timeout <= 0.0:
            raise ValueError("timeout must be greater than zero")

        if not self.client.wait_for_server(timeout_sec=10.0):
            raise RuntimeError("planner action is unavailable; start planning mode")

        yaw = math.radians(yaw_degrees)
        goal = ComputePathToPose.Goal()
        goal.goal.header.frame_id = "map"
        goal.goal.header.stamp = self.get_clock().now().to_msg()
        goal.goal.pose.position.x = x
        goal.goal.pose.position.y = y
        goal.goal.pose.orientation.z = math.sin(yaw / 2.0)
        goal.goal.pose.orientation.w = math.cos(yaw / 2.0)
        goal.planner_id = "GridBased"
        goal.use_start = False

        send_future = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future, timeout_sec=timeout)
        if not send_future.done():
            raise RuntimeError("timed out while sending the planning goal")

        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            raise RuntimeError("planner rejected the goal")

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=timeout)
        if not result_future.done():
            goal_handle.cancel_goal_async()
            raise RuntimeError("planner did not return a path before the timeout")

        wrapped_result = result_future.result()
        if wrapped_result is None or wrapped_result.status != GoalStatus.STATUS_SUCCEEDED:
            status = "unknown" if wrapped_result is None else wrapped_result.status
            raise RuntimeError(f"planning failed with action status {status}")

        path = wrapped_result.result.path
        if not path.poses:
            raise RuntimeError("planner returned an empty path")
        planning_time = wrapped_result.result.planning_time
        seconds = planning_time.sec + planning_time.nanosec / 1_000_000_000
        return path, seconds


def main():
    arguments = parse_arguments()
    rclpy.init()
    node = PathRequester()
    try:
        path, seconds = node.request(
            arguments.x,
            arguments.y,
            arguments.yaw_degrees,
            arguments.timeout,
        )
        print(
            f"Path ready: {len(path.poses)} poses, "
            f"{path_length(path):.2f} m, {seconds:.3f} s planning time."
        )
    except (RuntimeError, ValueError) as error:
        raise SystemExit(f"Path request failed: {error}") from error
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
