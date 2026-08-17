"""Tests for planar robot-frame shutdown handling."""

import unittest
from unittest.mock import Mock, patch

import planar_robot_frame


class PlanarRobotFrameShutdownTest(unittest.TestCase):
    def setUp(self):
        self.node = Mock()
        self.node.context = object()

    def test_suppresses_runtime_error_after_context_shutdown(self):
        error = RuntimeError("Unable to convert call argument to Python object")

        with patch.object(planar_robot_frame.rclpy, "init"), patch.object(
            planar_robot_frame, "PlanarRobotFrame", return_value=self.node
        ), patch.object(
            planar_robot_frame.rclpy, "spin", side_effect=error
        ), patch.object(
            planar_robot_frame.rclpy, "ok", return_value=False
        ) as context_ok, patch.object(
            planar_robot_frame.rclpy, "shutdown"
        ) as shutdown:
            planar_robot_frame.main()

        context_ok.assert_any_call(context=self.node.context)
        self.node.destroy_node.assert_called_once_with()
        shutdown.assert_not_called()

    def test_reraises_runtime_error_while_context_is_active(self):
        error = RuntimeError("callback failed")

        with patch.object(planar_robot_frame.rclpy, "init"), patch.object(
            planar_robot_frame, "PlanarRobotFrame", return_value=self.node
        ), patch.object(
            planar_robot_frame.rclpy, "spin", side_effect=error
        ), patch.object(
            planar_robot_frame.rclpy, "ok", return_value=True
        ) as context_ok, patch.object(
            planar_robot_frame.rclpy, "shutdown"
        ) as shutdown:
            with self.assertRaises(RuntimeError) as caught:
                planar_robot_frame.main()

        self.assertIs(caught.exception, error)
        context_ok.assert_any_call(context=self.node.context)
        self.node.destroy_node.assert_called_once_with()
        shutdown.assert_called_once_with()


if __name__ == "__main__":
    unittest.main()
