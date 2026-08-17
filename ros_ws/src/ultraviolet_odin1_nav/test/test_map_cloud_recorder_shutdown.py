"""Tests for map cloud recorder shutdown handling."""

import unittest
from unittest.mock import Mock, patch

import map_cloud_recorder


class MapCloudRecorderShutdownTest(unittest.TestCase):
    def setUp(self):
        self.node = Mock()
        self.node.context = object()

    def test_suppresses_runtime_error_after_context_shutdown(self):
        error = RuntimeError("Unable to convert call argument to Python object")

        with patch.object(map_cloud_recorder.rclpy, "init"), patch.object(
            map_cloud_recorder, "MapCloudRecorder", return_value=self.node
        ), patch.object(
            map_cloud_recorder.rclpy, "spin", side_effect=error
        ), patch.object(
            map_cloud_recorder.rclpy, "ok", return_value=False
        ) as context_ok, patch.object(
            map_cloud_recorder.rclpy, "shutdown"
        ) as shutdown:
            map_cloud_recorder.main()

        context_ok.assert_any_call(context=self.node.context)
        self.node.destroy_node.assert_called_once_with()
        shutdown.assert_not_called()

    def test_reraises_runtime_error_while_context_is_active(self):
        error = RuntimeError("callback failed")

        with patch.object(map_cloud_recorder.rclpy, "init"), patch.object(
            map_cloud_recorder, "MapCloudRecorder", return_value=self.node
        ), patch.object(
            map_cloud_recorder.rclpy, "spin", side_effect=error
        ), patch.object(
            map_cloud_recorder.rclpy, "ok", return_value=True
        ) as context_ok, patch.object(
            map_cloud_recorder.rclpy, "shutdown"
        ) as shutdown:
            with self.assertRaises(RuntimeError) as caught:
                map_cloud_recorder.main()

        self.assertIs(caught.exception, error)
        context_ok.assert_any_call(context=self.node.context)
        self.node.destroy_node.assert_called_once_with()
        shutdown.assert_called_once_with()


if __name__ == "__main__":
    unittest.main()
