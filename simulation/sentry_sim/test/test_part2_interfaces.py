"""Part 2 contract and odometry checks, runnable without ROS, Gazebo, or pytest."""
from dataclasses import replace
import math
from pathlib import Path
import sys
import unittest
from types import SimpleNamespace

PKG = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG))
sys.path.insert(0, str(PKG / 'test'))
from check_model import load_yaml_list
from sentry_sim.part2_validation import OdomSample, validate_cloud_layout, validate_odometry


def sample(stamp=1.0, yaw=0.0, **kwargs):
    s = OdomSample(stamp, 'odom', 'base_footprint', (0.0, 0.0, 0.0),
                   (0.0, 0.0, math.sin(yaw/2), math.cos(yaw/2)),
                   (0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
    return replace(s, **kwargs)


class BridgeContract(unittest.TestCase):
    def test_only_two_ros_destinations_changed(self):
        old = load_yaml_list(PKG / 'config/bridge.yaml')
        new = load_yaml_list(PKG / 'config/gazebo_bridge.yaml')
        renames = {'/odom': '/robot/odometry', '/odin1/points': '/odin1/cloud_raw'}
        expected = [dict(e, ros_topic_name=renames.get(e['ros_topic_name'],
                                                     e['ros_topic_name'])) for e in old]
        self.assertEqual(new, expected)

    def test_required_source_types_and_destinations(self):
        entries = load_yaml_list(PKG / 'config/gazebo_bridge.yaml')
        by_ros = {e['ros_topic_name']: e for e in entries}
        self.assertEqual(len(entries), len(by_ros))
        for ros, gz, rt, gt in [
            ('/odin1/cloud_raw', '/odin1/lidar/points', 'sensor_msgs/msg/PointCloud2',
             'gz.msgs.PointCloudPacked'),
            ('/robot/odometry', '/odom', 'nav_msgs/msg/Odometry', 'gz.msgs.Odometry'),
            ('/clock', '/clock', 'rosgraph_msgs/msg/Clock', 'gz.msgs.Clock'),
        ]:
            with self.subTest(topic=ros):
                self.assertEqual(by_ros[ros], dict(ros_topic_name=ros, gz_topic_name=gz,
                    ros_type_name=rt, gz_type_name=gt, direction='GZ_TO_ROS'))


class CloudValidation(unittest.TestCase):
    def cloud(self):
        return SimpleNamespace(header=SimpleNamespace(frame_id='lidar'),
            fields=[SimpleNamespace(name=n, datatype=7, count=1, offset=i*4)
                    for i, n in enumerate(('x', 'y', 'z'))],
            width=2, height=1, point_step=12, row_step=24, data=bytes(24))

    def test_xyz_layout(self):
        self.assertEqual(validate_cloud_layout(self.cloud()), [])

    def test_wrong_frame_missing_field_and_invalid_field(self):
        for change in ('frame', 'missing', 'type', 'offset'):
            msg = self.cloud()
            if change == 'frame':
                msg.header.frame_id = 'wrong'
            elif change == 'missing':
                msg.fields.pop()
            elif change == 'type':
                msg.fields[0].datatype = 6
            else:
                msg.fields[0].offset = 12
            with self.subTest(change=change):
                self.assertTrue(validate_cloud_layout(msg))

    def test_empty_truncated_and_bad_stride(self):
        for change in ('empty', 'truncated', 'stride'):
            msg = self.cloud()
            if change == 'empty':
                msg.width = 0
                msg.data = b''
            elif change == 'truncated':
                msg.data = msg.data[:-1]
            else:
                msg.row_step = 12
                msg.data = bytes(12)
            with self.subTest(change=change):
                self.assertTrue(validate_cloud_layout(msg))


class OdometryValidation(unittest.TestCase):
    def assert_passes(self, samples, mode='any'):
        errors, _ = validate_odometry(samples, mode)
        self.assertEqual(errors, [])

    def assert_fails(self, samples, mode='any'):
        self.assertTrue(validate_odometry(samples, mode)[0])

    def test_stopped(self):
        self.assert_passes([sample(), sample(3)], 'stopped')

    def test_forward_after_heading_change(self):
        samples = [sample(1, math.pi/2, linear=(0.1, 0, 0)),
                   sample(3, math.pi/2, position=(0, 0.2, 0), linear=(0.1, 0, 0))]
        self.assert_passes(samples, 'forward')
        self.assert_fails(samples, 'sideways')

    def test_sideways(self):
        self.assert_passes([sample(linear=(0, 0.1, 0)),
                            sample(3, position=(0, 0.2, 0), linear=(0, 0.1, 0))], 'sideways')

    def test_turn_across_pi(self):
        self.assert_passes([sample(1, 3.1, angular=(0, 0, 0.1)),
                            sample(3, -2.98, angular=(0, 0, 0.1))], 'turn')

    def test_pose_without_twist_and_reversed_twist(self):
        for vx in (0, -0.1):
            with self.subTest(vx=vx):
                self.assert_fails([sample(linear=(vx, 0, 0)),
                    sample(3, position=(0.2, 0, 0), linear=(vx, 0, 0))], 'forward')

    def test_twist_without_pose(self):
        self.assert_fails([sample(linear=(0.1, 0, 0)),
                            sample(3, linear=(0.1, 0, 0))], 'forward')

    def test_invalid_pose_twist_frames(self):
        for change in [dict(frame='world'), dict(child='wrong'),
                       dict(quaternion=(0, 0, 0, 0)),
                       dict(position=(float('nan'), 0, 0)),
                       dict(angular=(0, 0, float('inf')))]:
            with self.subTest(change=change):
                self.assert_fails([sample(), sample(3, **change)])

    def test_missing_duplicate_and_reversed_stamps(self):
        for samples in ([], [sample()], [sample(), sample()], [sample(3), sample(1)]):
            self.assert_fails(samples)

    def test_short_window(self):
        self.assert_fails([sample(), sample(1.1)], 'stopped')

    def test_stopped_rejects_drift_and_nonzero_twist(self):
        for change in [dict(position=(0, 0, 0.1)), dict(yaw=0.2),
                       dict(linear=(0.1, 0, 0)), dict(angular=(0, 0.1, 0))]:
            with self.subTest(change=change):
                self.assert_fails([sample(), sample(3, **change)], 'stopped')

    def test_stopped_detects_excursion_that_returns(self):
        self.assert_fails([sample(), sample(2, position=(0.1, 0, 0)), sample(3)], 'stopped')


if __name__ == '__main__':
    unittest.main()
