#!/usr/bin/env python3
"""Check a live rendered camera against its calibration: CameraInfo must match both the image and
config/camera.yaml.

Run it while an auto-aim simulation with a rendered camera is up:

    ./scripts/run-autoaim.sh run detection_source:=rendered     # or camera_mode:=gazebo
    ros2 run sentry_autoaim_sim check_camera_info.py            # second terminal, ROS_DOMAIN_ID=42

It prints PASS/FAIL per check and exits non-zero on any failure:
  * CameraInfo arrives at all
  * CameraInfo width/height equal the Image width/height (the failure mode where a rendered image is
    resized but the intrinsics are not)
  * K equals fx, fy, cx, cy from config/camera.yaml, which is the file the SDF camera, the ground-truth
    detector and the metrics all read
  * the frame_id of both messages is the configured optical frame
  * both stamps are simulation time (they move with /clock, and the two agree within one frame)

The static side of the same contract is test/test_camera_calibration.py, which needs no simulation.
"""
import argparse
import os
import sys

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import CameraInfo, Image

from sentry_autoaim_sim.camera import load_camera_config
from sentry_autoaim_sim.target_model import CAMERA_OPTICAL_FRAME

TOLERANCE_PX = 0.5


class CameraInfoCheck(Node):
    def __init__(self, image_topic, info_topic, frame_id, config):
        super().__init__('check_camera_info')
        self.intrinsics, _, _ = load_camera_config(config)
        self.frame_id = frame_id
        self.image = None
        self.info = None
        self.create_subscription(Image, image_topic, self.on_image, 10)
        self.create_subscription(CameraInfo, info_topic, self.on_info, 10)
        self.get_logger().info(f'waiting for {image_topic} and {info_topic} '
                               f'(expecting {self.intrinsics.width}x{self.intrinsics.height}, '
                               f'fx {self.intrinsics.fx:g})')

    def on_image(self, msg):
        self.image = msg

    def on_info(self, msg):
        self.info = msg

    def report(self):
        failures = []

        def check(name, ok, detail=''):
            print(f'[{"PASS" if ok else "FAIL"}] {name}' + (f': {detail}' if detail and not ok else ''))
            if not ok:
                failures.append(name)

        check('CameraInfo received', self.info is not None)
        check('Image received', self.image is not None)
        if self.info is None or self.image is None:
            return failures
        info, image = self.info, self.image
        check('CameraInfo resolution matches the image',
              (info.width, info.height) == (image.width, image.height),
              f'camera_info {info.width}x{info.height} vs image {image.width}x{image.height}')
        expected = {'fx': self.intrinsics.fx, 'fy': self.intrinsics.fy,
                    'cx': self.intrinsics.cx, 'cy': self.intrinsics.cy}
        actual = {'fx': info.k[0], 'fy': info.k[4], 'cx': info.k[2], 'cy': info.k[5]}
        bad = {k: (actual[k], expected[k]) for k in expected
               if abs(actual[k] - expected[k]) > TOLERANCE_PX}
        check('K matches config/camera.yaml', not bad,
              ', '.join(f'{k} {a:.3f} != {e:.3f}' for k, (a, e) in bad.items()))
        check('CameraInfo resolution matches config/camera.yaml',
              (info.width, info.height) == (self.intrinsics.width, self.intrinsics.height),
              f'{info.width}x{info.height} vs {self.intrinsics.width}x{self.intrinsics.height}')
        check(f'frame_id is {self.frame_id} on both',
              info.header.frame_id == self.frame_id and image.header.frame_id == self.frame_id,
              f'camera_info {info.header.frame_id!r}, image {image.header.frame_id!r}')
        stamps = [h.stamp.sec + h.stamp.nanosec * 1e-9 for h in (info.header, image.header)]
        check('stamps are simulation time (non-zero and within 0.1 s of each other)',
              all(s > 0 for s in stamps) and abs(stamps[0] - stamps[1]) < 0.1,
              f'camera_info {stamps[0]:.3f}, image {stamps[1]:.3f}')
        return failures


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--image-topic', default='/image_raw')
    parser.add_argument('--info-topic', default='/camera_info')
    parser.add_argument('--frame-id', default=CAMERA_OPTICAL_FRAME)
    parser.add_argument('--timeout', type=float, default=20.0, help='seconds to wait for both messages')
    parser.add_argument('--camera-config', default=os.path.join(
        get_package_share_directory('sentry_autoaim_sim'), 'config', 'camera.yaml'))
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])

    rclpy.init(args=sys.argv)
    node = CameraInfoCheck(args.image_topic, args.info_topic, args.frame_id, args.camera_config)
    deadline = node.get_clock().now().nanoseconds * 1e-9 + args.timeout
    try:
        while rclpy.ok() and (node.image is None or node.info is None):
            rclpy.spin_once(node, timeout_sec=0.2)
            if node.get_clock().now().nanoseconds * 1e-9 > deadline:
                break
        failures = node.report()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    if failures:
        print(f'{len(failures)} check(s) failed')
        return 1
    print('camera calibration consistent')
    return 0


if __name__ == '__main__':
    sys.exit(main())
