#!/usr/bin/env python3
"""Check the ground-truth detector against an independent projection, from the running simulation.

Default: waits for detector/armors, then projects the armor_plate model's light-bar keypoints from the
plate pose Gazebo reports (/aim_target/plate_pose) into the camera with OpenCV's cv2.projectPoints and
the camera_intrinsics block, and compares with the published corners (and pose_camera). The camera is
the gt_armor_detector's: camera_pose 'x y z yaw' (fixed) or the Sentry camera mount from TF (gimbal),
read at each message's capture stamp.
--expect-none: listen for --window seconds and require that nothing is published.

  ros2 run sentry_autoaim_sim check_gt_detections.py [--expect-none] [--tolerance-px 0.01]
"""
import argparse
import os
import sys
import time

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from cv_auto_aim_interfaces.msg import Armors
from nav_msgs.msg import Odometry
from rcl_interfaces.srv import GetParameters
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener

from sentry_autoaim_sim import geometry as g
from sentry_autoaim_sim.camera import load_camera_config, parse_camera_pose
from sentry_autoaim_sim.target_model import PLATE_POSE_TOPIC, light_bar_keypoints


def detector_params(node, names):
    client = node.create_client(GetParameters, '/gt_armor_detector/get_parameters')
    if not client.wait_for_service(timeout_sec=20.0):
        raise RuntimeError('gt_armor_detector is not running')
    future = client.call_async(GetParameters.Request(names=names))
    rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
    return [v.string_value for v in future.result().values]


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--expect-none', action='store_true')
    parser.add_argument('--window', type=float, default=8.0)
    parser.add_argument('--samples', type=int, default=20)
    parser.add_argument('--tolerance-px', type=float, default=0.01)
    parser.add_argument('--settle', type=float, default=4.0,
                        help='seconds to let a moving gimbal settle before sampling (default 4)')
    parser.add_argument('--timeout', type=float, default=60.0)
    parser.add_argument('--plate-topics', default=PLATE_POSE_TOPIC,
                        help='comma-separated plate pose topics (default %(default)s; robot 2: '
                             '/aim_target/plate_0/pose,...,/aim_target/plate_3/pose). Each published armor '
                             'is compared with the plate whose pose it matches')
    args, _ = parser.parse_known_args()
    plate_topics = [t for t in args.plate_topics.split(',') if t]

    share = get_package_share_directory('sentry_autoaim_sim')
    sim_share = get_package_share_directory('sentry_sim')
    intrinsics, _, _ = load_camera_config(os.path.join(share, 'config', 'camera.yaml'))
    keypoints = np.array(light_bar_keypoints(os.path.join(sim_share, 'models', 'armor_plate', 'model.sdf')))
    camera_matrix = np.array([[intrinsics.fx, 0, intrinsics.cx], [0, intrinsics.fy, intrinsics.cy], [0, 0, 1.0]])

    rclpy.init()
    node = Node('check_gt_detections', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
    source, camera_pose = detector_params(node, ['camera_source', 'camera_pose'])
    tf = Buffer()
    TransformListener(tf, node)
    plates = {topic: [] for topic in plate_topics}
    armors, visible = [], []
    for topic in plate_topics:
        node.create_subscription(Odometry, topic, lambda m, t=topic: plates[t].append(m), 50)
    node.create_subscription(Armors, 'detector/armors', lambda m: armors.append(m), 50)
    node.create_subscription(Bool, '/aim/plate_visible', lambda m: visible.append(m.data), 50)

    if args.expect_none:
        end = time.monotonic() + args.window
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
        ok = not armors and visible and not any(visible)
        print(f"{'PASS' if ok else 'FAIL'}  {len(armors)} detections published in {args.window:.0f} s; "
              f'plate_visible ticks: {len(visible)}, all false: {bool(visible) and not any(visible)}')
        return 0 if ok else 1

    settle_end = time.monotonic() + args.settle
    while time.monotonic() < settle_end:
        rclpy.spin_once(node, timeout_sec=0.05)
    armors.clear()
    end = time.monotonic() + args.timeout
    while time.monotonic() < end and len(armors) < args.samples:
        rclpy.spin_once(node, timeout_sec=0.05)
    if len(armors) < args.samples or any(not poses for poses in plates.values()):
        print(f'FAIL  only {len(armors)} detections and '
              f'{min(len(poses) for poses in plates.values())} plate poses within the timeout')
        return 1

    worst_px, worst_mm, counts = 0.0, 0.0, []
    for msg in armors[-args.samples:]:
        stamp = Time.from_msg(msg.header.stamp)
        counts.append(len(msg.armors))
        if source == 'fixed':
            cam_pos, r_cam = parse_camera_pose(camera_pose)
        else:
            try:
                link = tf.lookup_transform('odom', 'pitch_link', stamp)
            except TransformException:
                continue
            q, t = link.transform.rotation, link.transform.translation
            r_link = g.quaternion_to_matrix(q.x, q.y, q.z, q.w)
            cam_pos = np.array([t.x, t.y, t.z]) + r_link @ np.array([0.05, 0.0, 0.06])
            r_cam = g.camera_rotation_in_world(r_link)
        # Every plate at this capture time, in the camera frame.
        candidates = []
        for poses in plates.values():
            plate = min(poses, key=lambda m: abs(Time.from_msg(m.header.stamp).nanoseconds - stamp.nanoseconds))
            p = plate.pose.pose
            r_plate = g.quaternion_to_matrix(p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w)
            t_plate = np.array([p.position.x, p.position.y, p.position.z])
            candidates.append((r_cam.T @ r_plate, r_cam.T @ (t_plate - cam_pos)))
        for armor in msg.armors:
            pc = armor.pose_camera.position
            position = np.array([pc.x, pc.y, pc.z])
            r_cp, t_cp = min(candidates, key=lambda c: float(np.linalg.norm(c[1] - position)))
            rvec, _ = cv2.Rodrigues(r_cp)
            projected, _ = cv2.projectPoints(keypoints, rvec, t_cp, camera_matrix, None)
            published = np.array([[c.x, c.y] for c in armor.corners])
            worst_px = max(worst_px, float(np.abs(projected.reshape(4, 2) - published).max()))
            worst_mm = max(worst_mm, float(np.linalg.norm(position - t_cp)) * 1000.0)
    last = armors[-1].armors[0]
    print(f'camera_source {source}, camera_pose {camera_pose!r}')
    print('last published corners (px):', [(round(c.x, 2), round(c.y, 2)) for c in last.corners])
    print(f'plate width in the image: {last.corners[3].x - last.corners[0].x:.1f} px')
    print(f'armors per detection message: min {min(counts)}, max {max(counts)}')
    ok = worst_px < args.tolerance_px and worst_mm < 1.0
    print(f"{'PASS' if ok else 'FAIL'}  {args.samples} detections: largest corner difference vs "
          f'cv2.projectPoints {worst_px:.5f} px (limit {args.tolerance_px}), pose_camera {worst_mm:.4f} mm')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
