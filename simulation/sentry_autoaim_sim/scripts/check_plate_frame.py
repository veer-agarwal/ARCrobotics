#!/usr/bin/env python3
"""Check the target's armor plate against CV_Detection's plate convention, from the running simulation.

Reads the plate's world pose from Gazebo (/aim_target/plate_pose, published by the plate model itself)
and the light-bar keypoints from the plate model file, puts the keypoints in the Sentry camera's optical
frame (camera mount on pitch_link, x right, y down, z forward), and compares them with an independent
expectation: CV_Detection's PnP model corners (-w/2,+h/2,0), (-w/2,-h/2,0), (+w/2,-h/2,0), (+w/2,+h/2,0),
w = 0.135, h = 0.055 (yolo_cpp make_armor_points, small_armor_width_m / small_armor_height_m), on a
vertical plate whose axes are x right and y down as seen from the Sentry camera and +z pointing
horizontally away from it (into the target robot). The expectation does not use the plate orientation
Gazebo reports, so a wrong mount (roll, yaw, flipped y) shows up as an error. Exits 1 if any keypoint
differs by 1 mm or more.

  ros2 run sentry_autoaim_sim check_plate_frame.py [--model PATH] [--tolerance-mm 1.0]
  ros2 run sentry_autoaim_sim check_plate_frame.py --topic /aim_target/plate_0/pose --tilt-deg 15

--topic picks the plate (robot 2 has four, /aim_target/plate_<i>/pose; check the one facing the camera)
and --tilt-deg the lean the expectation allows for: robot 2's plates lean back 15 deg (robot_model.py),
so +z into the robot points that much downward, and y is "down" tilted with it.
"""
import argparse
import os
import sys
import time

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from sentry_autoaim_sim import geometry as g
from sentry_autoaim_sim.target_model import PLATE_POSE_TOPIC, light_bar_keypoints

CV_WIDTH, CV_HEIGHT = 0.135, 0.055
CAMERA_OFFSET = np.array([0.05, 0.0, 0.06])   # sentry_sim pitch_to_camera, in pitch_link


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--model', default=os.path.join(
        get_package_share_directory('sentry_sim'), 'models', 'armor_plate', 'model.sdf'))
    parser.add_argument('--tolerance-mm', type=float, default=1.0)
    parser.add_argument('--timeout', type=float, default=60.0)
    parser.add_argument('--topic', default=PLATE_POSE_TOPIC, help='plate pose topic (default %(default)s)')
    parser.add_argument('--tilt-deg', type=float, default=0.0,
                        help='expected lean of the plate, top away from the camera (default 0)')
    args, _ = parser.parse_known_args()

    rclpy.init()
    node = Node('check_plate_frame', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
    buffer = Buffer()
    TransformListener(buffer, node)
    pose = {}
    node.create_subscription(Odometry, args.topic, lambda m: pose.update(msg=m), 10)
    end = time.monotonic() + args.timeout
    link = None
    while time.monotonic() < end and (link is None or 'msg' not in pose):
        rclpy.spin_once(node, timeout_sec=0.1)
        try:
            link = buffer.lookup_transform('odom', 'pitch_link', Time())
        except TransformException:
            link = None
    if link is None or 'msg' not in pose:
        print('FAIL  no plate pose or no camera TF within the timeout')
        return 1

    p = pose['msg'].pose.pose
    r_plate = g.quaternion_to_matrix(p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w)
    t_plate = np.array([p.position.x, p.position.y, p.position.z])
    q = link.transform.rotation
    r_link = g.quaternion_to_matrix(q.x, q.y, q.z, q.w)
    t_link = link.transform.translation
    cam_pos = np.array([t_link.x, t_link.y, t_link.z]) + r_link @ CAMERA_OFFSET
    r_cam = g.camera_rotation_in_world(r_link)

    keypoints = np.array(light_bar_keypoints(args.model))
    world = (r_plate @ keypoints.T).T + t_plate
    measured = (r_cam.T @ (world - cam_pos).T).T
    centre = r_cam.T @ (t_plate - cam_pos)
    hw, hh = CV_WIDTH / 2.0, CV_HEIGHT / 2.0
    fixture = np.array([[-hw, hh, 0.0], [-hw, -hh, 0.0], [hw, -hh, 0.0], [hw, hh, 0.0]])
    # Expected plate axes in the world: +z away from the camera, horizontal for an upright plate and
    # tilt-deg below horizontal for a leaning one; y "down" in the plate plane; x = y cross z.
    away = t_plate - cam_pos
    away[2] = 0.0
    away /= np.linalg.norm(away)
    tilt = np.radians(args.tilt_deg)
    z_axis = np.cos(tilt) * away + np.array([0.0, 0.0, -np.sin(tilt)])
    down = np.array([0.0, 0.0, -1.0])
    y_axis = down - np.dot(down, z_axis) * z_axis
    y_axis /= np.linalg.norm(y_axis)
    r_expected = np.column_stack([np.cross(y_axis, z_axis), y_axis, z_axis])
    expected = (r_cam.T @ ((r_expected @ fixture.T).T + t_plate - cam_pos).T).T
    axes = r_expected.T @ r_plate   # Gazebo plate axes in the expected frame; identity when they agree

    print(f'plate world pose: position {np.round(t_plate, 4)}')
    print(f'camera optical origin (world): {np.round(cam_pos, 4)}')
    print('Gazebo plate axes in the expected plate frame (identity = x right, y down, z into the robot):')
    print(np.round(axes, 4))
    print(f'{"corner":>8} {"camera-frame keypoint (mm)":>36} {"CV fixture expectation (mm)":>36} {"error mm":>9}')
    worst = 0.0
    for i, (m, e) in enumerate(zip(measured, expected)):
        err = float(np.linalg.norm(m - e)) * 1000.0
        worst = max(worst, err)
        print(f'{i:>8} {np.array2string(m * 1000, precision=2):>36} {np.array2string(e * 1000, precision=2):>36} {err:9.4f}')
    print(f'plate-frame keypoints from the model (mm): {np.round(keypoints * 1000, 2).tolist()}')
    axis_err = float(np.abs(axes - np.eye(3)).max())
    ok = worst < args.tolerance_mm and axis_err < 1e-3
    print(f"{'PASS' if ok else 'FAIL'}  largest corner error {worst:.4f} mm (limit {args.tolerance_mm} mm), "
          f'largest axis deviation {axis_err:.2e}')
    node.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
