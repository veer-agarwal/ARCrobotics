#!/usr/bin/env python3
"""Save one frame of the simulated camera (camera_mode:=gazebo) and measure the target plate in it.

Writes /image_raw to a PNG (default ~/sentry_autoaim_runs/camera_frame.png), prints the camera_info
frame and K, and finds the two light bars by colour (blue for team red, red for team blue): their pixel
columns, the bar spacing and the plate width estimated from it (plate body 140 mm / bar spacing 135 mm).

  ros2 run sentry_autoaim_sim save_camera_frame.py [--out PATH] [--bars blue|red]
"""
import argparse
import os
import sys
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--out', default=os.path.expanduser('~/sentry_autoaim_runs/camera_frame.png'))
    parser.add_argument('--bars', choices=('blue', 'red'), default='blue')
    parser.add_argument('--timeout', type=float, default=60.0)
    parser.add_argument('--skip', type=int, default=30, help='frames to skip while the scene settles')
    args, _ = parser.parse_known_args()
    rclpy.init()
    node = Node('save_camera_frame', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
    images, infos = [], []
    node.create_subscription(Image, '/image_raw', images.append, 5)
    node.create_subscription(CameraInfo, '/camera_info', infos.append, 5)
    end = time.monotonic() + args.timeout
    while time.monotonic() < end and (len(images) <= args.skip or not infos):
        rclpy.spin_once(node, timeout_sec=0.05)
    if len(images) <= args.skip or not infos:
        print(f'FAIL  {len(images)} images, {len(infos)} camera_info messages within the timeout')
        return 1
    msg, info = images[-1], infos[-1]
    channels = 3 if msg.encoding in ('rgb8', 'bgr8') else 4
    frame = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(msg.height, msg.step // 1)[:, :msg.width * channels]
    frame = frame.reshape(msg.height, msg.width, channels)[:, :, :3]
    bgr = frame[:, :, ::-1].copy() if msg.encoding.startswith('rgb') else frame.copy()
    os.makedirs(os.path.dirname(args.out), exist_ok=True)
    cv2.imwrite(args.out, bgr)
    print(f'saved {args.out}: {msg.width}x{msg.height} {msg.encoding}, frame_id {msg.header.frame_id}')
    print(f'camera_info frame_id {info.header.frame_id}, K {np.round(np.array(info.k).reshape(3, 3), 2).tolist()}')

    b, g, r = (bgr[:, :, i].astype(int) for i in range(3))
    mask = (b > 150) & (r < 80) if args.bars == 'blue' else (r > 150) & (b < 80) & (g < 80)
    columns = np.where(mask.any(axis=0))[0]
    if columns.size == 0:
        print('FAIL  no light-bar pixels found')
        return 1
    groups = np.split(columns, np.where(np.diff(columns) > 2)[0] + 1)
    centres = [float(gr.mean()) for gr in groups]
    rows = np.where(mask.any(axis=1))[0]
    print(f'light bars ({args.bars}): {len(groups)} column groups at x = {[round(c, 1) for c in centres]}, '
          f'rows {rows.min()}-{rows.max()}')
    if len(groups) != 2:
        print('FAIL  expected two light bars')
        return 1
    spacing = abs(centres[1] - centres[0])
    width = spacing * 140.0 / 135.0
    ok = width >= 20.0
    print(f"{'PASS' if ok else 'FAIL'}  both light bars visible, spacing {spacing:.1f} px, plate about "
          f'{width:.1f} px wide (need >= 20)')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
