#!/usr/bin/env python3
"""Sensor interface parity: what production consumers would receive from the
simulated Odin1 and camera, against the robot's interface. Listens only.

  lidar   /odin1/cloud_raw: frame lidar, the Odin1 driver fields in order (x/y/z
          FLOAT32, intensity UINT8, confidence UINT16, offset_time FLOAT32), at
          most 240 x 180 points, increasing stamps, rate against the simulator's
          10 Hz and the robot's 4-10 Hz (reported, not failed)
  imu     /odin1/imu: frame imu, unit quaternion, gravity on the accelerometer
          (REP 145: about +9.8 m/s^2 when still), rate against 400 Hz (reported)
  odom    /robot/odometry: odom -> base_footprint, 50 Hz
  camera  (--camera) /camera/image and /camera/camera_info: 640 x 480, the
          intrinsics the contract gives (fx = width / (2 tan(hfov / 2))), the
          same stamp and optical frame on both

    check_sensor_parity.py [--window 3] [--camera]
"""
import argparse
import json
import math
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, Imu, PointCloud2

# (name, PointField datatype) of /odin1/cloud_raw in the Odin1 driver's order
# (simulation/sentry_sim/sentry_sim/odin1_cloud.py): 7 FLOAT32, 2 UINT8, 4 UINT16.
ODIN1_LAYOUT = [('x', 7), ('y', 7), ('z', 7), ('intensity', 2), ('confidence', 4),
                ('offset_time', 7)]


def rate_of(messages):
    stamps = [Time.from_msg(m.header.stamp).nanoseconds * 1e-9 for m in messages]
    span = stamps[-1] - stamps[0] if len(stamps) > 1 else 0.0
    return ((len(stamps) - 1) / span if span > 0 else 0.0,
            all(b > a for a, b in zip(stamps, stamps[1:])))


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--window', type=float, default=3.0)
    parser.add_argument('--camera', action='store_true')
    parser.add_argument('--camera-hfov', type=float, default=1.2)
    args, _ = parser.parse_known_args()
    rclpy.init()
    node = Node('arc_check_sensors',
                parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
    got = {'cloud': [], 'imu': [], 'odom': [], 'image': [], 'info': []}
    node.create_subscription(PointCloud2, '/odin1/cloud_raw', got['cloud'].append, qos_profile_sensor_data)
    node.create_subscription(Imu, '/odin1/imu', got['imu'].append, qos_profile_sensor_data)
    node.create_subscription(Odometry, '/robot/odometry', got['odom'].append, 50)
    if args.camera:
        node.create_subscription(Image, '/camera/image', got['image'].append, qos_profile_sensor_data)
        node.create_subscription(CameraInfo, '/camera/camera_info', got['info'].append, 10)
    end = time.monotonic() + args.window + 1.0
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.01)
    results, ok = {}, True

    def report(name, passed, detail, measured=None):
        nonlocal ok
        ok &= bool(passed)
        results[name] = {'pass': bool(passed), 'detail': detail, 'measured': measured or {}}
        print(f"{'PASS' if passed else 'FAIL'}  {name:<7} {detail}", flush=True)

    clouds = got['cloud']
    if len(clouds) < 2:
        report('lidar', False, f'{len(clouds)} clouds')
    else:
        c = clouds[-1]
        rate, increasing = rate_of(clouds)
        layout = [(f.name, f.datatype) for f in c.fields] == ODIN1_LAYOUT
        points = c.width * c.height
        report('lidar', {m.header.frame_id for m in clouds} == {'lidar'} and layout and increasing
               and points <= 240 * 180,
               f'frame lidar, fields {[f.name for f in c.fields]}, {points} points, {rate:.1f} Hz '
               f'(simulator 10, robot 4-10)', {'rate_hz': round(rate, 2), 'points': points})
    imus = got['imu']
    if len(imus) < 10:
        report('imu', False, f'{len(imus)} IMU messages')
    else:
        rate, increasing = rate_of(imus)
        last = imus[-1]
        q = last.orientation
        norm = math.sqrt(q.x ** 2 + q.y ** 2 + q.z ** 2 + q.w ** 2)
        a = last.linear_acceleration
        accel = math.sqrt(a.x ** 2 + a.y ** 2 + a.z ** 2)
        report('imu', {m.header.frame_id for m in imus} == {'imu'} and increasing
               and abs(norm - 1.0) < 1e-3 and 8.3 < accel < 11.3,
               f'frame imu, |q| {norm:.4f}, |a| {accel:.2f} m/s2, {rate:.0f} Hz (simulator and robot 400)', {'rate_hz': round(rate, 1)})
    odoms = got['odom']
    if len(odoms) < 5:
        report('odom', False, f'{len(odoms)} odometry messages')
    else:
        rate, increasing = rate_of(odoms)
        frames = {(m.header.frame_id, m.child_frame_id) for m in odoms}
        report('odom', frames == {('odom', 'base_footprint')} and abs(rate - 50) <= 10 and increasing,
               f'{sorted(frames)}, {rate:.1f} Hz', {'rate_hz': round(rate, 1)})
    if args.camera:
        images, infos = got['image'], got['info']
        if len(images) < 2 or not infos:
            report('camera', False, f'{len(images)} images, {len(infos)} camera infos')
        else:
            rate, _ = rate_of(images)
            info, image = infos[-1], images[-1]
            fx_want = info.width / (2 * math.tan(args.camera_hfov / 2))
            k = info.k
            stamps = {Time.from_msg(i.header.stamp).nanoseconds for i in infos}
            same_stamp = any(Time.from_msg(i.header.stamp).nanoseconds in stamps for i in images)
            report('camera', (image.width, image.height) == (info.width, info.height) == (640, 480)
                   and abs(k[0] - fx_want) < 0.5 and abs(k[4] - fx_want) < 0.5
                   and image.header.frame_id == info.header.frame_id and same_stamp,
                   f'{image.width} x {image.height} {image.encoding}, fx {k[0]:.1f} (contract '
                   f'{fx_want:.1f}), frame {image.header.frame_id}, {rate:.1f} Hz, image/info stamps '
                   f'paired {same_stamp}', {'rate_hz': round(rate, 1), 'fx': k[0]})
    print('PARITY_JSON ' + json.dumps({'sensors': {'pass': ok, 'checks': results}}))
    node.destroy_node()
    rclpy.try_shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
