#!/usr/bin/env python3
"""Check robot 2 (target:=robot) in a running simulation. One PASS/FAIL line per check, exit 1 on a FAIL.

  plates   every plate pose topic publishes at about 200 Hz (simulation time)
  layout   the four plates Gazebo reports sit where geometry.TargetGeometry and CV_Detection put them:
           the body centre and heading are taken from the plates themselves (their mean centre, plate 0's
           facing), then every plate is compared with TargetGeometry(4, 0.26 m, 15 deg) at that pose
  cloud    the Sentry's Odin1 sees robot 2: points of /odin1/cloud_raw (moved to odom with TF) inside
           robot 2's footprint (--min-points; skip with --min-points 0 when robot 2 is out of view)
  armors   the ground-truth detector's messages: how many armors per message (two plates of a spinning
           robot 2 are often in view together); --min-max-armors to require at least that many at times
  aim      share of aim_solution messages with has_solution, and the spin rate of robot 2's yaw joint

  ros2 run sentry_autoaim_sim check_robot_target.py [--window 5] [--min-points 20] [--min-max-armors 1]
"""
import argparse
import math
import sys
import time

import numpy as np
import rclpy
from cv_auto_aim_interfaces.msg import AimSolution, Armors
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState, PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformException, TransformListener

from sentry_autoaim_sim import geometry as g
from sentry_autoaim_sim import robot_model as rm
from sentry_autoaim_sim.target_model import JOINT_NAMES, JOINT_STATE_TOPIC


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--window', type=float, default=5.0, help='wall seconds to record (default 5)')
    parser.add_argument('--min-points', type=int, default=20)
    parser.add_argument('--min-max-armors', type=int, default=1)
    parser.add_argument('--tolerance-mm', type=float, default=1.0)
    parser.add_argument('--cloud-topic', default='/odin1/cloud_raw')
    args, _ = parser.parse_known_args()

    rclpy.init()
    node = Node('check_robot_target', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
    tf = Buffer()
    TransformListener(tf, node)
    topics = rm.plate_topics()
    plates = {i: [] for i in range(len(topics))}
    for i, topic in enumerate(topics):
        node.create_subscription(Odometry, topic, lambda m, i=i: plates[i].append(m), 400)
    clock, joints, clouds, armors, solutions = [], [], [], [], []
    node.create_subscription(Clock, '/clock', lambda m: clock.append(Time.from_msg(m.clock).nanoseconds * 1e-9), 50)
    node.create_subscription(JointState, JOINT_STATE_TOPIC, joints.append, 400)
    node.create_subscription(PointCloud2, args.cloud_topic, clouds.append, 5)
    node.create_subscription(Armors, 'detector/armors', armors.append, 200)
    node.create_subscription(AimSolution, 'aim_solution', solutions.append, 200)

    end = time.monotonic() + args.window
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.02)
    results = []

    def report(ok, name, detail):
        results.append(ok)
        print(f"{'PASS' if ok else 'FAIL'}  {name:<10} {detail}", flush=True)

    # ---- plates: rate -----------------------------------------------------------------------------
    # From the median interval between message stamps (simulation time), so messages this script drops
    # while it is busy (a 1.4 MB cloud is decoded in Python) do not read as a slower publisher.
    def stamp_rate(messages):
        stamps = np.array([Time.from_msg(m.header.stamp).nanoseconds * 1e-9 for m in messages])
        steps = np.diff(stamps)
        steps = steps[steps > 0]
        return 1.0 / float(np.median(steps)) if len(steps) else 0.0

    sim_span = (clock[-1] - clock[0]) if len(clock) > 1 else 0.0
    rates = [stamp_rate(plates[i]) for i in plates]
    report(all(abs(r - 200.0) <= 30.0 for r in rates), 'plates',
           'Hz sim time: ' + ', '.join(f'{r:.0f}' for r in rates) + f' over {sim_span:.1f} sim s '
           f'({", ".join(str(len(plates[i])) for i in plates)} messages received)')

    # ---- layout -----------------------------------------------------------------------------------
    # The four plates come on separate topics, so their newest messages can be
    # a simulation step apart; on a spinning robot (3 rad/s, 200 Hz) that alone
    # is 15 mrad and 3.9 mm. Compare one instant: the newest stamp all four share.
    def stamp(message):
        return Time.from_msg(message.header.stamp).nanoseconds
    shared = (set.intersection(*(set(map(stamp, plates[i])) for i in plates))
              if all(plates[i] for i in plates) else set())
    if shared:
        instant = max(shared)
        latest = [next(m for m in reversed(plates[i]) if stamp(m) == instant).pose.pose
                  for i in plates]
        centers = np.array([[p.position.x, p.position.y, p.position.z] for p in latest])
        rotations = [g.quaternion_to_matrix(p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w)
                     for p in latest]
        cx, cy, cz = centers.mean(axis=0)
        normal0 = -rotations[0][:, 2]
        yaw = math.atan2(normal0[1], normal0[0])
        expected = g.TargetGeometry(count=len(topics), radius_a=rm.ARMOR_RADIUS_M, radius_b=rm.ARMOR_RADIUS_M,
                                    tilt=rm.PLATE_TILT_RAD).plates(cx, cy, cz, yaw)
        worst_mm = max(float(np.linalg.norm(c - e.center)) * 1000.0 for c, e in zip(centers, expected))
        worst_axis = max(float(np.abs(r - e.rotation).max()) for r, e in zip(rotations, expected))
        report(worst_mm < args.tolerance_mm and worst_axis < 1e-3, 'layout',
               f'body ({cx:.3f}, {cy:.3f}, {cz:.3f}) yaw {math.degrees(yaw):.1f} deg; largest plate offset '
               f'{worst_mm:.3f} mm, largest axis deviation {worst_axis:.1e} vs TargetGeometry(4, '
               f'{rm.ARMOR_RADIUS_M} m, {math.degrees(rm.PLATE_TILT_RAD):.0f} deg)')
    else:
        report(False, 'layout', 'not every plate published at one shared time')
        cx = cy = None

    # ---- cloud --------------------------------------------------------------------------------------
    if args.min_points > 0:
        inside = 0
        if clouds and cx is not None:
            cloud = clouds[-1]
            try:
                transform = tf.lookup_transform('odom', cloud.header.frame_id, Time())
                q, t = transform.transform.rotation, transform.transform.translation
                r = g.quaternion_to_matrix(q.x, q.y, q.z, q.w)
                points = np.array([[p[0], p[1], p[2]] for p in point_cloud2.read_points(
                    cloud, field_names=('x', 'y', 'z'), skip_nans=True)], dtype=float)
                if len(points):
                    points = points[np.isfinite(points).all(axis=1)]
                    world = (r @ points.T).T + np.array([t.x, t.y, t.z])
                    near = np.hypot(world[:, 0] - cx, world[:, 1] - cy) < 0.45
                    height = (world[:, 2] > rm.COLLISION_BOTTOM_Z - 0.02) & (world[:, 2] < 0.40)
                    inside = int(np.count_nonzero(near & height))
            except TransformException as error:
                print(f'      cloud: no TF odom <- {cloud.header.frame_id}: {error}')
        report(inside >= args.min_points, 'cloud',
               f'{inside} Odin1 points on robot 2 (need {args.min_points}; {len(clouds)} clouds)')

    # ---- armors -------------------------------------------------------------------------------------
    counts = [len(m.armors) for m in armors]
    numbers = {a.armor_number for m in armors for a in m.armors}
    histogram = {n: counts.count(n) for n in sorted(set(counts))}
    report(bool(counts) and max(counts) >= args.min_max_armors and numbers <= {3}, 'armors',
           f'{len(counts)} messages, armors per message {histogram}, armor_number {sorted(numbers)}')

    # ---- aim and spin -------------------------------------------------------------------------------
    with_solution = sum(1 for s in solutions if s.has_solution)
    share = with_solution / len(solutions) if solutions else 0.0
    spin = float('nan')
    if len(joints) > 1:
        def yaw_of(msg):
            return dict(zip(msg.name, msg.position)).get(JOINT_NAMES['yaw'], float('nan'))
        dt = Time.from_msg(joints[-1].header.stamp).nanoseconds * 1e-9 - \
            Time.from_msg(joints[0].header.stamp).nanoseconds * 1e-9
        if dt > 0:
            spin = (yaw_of(joints[-1]) - yaw_of(joints[0])) / dt
    report(share > 0.5, 'aim', f'{with_solution}/{len(solutions)} aim_solution with a solution '
           f'({share:.0%}); robot 2 yaw rate {spin:+.2f} rad/s')

    node.destroy_node()
    rclpy.shutdown()
    print('ROBOT TARGET CHECK PASSED' if all(results) else 'ROBOT TARGET CHECK FAILED')
    return 0 if all(results) else 1


if __name__ == '__main__':
    sys.exit(main())
