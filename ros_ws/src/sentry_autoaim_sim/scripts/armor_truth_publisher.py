#!/usr/bin/env python3
"""Publish exact Gazebo poses of the target's armor panels, as an array, on /sim/armor_truth.

Gazebo knows where every panel is; this makes that available to any validator, plot or test without
asking the perception stack. The source is the pose the armor_plate model publishes
(/aim_target/plate_pose, 200 Hz, written by the OdometryPublisher that target_model.prepare_plate_model
adds to the per-colour plate copy), so the truth is the simulator's own state, not a reconstruction.

Message: vision_msgs/msg/Detection3DArray, one Detection3D per panel. It is a standard array message,
so adding robots or panels adds entries and never fields or topics:
  header.stamp      simulation time of the pose (use_sim_time; no wall clock anywhere)
  header.frame_id   world_frame, the simulation world frame the launch publishes as odom
  detections[i].id                         '<robot>/armor_<index>', stable and unique
  detections[i].results[0].hypothesis      class_id '<team>:<armor_number>', score 1.0 (ground truth)
  detections[i].results[0].pose.pose       the panel pose, same as bbox.center
  detections[i].bbox.center                panel pose: CV_Detection's plate frame, x right, y down,
                                           +z into the robot, origin at the front face centre
  detections[i].bbox.size                  plate body width, height, thickness from the model file

The simulated target carries ONE armor panel today (sentry_autoaim_sim/target_model.py), so the array
has one entry. Nothing here invents panels the simulator does not have.

Needs ros-humble-vision-msgs. autoaim_sim.launch.py leaves this node out, with a warning, when the
package is missing, so a host without it runs exactly as before (armor_truth:=false does the same).
"""
import os
import sys

import rclpy
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose

from sentry_autoaim_sim import geometry as g
from sentry_autoaim_sim import truth as t
from sentry_autoaim_sim.target_model import PLATE_POSE_TOPIC


class ArmorTruthPublisher(Node):
    def __init__(self):
        super().__init__('armor_truth_publisher')
        sim_share = get_package_share_directory('sentry_sim')
        params = {
            'world_frame': 'odom', 'robot': t.DEFAULT_ROBOT, 'team': '', 'armor_number': 3,
            'panel_index': 0, 'rate': 50.0,
            'plate_model': os.path.join(sim_share, 'models', 'armor_plate', 'model.sdf'),
        }
        for name, value in params.items():
            self.declare_parameter(name, value)
        self.p = {name: self.get_parameter(name).value for name in params}
        self.size = t.plate_panel_size(self.p['plate_model'])
        # Decimate the 200 Hz source instead of republishing on a timer, so every message keeps the
        # simulation time of the pose it carries.
        self.period = 1.0 / float(self.p['rate']) if self.p['rate'] > 0 else 0.0
        self.last_sent = None
        self.count = 0
        self.pub = self.create_publisher(Detection3DArray, t.PANEL_TRUTH_TOPIC, 10)
        self.create_subscription(Odometry, PLATE_POSE_TOPIC, self.on_plate, 50)
        self.get_logger().info(
            f"{t.PANEL_TRUTH_TOPIC}: 1 panel of {self.p['robot']} (team {self.p['team'] or 'unset'}, "
            f"armor {self.p['armor_number']}), plate {self.size[0]:.3f} x {self.size[1]:.3f} m, "
            f"frame {self.p['world_frame']}, {self.p['rate']:g} Hz")

    def on_plate(self, msg):
        stamp = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        if self.last_sent is not None and stamp - self.last_sent < self.period:
            return
        self.last_sent = stamp
        pose = msg.pose.pose
        rotation = g.quaternion_to_matrix(pose.orientation.x, pose.orientation.y, pose.orientation.z,
                                          pose.orientation.w)
        panel = t.panel_record((pose.position.x, pose.position.y, pose.position.z), rotation, self.size,
                               stamp, robot=self.p['robot'], index=self.p['panel_index'],
                               team=self.p['team'], armor_number=self.p['armor_number'])
        out = Detection3DArray()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.p['world_frame']
        out.detections.append(self.detection(panel, out.header, pose))
        self.pub.publish(out)
        self.count += 1

    def detection(self, panel, header, pose):
        detection = Detection3D()
        detection.header = header
        detection.id = panel['key']
        hypothesis = ObjectHypothesisWithPose()
        hypothesis.hypothesis.class_id = panel['class_id']
        hypothesis.hypothesis.score = 1.0
        hypothesis.pose.pose = pose
        detection.results.append(hypothesis)
        detection.bbox.center = pose
        detection.bbox.size.x, detection.bbox.size.y, detection.bbox.size.z = panel['size']
        return detection


def main():
    rclpy.init(args=sys.argv)
    node = ArmorTruthPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
