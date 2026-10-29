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

The single-plate target (target_model.py) carries one panel, so the array has one entry. Robot 2
(target:=robot, robot_model.py) carries four, each publishing its own pose; plate_topics lists them, and
the array then has one entry per plate, '<robot>/armor_<i>', all with the same stamp: a message goes out
once every plate has reported that simulation time. Nothing here invents panels the simulator does not
have.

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
            'panel_index': 0, 'rate': 50.0, 'plate_topics': [PLATE_POSE_TOPIC],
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
        self.plate_topics = list(self.p['plate_topics'])
        self.waiting = {}               # stamp (ns) -> {plate index: Odometry}, until every plate is in
        for index, topic in enumerate(self.plate_topics):
            self.create_subscription(Odometry, topic, lambda msg, i=index: self.on_plate(msg, i), 50)
        count = len(self.plate_topics)
        self.get_logger().info(
            f"{t.PANEL_TRUTH_TOPIC}: {count} panel{'s' if count > 1 else ''} of {self.p['robot']} "
            f"(team {self.p['team'] or 'unset'}, "
            f"armor {self.p['armor_number']}), plate {self.size[0]:.3f} x {self.size[1]:.3f} m, "
            f"frame {self.p['world_frame']}, {self.p['rate']:g} Hz")

    def on_plate(self, msg, index=0):
        stamp_ns = Time.from_msg(msg.header.stamp).nanoseconds
        stamp = stamp_ns * 1e-9
        if self.last_sent is not None and stamp - self.last_sent < self.period:
            return
        plates = self.waiting.setdefault(stamp_ns, {})
        plates[index] = msg
        if len(plates) < len(self.plate_topics):
            while len(self.waiting) > 400:      # a plate that stopped publishing: bound the wait
                del self.waiting[min(self.waiting)]
            return                      # the other plates of this simulation step are still on their way
        for old in [s for s in self.waiting if s <= stamp_ns]:
            del self.waiting[old]       # this step is complete; anything older never will be
        self.last_sent = stamp
        out = Detection3DArray()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.p['world_frame']
        for i in range(len(self.plate_topics)):
            pose = plates[i].pose.pose
            rotation = g.quaternion_to_matrix(pose.orientation.x, pose.orientation.y, pose.orientation.z,
                                              pose.orientation.w)
            panel = t.panel_record((pose.position.x, pose.position.y, pose.position.z), rotation, self.size,
                                   stamp, robot=self.p['robot'],
                                   index=self.p['panel_index'] if len(self.plate_topics) == 1 else i,
                                   team=self.p['team'], armor_number=self.p['armor_number'])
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
