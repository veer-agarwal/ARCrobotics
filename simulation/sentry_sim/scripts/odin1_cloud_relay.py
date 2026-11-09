#!/usr/bin/env python3
"""Republish the bridged Gazebo lidar cloud as /odin1/cloud_raw in the Odin1 driver's point layout.

    gz /odin1/lidar/points -> ros_gz_bridge -> /arc/sim/odin1/cloud_gz (x y z intensity ring)
        -> odin1_cloud_relay.py -> /odin1/cloud_raw (x y z | intensity u8 | confidence u16 |
                                                     offset_time f32), frame lidar

The packing and its fidelity limits are in sentry_sim/odin1_cloud.py. The header stamp (simulation
time) is copied unchanged; frame_id is set to the `frame_id` parameter (lidar).

Parameters
  input_topic   [/arc/sim/odin1/cloud_gz]  the bridged gpu_lidar cloud
  output_topic  [/odin1/cloud_raw]         sim.launch.py moves it under /arc/raw when the ArcSim
                                           fault layer owns the lidar channel
  frame_id      [lidar]
  drop_invalid  [false]  true: drop non-finite points (unorganized cloud) instead of passing the
                         organized 240 x 180 cloud on
"""
import array
import os
import sys

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField

try:
    from sentry_sim import odin1_cloud
except ImportError:  # run from a source checkout
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
    from sentry_sim import odin1_cloud


def output_fields():
    return [PointField(name=name, offset=offset, datatype=kind, count=1)
            for name, offset, kind in odin1_cloud.ODIN1_FIELDS]


class Odin1CloudRelay(Node):
    def __init__(self):
        super().__init__('odin1_cloud_relay',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.input_topic = self.declare_parameter('input_topic', '/arc/sim/odin1/cloud_gz').value
        self.output_topic = self.declare_parameter('output_topic', '/odin1/cloud_raw').value
        self.frame_id = self.declare_parameter('frame_id', odin1_cloud.FRAME_ID).value
        self.drop_invalid = bool(self.declare_parameter('drop_invalid', False).value)
        self.fields = output_fields()
        # Reliable, as ros_gz_bridge published /odin1/cloud_raw before this relay: checkers
        # subscribe reliably, and a best-effort publisher cannot serve a reliable subscriber.
        # Depth 2 on the input so a slow relay works on the newest cloud, not a backlog.
        self.publisher = self.create_publisher(PointCloud2, self.output_topic, QoSProfile(
            depth=10, reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(PointCloud2, self.input_topic, self.received, QoSProfile(
            depth=2, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.RELIABLE))
        self.warned = False
        self.get_logger().info(f'{self.input_topic} -> {self.output_topic} (Odin1 layout, frame '
                               f'{self.frame_id}, drop_invalid={self.drop_invalid})')

    def received(self, message):
        try:
            data, width, height, row_step, is_dense = odin1_cloud.pack(
                message.data, message.fields, message.point_step, message.width, message.height,
                message.row_step, message.is_bigendian, self.drop_invalid)
        except ValueError as error:
            if not self.warned:
                self.get_logger().error(f'cannot repack {self.input_topic}: {error}')
                self.warned = True
            return
        out = PointCloud2()
        out.header.stamp = message.header.stamp
        out.header.frame_id = self.frame_id
        out.height, out.width = height, width
        out.fields = self.fields
        out.is_bigendian = False
        out.point_step = odin1_cloud.POINT_STEP
        out.row_step = row_step
        out.is_dense = is_dense
        buffer = array.array('B')
        buffer.frombytes(data)
        out.data = buffer          # array('B') is stored without a per-byte conversion
        self.publisher.publish(out)


def main():
    rclpy.init()
    node = Odin1CloudRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
