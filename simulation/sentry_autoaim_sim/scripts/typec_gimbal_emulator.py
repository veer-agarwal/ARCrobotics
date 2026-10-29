#!/usr/bin/env python3
"""Simulated Jetson-to-Type-C link and Type C gimbal control for the auto-aim simulation.

transport=serial: the unchanged production stm32_serial_bridge speaks SP/ST over
serial_port (PTY). This node consumes only serial commands and returns measured
feedback as SP packets; the production bridge owns gimbal/attitude. The same
firmware model and Gazebo joint commands are used in both modes.

transport=ros (baseline): replaces stm32_serial_bridge and the Type C board, with:
  in   aim_solution (cv_auto_aim_interfaces/AimSolution), validated like
       stm32_serial_bridge_node.cpp handle_solution(): has_solution, output_mode "absolute", frame
       gimbal_inertial, increasing stamp no older than command_timeout_s, finite angles. An accepted
       solution is an aim packet; an invalid one, or none for command_timeout_s, is a no-target packet.
  out  gimbal/attitude (cv_auto_aim_interfaces/GimbalAttitude) at attitude_rate Hz: the attitude of
       pitch_link measured from TF, as the IMU reports it, stamped (now - attitude_stamp_offset_s) like
       the bridge's receive-time stamp; and the gimbal joint commands gimbal/yaw_cmd, gimbal/pitch_cmd.

mode=fixed (gimbal_mode:=fixed, the default): the gimbal does not move, so the firmware filter/slew port
and the plant are bypassed (there is no loop for them to close). The node publishes a constant
gimbal/attitude from camera_pose and, for every solution the bridge would accept, the commanded aim
relative to camera_pose on /aim/commanded (geometry_msgs/Vector3Stamped: x yaw, y pitch in degrees,
+yaw right, +pitch up; header.stamp = the solution's capture stamp). No joint commands are sent.

mode=tracking: inside, every 5 ms (the Type C command task): sentry_autoaim_sim.typec.TypeCVision (filter, slew limiter,
pitch clamp; ported from the firmware, see config/typec_sentry.yaml), then a FirstOrderPlant per axis
for the motor loops. The plant angle is a world (IMU) angle; the yaw joint command subtracts the
chassis yaw, so the gimbal holds its world heading while the chassis turns, as the IMU loop does.
"""
import math
import sys

import rclpy
from cv_auto_aim_interfaces.msg import AimSolution, GimbalAttitude
from geometry_msgs.msg import Vector3Stamped
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Float64
from tf2_ros import Buffer, TransformException, TransformListener

from sentry_autoaim_sim import geometry as g
from sentry_autoaim_sim.camera import parse_camera_pose
from sentry_autoaim_sim.typec import FirstOrderPlant, TypeCVision
from sentry_autoaim_sim.typec_serial import TypeCSerial

FIRMWARE_PARAMS = {
    'variant': 'accel_limited', 'yaw_max_slew_deg_s': 60.0, 'pitch_max_slew_deg_s': 60.0,
    'yaw_max_accel_deg_s2': 360.0, 'pitch_max_accel_deg_s2': 240.0, 'slew_error_gain_s': 8.0,
    'target_filter_alpha': 0.20, 'target_vel_filter_alpha': 0.20, 'target_acc_filter_alpha': 0.35,
    'vel_lead_time_s': 0.0, 'use_accel_lead': False, 'tracking_keep_s': 0.2,
    'pitch_max_deg': 25.0, 'pitch_min_deg': -28.0, 'ctrl_dt_s': 0.005,
}


class TypeCGimbalEmulator(Node):
    def __init__(self):
        super().__init__('typec_gimbal_emulator')
        for name, value in FIRMWARE_PARAMS.items():
            self.declare_parameter('firmware.' + name, value)
        node_params = {
            'plant_tau_s': 0.035, 'plant_max_rate_deg_s': 0.0, 'attitude_rate': 100.0,
            'attitude_stamp_offset_s': 0.0, 'command_timeout_s': 0.25, 'world_frame': 'odom',
            'base_frame': 'base_footprint', 'gimbal_link': 'pitch_link', 'mode': 'tracking',
            'camera_pose': '', 'transport': 'ros', 'serial_port': '/tmp/arc_typec',
        }
        for name, value in node_params.items():
            self.declare_parameter(name, value)
        self.p = {name: self.get_parameter(name).value for name in node_params}
        if self.p['mode'] not in ('fixed', 'tracking'):
            raise ValueError('mode must be fixed or tracking')
        self.fixed = self.p['mode'] == 'fixed'
        if self.p['transport'] not in ('ros', 'serial'):
            raise ValueError('transport must be ros or serial')
        if self.fixed and self.p['transport'] == 'serial':
            raise ValueError('serial Type C requires a moving tracking gimbal')
        self.serial = TypeCSerial(self.p['serial_port']) if self.p['transport'] == 'serial' else None
        firmware = {name: self.get_parameter('firmware.' + name).value for name in FIRMWARE_PARAMS}
        self.board = TypeCVision(**firmware)
        self.dt = firmware['ctrl_dt_s']
        self.yaw_plant = FirstOrderPlant(self.p['plant_tau_s'], self.p['plant_max_rate_deg_s'])
        self.pitch_plant = FirstOrderPlant(self.p['plant_tau_s'], self.p['plant_max_rate_deg_s'])
        if self.fixed:
            _, r_cam = parse_camera_pose(self.p['camera_pose'])
            yaw, pitch, roll = g.attitude_from_rotation(g.WORLD_TO_INERTIAL @ r_cam)
            self.fixed_attitude = (math.degrees(yaw), math.degrees(pitch), roll)
            self.get_logger().info(
                f"fixed camera at {self.p['camera_pose']}: attitude yaw {self.fixed_attitude[0]:.2f} deg, "
                f"pitch {self.fixed_attitude[1]:.2f} deg; firmware port bypassed, no joint commands")
        else:
            self.get_logger().info(
            f"firmware variant {firmware['variant']}: slew {firmware['yaw_max_slew_deg_s']:g}/"
            f"{firmware['pitch_max_slew_deg_s']:g} deg/s, filter alpha {firmware['target_filter_alpha']:g}; "
            f"plant tau {self.p['plant_tau_s']:g} s (uncalibrated)")

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.yaw_pub = self.create_publisher(Float64, 'gimbal/yaw_cmd', 10)
        self.pitch_pub = self.create_publisher(Float64, 'gimbal/pitch_cmd', 10)
        self.attitude_pub = (None if self.serial else
                             self.create_publisher(GimbalAttitude, 'gimbal/attitude', 100))
        self.commanded_pub = self.create_publisher(Vector3Stamped, '/aim/commanded', 10)
        if self.serial:
            self.get_logger().info(f'virtual Type C SP/ST PTY: {self.p["serial_port"]}; '
                                   'commands and feedback use the production serial bridge')
        else:
            self.create_subscription(AimSolution, 'aim_solution', self.on_solution, 10)

        self.measured = None          # (yaw_total_deg, pitch_deg, roll_rad) from TF
        self.chassis_yaw = 0.0        # world yaw of base_footprint, ROS sign (rad)
        self.last_yaw_wrapped = None
        self.yaw_turns = 0
        self.initialized = False
        self.last_solution_stamp_ns = 0
        self.last_valid_time = None
        self.has_target = False
        self.yaw_joint_cmd = 0.0
        self.previous_plant = None
        self.previous_measurement = None
        self.rates = (0.0, 0.0)
        if self.fixed:
            self.measured = self.fixed_attitude
        else:
            self.create_timer(self.dt, self.control_tick)
        self.create_timer(1.0 / self.p['attitude_rate'], self.publish_attitude)

    # ---- measurement ---------------------------------------------------------------------------
    def measure(self):
        try:
            link = self.tf_buffer.lookup_transform(self.p['world_frame'], self.p['gimbal_link'], Time())
            base = self.tf_buffer.lookup_transform(self.p['world_frame'], self.p['base_frame'], Time())
        except TransformException:
            return False
        q = link.transform.rotation
        yaw, pitch, roll = g.attitude_of_link(g.quaternion_to_matrix(q.x, q.y, q.z, q.w))
        yaw_deg = math.degrees(yaw)
        if self.last_yaw_wrapped is not None:
            jump = yaw_deg - self.last_yaw_wrapped
            if jump > 180.0:
                self.yaw_turns -= 1
            elif jump < -180.0:
                self.yaw_turns += 1
        self.last_yaw_wrapped = yaw_deg
        self.measured = (yaw_deg + 360.0 * self.yaw_turns, math.degrees(pitch), roll)
        if self.serial:
            stamp = Time.from_msg(link.header.stamp).nanoseconds
            if self.previous_measurement is not None:
                previous_stamp, previous_yaw, previous_pitch = self.previous_measurement
                if stamp > previous_stamp:
                    dt = (stamp - previous_stamp) * 1e-9
                    self.rates = (math.radians(self.measured[0] - previous_yaw) / dt,
                                  math.radians(self.measured[1] - previous_pitch) / dt)
            self.previous_measurement = (stamp, *self.measured[:2])
        qb = base.transform.rotation
        rb = g.quaternion_to_matrix(qb.x, qb.y, qb.z, qb.w)
        self.chassis_yaw = math.atan2(rb[1, 0], rb[0, 0])
        return True

    # ---- the serial bridge -------------------------------------------------------------------
    def on_solution(self, msg):
        if self.measured is None:
            return
        now_ns = self.get_clock().now().nanoseconds
        stamp_ns = Time.from_msg(msg.header.stamp).nanoseconds
        age_ns = now_ns - stamp_ns
        valid = (msg.has_solution and msg.output_mode == 'absolute' and msg.header.frame_id == 'gimbal_inertial'
                 and stamp_ns > self.last_solution_stamp_ns and stamp_ns > 0
                 and 0 <= age_ns <= int(self.p['command_timeout_s'] * 1e9)
                 and math.isfinite(msg.yaw) and math.isfinite(msg.pitch))
        now = now_ns * 1e-9
        yaw, pitch, _ = self.measured
        if self.fixed:
            # Commanded aim relative to the fixed camera; nothing to drive.
            if valid:
                self.last_solution_stamp_ns = stamp_ns
                out = Vector3Stamped()
                out.header.stamp = msg.header.stamp
                out.header.frame_id = 'camera_pose'
                out.vector.x = math.degrees(g.wrap_angle(msg.yaw - math.radians(yaw)))
                out.vector.y = math.degrees(msg.pitch) - pitch
                self.commanded_pub.publish(out)
            return
        if valid:
            self.last_solution_stamp_ns = stamp_ns
            self.last_valid_time = now
            self.has_target = True
            self.board.on_packet(now, math.degrees(msg.yaw), math.degrees(msg.pitch), yaw, pitch, aim=True)
        elif self.has_target or self.last_valid_time is None:
            self.has_target = False
            self.board.on_packet(now, 0.0, 0.0, yaw, pitch, aim=False)

    # ---- the Type C command task and motors ----------------------------------------------------
    def control_tick(self):
        if not self.measure():
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        yaw, pitch, _ = self.measured
        if not self.initialized:
            self.yaw_plant.angle, self.pitch_plant.angle = yaw, pitch
            self.board.hold(yaw, pitch)
            self.initialized = True
        if self.serial:
            for mode, target_yaw, target_pitch in self.serial.receive():
                self.has_target = mode != 0
                self.last_valid_time = now
                self.board.on_packet(now, math.degrees(target_yaw), math.degrees(target_pitch),
                                     yaw, pitch, aim=self.has_target)
        # The bridge sends a no-target packet once commands stop arriving.
        if self.has_target and now - self.last_valid_time > self.p['command_timeout_s']:
            self.has_target = False
            self.board.on_packet(now, 0.0, 0.0, yaw, pitch, aim=False)
        yaw_cmd, pitch_cmd = self.board.tick(now, yaw, pitch)
        plant = (self.yaw_plant.step(yaw_cmd, self.dt), self.pitch_plant.step(pitch_cmd, self.dt))
        if self.previous_plant is not None and not self.serial:
            self.rates = tuple(math.radians(a - b) / self.dt for a, b in zip(plant, self.previous_plant))
        self.previous_plant = plant

        # World yaw (+right, deg) -> yaw joint (ROS, +left) relative to the chassis, kept continuous.
        desired = -math.radians(plant[0]) - self.chassis_yaw
        self.yaw_joint_cmd += g.wrap_angle(desired - self.yaw_joint_cmd)
        self.yaw_pub.publish(Float64(data=self.yaw_joint_cmd))
        # IMU pitch (+up) -> pitch joint (+nose down). Chassis tilt is not compensated.
        self.pitch_pub.publish(Float64(data=-math.radians(plant[1])))

    def publish_attitude(self):
        if self.measured is None:
            return
        yaw_deg, pitch_deg, roll = self.measured
        if self.serial:
            self.serial.feedback(g.wrap_angle(math.radians(yaw_deg)), math.radians(pitch_deg),
                                 roll, *self.rates)
            return
        now = self.get_clock().now()
        msg = GimbalAttitude()
        msg.header.stamp = Time(nanoseconds=now.nanoseconds - int(self.p['attitude_stamp_offset_s'] * 1e9)).to_msg()
        msg.header.frame_id = 'gimbal_inertial'
        msg.receive_stamp_ns = now.nanoseconds
        msg.source_timestamped = False
        msg.valid = True
        msg.yaw = g.wrap_angle(math.radians(yaw_deg))
        msg.pitch = math.radians(pitch_deg)
        msg.roll = roll
        msg.yaw_rate, msg.pitch_rate = self.rates
        self.attitude_pub.publish(msg)

    def destroy_node(self):
        if self.serial:
            self.get_logger().info(f'Type C serial: {self.serial.parser.frames} valid commands, '
                                   f'{self.serial.parser.rejected} rejected')
            self.serial.close()
            self.serial = None
        return super().destroy_node()


def main():
    rclpy.init(args=sys.argv)
    node = TypeCGimbalEmulator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
