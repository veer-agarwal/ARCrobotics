#!/usr/bin/env python3
"""Wheel odometry for the simulated Sentry chassis (ROS 2 Humble).

Param `drive` (default swerve) selects the drivetrain: swerve | mecanum | xdrive.
For mecanum / xdrive there are no steer joints; the body twist is the least-squares
solution of the 4 wheel equations (sentry_sim.swerve_kinematics.fixed_wheel_fk).

Subscribes
    /joint_states   sensor_msgs/JointState   <m>_steer_joint position, <m>_wheel_joint velocity
    /robot/odometry           nav_msgs/Odometry        Gazebo ground truth; used to (a) initialise the wheel
                                             odom pose so both start aligned and (b) compute the error
Publishes
    /wheel_odom     nav_msgs/Odometry        frame odom_frame, child base_frame; pose integrated from
                                             the least-squares forward kinematics, twist in body frame
    /odom_error     std_msgs/Float64         planar distance (m) between the wheel-odom pose and truth
    /tf             odom_frame -> base_frame  ONLY if publish_tf:=true. Off by default because Gazebo
                                             already broadcasts the ground-truth odom->base_footprint
                                             transform; two parents for one child confuse tf2.

Parameters: drive swerve, wheel_x 0.18, wheel_y 0.18, wheel_radius 0.065, odom_frame odom,
            base_frame base_footprint, publish_tf false
"""
import math
import os
import sys

try:
    from sentry_sim.swerve_kinematics import (MODULES, module_positions, forward_kinematics,
                                              FIXED_DRIVES, fixed_wheel_fk)
except ImportError:
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    from sentry_sim.swerve_kinematics import (MODULES, module_positions, forward_kinematics,
                                              FIXED_DRIVES, fixed_wheel_fk)

try:
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import Float64
    from geometry_msgs.msg import TransformStamped
    _HAVE_ROS = True
except ImportError:  # allows py_compile without a ROS install
    _HAVE_ROS = False
    Node = object


def yaw_from_quat(q):
    """Yaw (rad) of a geometry_msgs Quaternion."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def stamp_to_s(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class WheelOdometry(Node):
    def __init__(self):
        super().__init__('wheel_odometry')
        self.declare_parameter('wheel_x', 0.18)
        self.declare_parameter('wheel_y', 0.18)
        self.declare_parameter('wheel_radius', 0.065)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('publish_tf', False)
        self.declare_parameter('drive', 'swerve')
        g = lambda n: self.get_parameter(n).value
        self.drive = str(g('drive')).strip().lower()
        if self.drive not in ('swerve',) + tuple(FIXED_DRIVES):
            self.get_logger().error("unknown drive '%s' (swerve|mecanum|xdrive); using swerve" % self.drive)
            self.drive = 'swerve'
        self.fixed = self.drive in FIXED_DRIVES
        self.pos = module_positions(float(g('wheel_x')), float(g('wheel_y')))
        self.r = float(g('wheel_radius'))
        self.odom_frame = str(g('odom_frame'))
        self.base_frame = str(g('base_frame'))
        self.publish_tf = bool(g('publish_tf'))

        self.x = self.y = self.yaw = 0.0
        self.v = (0.0, 0.0, 0.0)
        self.last_t = None
        self.initialised = False        # pose seeded from the first /robot/odometry
        self.truth = None               # (x, y) of the latest ground truth

        self.pub_odom = self.create_publisher(Odometry, '/wheel_odom', 10)
        self.pub_err = self.create_publisher(Float64, '/odom_error', 10)
        self.tf_bc = None
        if self.publish_tf:
            from tf2_ros import TransformBroadcaster
            self.tf_bc = TransformBroadcaster(self)
            self.get_logger().warn('publish_tf=true: broadcasting %s->%s from wheel odometry; this '
                                   'conflicts with the ground-truth TF from Gazebo'
                                   % (self.odom_frame, self.base_frame))
        self.create_subscription(JointState, '/joint_states', self.on_joints, 20)
        self.create_subscription(Odometry, '/robot/odometry', self.on_truth, qos_profile_sensor_data)
        self.get_logger().info('wheel_odometry up: drive=%s, r=%.3f m, modules +/-(%.2f, %.2f), %s -> %s'
                               % (self.drive, self.r, float(g('wheel_x')), float(g('wheel_y')),
                                  self.odom_frame, self.base_frame))

    def on_truth(self, msg):
        p = msg.pose.pose.position
        self.truth = (p.x, p.y)
        if not self.initialised:
            self.x, self.y = p.x, p.y
            self.yaw = yaw_from_quat(msg.pose.pose.orientation)
            self.initialised = True
            self.get_logger().info('wheel odom seeded from /robot/odometry at (%.2f, %.2f, yaw %.2f)'
                                   % (self.x, self.y, self.yaw))

    def on_joints(self, msg):
        steer, wheel_w = {}, {}
        have_vel = len(msg.velocity) == len(msg.name)
        for i, n in enumerate(msg.name):
            if n.endswith('_steer_joint') and i < len(msg.position):
                steer[n[:-len('_steer_joint')]] = msg.position[i]
            elif n.endswith('_wheel_joint') and have_vel:
                wheel_w[n[:-len('_wheel_joint')]] = msg.velocity[i]
        if self.fixed:
            # mecanum / xdrive: no steer joints, FK from the 4 wheel velocities only
            if not all(m in wheel_w for m in MODULES):
                return
            vx, vy, wz = fixed_wheel_fk(self.drive, wheel_w, self.pos, self.r)
        else:
            if not all(m in steer and m in wheel_w for m in MODULES):
                return
            vx, vy, wz = forward_kinematics(steer, wheel_w, self.pos, self.r)
        self.v = (vx, vy, wz)

        t = stamp_to_s(msg.header.stamp)
        if t <= 0.0:
            t = self.get_clock().now().nanoseconds * 1e-9
        if self.last_t is not None:
            dt = t - self.last_t
            if 0.0 < dt <= 0.5:
                # second-order (midpoint yaw) integration of the body twist
                ym = self.yaw + 0.5 * wz * dt
                c, s = math.cos(ym), math.sin(ym)
                self.x += (vx * c - vy * s) * dt
                self.y += (vx * s + vy * c) * dt
                self.yaw = math.atan2(math.sin(self.yaw + wz * dt), math.cos(self.yaw + wz * dt))
        self.last_t = t
        self.publish(msg.header.stamp)

    def publish(self, stamp):
        od = Odometry()
        od.header.stamp = stamp
        od.header.frame_id = self.odom_frame
        od.child_frame_id = self.base_frame
        od.pose.pose.position.x = self.x
        od.pose.pose.position.y = self.y
        od.pose.pose.orientation.z = math.sin(self.yaw / 2.0)
        od.pose.pose.orientation.w = math.cos(self.yaw / 2.0)
        vx, vy, wz = self.v
        od.twist.twist.linear.x = vx
        od.twist.twist.linear.y = vy
        od.twist.twist.angular.z = wz
        pc = [0.0] * 36
        pc[0] = pc[7] = 0.01          # x, y
        pc[14] = 1e6                  # z (not observed)
        pc[21] = pc[28] = 1e6         # roll, pitch (not observed)
        pc[35] = 0.05                 # yaw
        tc = [0.0] * 36
        tc[0] = tc[7] = 0.02
        tc[14] = tc[21] = tc[28] = 1e6
        tc[35] = 0.02
        od.pose.covariance = pc
        od.twist.covariance = tc
        self.pub_odom.publish(od)

        if self.truth is not None:
            self.pub_err.publish(Float64(data=math.hypot(self.x - self.truth[0], self.y - self.truth[1])))

        if self.tf_bc is not None:
            tf = TransformStamped()
            tf.header = od.header
            tf.child_frame_id = self.base_frame
            tf.transform.translation.x = self.x
            tf.transform.translation.y = self.y
            tf.transform.rotation = od.pose.pose.orientation
            self.tf_bc.sendTransform(tf)


def main(args=None):
    if not _HAVE_ROS:
        sys.exit('wheel_odometry.py needs rclpy (source a ROS 2 Humble install)')
    rclpy.init(args=args)
    node = WheelOdometry()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        if type(e).__name__ != 'ExternalShutdownException':
            raise
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            rclpy.try_shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
