#!/usr/bin/env python3
"""Drive controller for the simulated Sentry (ROS 2 Humble, Gazebo Harmonic).

Param `drive` (default swerve) selects the drivetrain: swerve | mecanum | xdrive.
For mecanum / xdrive there are no steer joints: only /swerve/<m>/wheel is published
(wheel speeds from sentry_sim.swerve_kinematics.fixed_wheel_targets) and the steer
entries of /swerve/state are 0. Everything below describes swerve.

Subscribes
    /cmd_vel        geometry_msgs/Twist   body frame: x forward, y left, angular.z yaw
    /joint_states   sensor_msgs/JointState  from gz (<m>_steer_joint, <m>_wheel_joint)
Publishes, for each module m in fl/fr/rl/rr (bridged to gz JointController, velocity mode)
    /swerve/<m>/steer_vel   std_msgs/Float64   steer joint velocity command (rad/s)
    /swerve/<m>/wheel       std_msgs/Float64   wheel angular velocity command (rad/s)
    /swerve/state           std_msgs/Float64MultiArray
                            [steer_fl,fr,rl,rr, wheel_target_fl..rr, wheel_actual_fl..rr]

Realism model (all parameters, defaults from CONTRACT.md):
    cmd_latency     a twist only becomes active cmd_latency seconds after receipt
    cmd_timeout     no /cmd_vel for this long -> target zero
    max_speed / max_yaw_rate      clamp (x,y scaled jointly)
    max_accel / max_yaw_accel     ramp of the body velocity
    steer_kp, steer_max_rate, steer_max_accel   P steer servo in velocity mode
    steer_tolerance  wheels get full speed inside this steer error, cos(err) outside
    wheel_deadband, wheel_max_rate   wheel command shaping
Steer joints are continuous; the command angle is unwrapped and the module is
flipped (wheel reversed) whenever that is the shorter re-steer.
"""
import math
import os
import sys
from collections import deque

try:
    from sentry_sim.swerve_kinematics import (MODULES, module_positions, module_targets,
                                              choose_steer, wrap, steer_gain,
                                              FIXED_DRIVES, fixed_wheel_targets)
except ImportError:
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    from sentry_sim.swerve_kinematics import (MODULES, module_positions, module_targets,
                                              choose_steer, wrap, steer_gain,
                                              FIXED_DRIVES, fixed_wheel_targets)

try:
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import Twist
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Float64, Float64MultiArray
    _HAVE_ROS = True
except ImportError:  # allows py_compile / import of the math without a ROS install
    _HAVE_ROS = False
    Node = object


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class SwerveController(Node):
    def __init__(self):
        super().__init__('swerve_controller')
        defaults = {
            'wheel_x': 0.18, 'wheel_y': 0.18, 'wheel_radius': 0.065,
            'max_speed': 3.0, 'max_yaw_rate': 6.0, 'max_accel': 4.0, 'max_yaw_accel': 12.0,
            'steer_kp': 10.0, 'steer_max_rate': 12.0, 'steer_max_accel': 150.0,
            'steer_tolerance': 0.35, 'cmd_timeout': 0.5, 'cmd_latency': 0.02, 'rate': 100.0,
            'wheel_deadband': 0.3, 'wheel_max_rate': 50.0,
        }
        for k, v in defaults.items():
            self.declare_parameter(k, v)
        self.declare_parameter('drive', 'swerve')
        self.declare_parameter('chassis_spin_rate', 0.0)
        self.has_independent_gimbal = False
        self.add_on_set_parameters_callback(self.validate_spin)
        g = lambda n: float(self.get_parameter(n).value)

        self.drive = str(self.get_parameter('drive').value).strip().lower()
        if self.drive not in ('swerve',) + tuple(FIXED_DRIVES):
            self.get_logger().error("unknown drive '%s' (swerve|mecanum|xdrive); using swerve" % self.drive)
            self.drive = 'swerve'
        self.fixed = self.drive in FIXED_DRIVES

        self.pos = module_positions(g('wheel_x'), g('wheel_y'))
        self.r = g('wheel_radius')
        self.max_v, self.max_w = g('max_speed'), g('max_yaw_rate')
        self.max_a, self.max_aw = g('max_accel'), g('max_yaw_accel')
        self.steer_kp = g('steer_kp')
        self.steer_max_rate = g('steer_max_rate')
        self.steer_max_accel = g('steer_max_accel')
        self.tol = g('steer_tolerance')
        self.timeout = g('cmd_timeout')
        self.latency = g('cmd_latency')
        self.rate = max(1.0, g('rate'))
        self.dt = 1.0 / self.rate
        self.wheel_deadband = g('wheel_deadband')
        self.wheel_max_rate = g('wheel_max_rate')

        self.pending = deque()          # (recv_time_s, (vx, vy, wz)) awaiting latency
        self.target = (0.0, 0.0, 0.0)   # active (post-latency) request, clamped
        self.last_cmd_time = None       # time of the last twist that became active
        self.cur = [0.0, 0.0, 0.0]      # after accel limiting

        self.have_joints = False
        self.steer_actual = {m: 0.0 for m in MODULES}
        self.wheel_actual = {m: 0.0 for m in MODULES}
        self.steer_cmd = {m: 0.0 for m in MODULES}      # unwrapped target angle
        self.steer_vel_cmd = {m: 0.0 for m in MODULES}  # last published steer velocity
        self.flip = {m: 1 for m in MODULES}
        self.wheel_cmd = {m: 0.0 for m in MODULES}

        # steer_vel is only published for swerve (mecanum / xdrive have no steer joints)
        self.pub_steer = ({m: self.create_publisher(Float64, f'/swerve/{m}/steer_vel', 10) for m in MODULES}
                          if not self.fixed else {})
        self.pub_wheel = {m: self.create_publisher(Float64, f'/swerve/{m}/wheel', 10) for m in MODULES}
        self.pub_state = self.create_publisher(Float64MultiArray, '/swerve/state', 10)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.create_timer(self.dt, self.step)
        if self.fixed:
            self.get_logger().info(
                'swerve_controller up @ %.0f Hz, drive=%s (fixed wheels, no steer): max %.1f m/s, %.1f rad/s, '
                'accel %.1f m/s^2, %.1f rad/s^2; wheel max %.0f rad/s, deadband %.2f; '
                'latency %.0f ms, timeout %.2f s; r=%.3f m wheels +/-(%.2f, %.2f)'
                % (self.rate, self.drive, self.max_v, self.max_w, self.max_a, self.max_aw,
                   self.wheel_max_rate, self.wheel_deadband, self.latency * 1e3, self.timeout,
                   self.r, g('wheel_x'), g('wheel_y')))
        else:
            self.get_logger().info(
                'swerve_controller up @ %.0f Hz, drive=swerve: max %.1f m/s, %.1f rad/s, accel %.1f m/s^2, %.1f rad/s^2; '
                'steer kp %.1f, max %.1f rad/s, %.0f rad/s^2, tol %.2f rad; wheel max %.0f rad/s, deadband %.2f; '
                'latency %.0f ms, timeout %.2f s; r=%.3f m modules +/-(%.2f, %.2f)'
                % (self.rate, self.max_v, self.max_w, self.max_a, self.max_aw, self.steer_kp,
                   self.steer_max_rate, self.steer_max_accel, self.tol, self.wheel_max_rate,
                   self.wheel_deadband, self.latency * 1e3, self.timeout, self.r,
                   g('wheel_x'), g('wheel_y')))

    # ------------------------------------------------------------------ callbacks
    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_cmd(self, msg):
        vx, vy, wz = msg.linear.x, msg.linear.y, msg.angular.z
        v = math.hypot(vx, vy)
        if v > self.max_v:
            s = self.max_v / v
            vx, vy = vx * s, vy * s
        wz = clamp(wz, -self.max_w, self.max_w)
        self.pending.append((self.now_s(), (vx, vy, wz)))

    def on_joints(self, msg):
        vel = msg.velocity if len(msg.velocity) == len(msg.name) else None
        self.has_independent_gimbal |= 'yaw_joint' in msg.name
        got = False
        for i, n in enumerate(msg.name):
            if n.endswith('_steer_joint'):
                m = n[:-len('_steer_joint')]
                if m in self.steer_actual and i < len(msg.position):
                    self.steer_actual[m] = msg.position[i]
                    got = True
            elif n.endswith('_wheel_joint'):
                m = n[:-len('_wheel_joint')]
                if m in self.wheel_actual and vel is not None:
                    self.wheel_actual[m] = vel[i]
        if got:
            self.have_joints = True

    # ------------------------------------------------------------------ control step
    def validate_spin(self, parameters):
        from rcl_interfaces.msg import SetParametersResult
        for parameter in parameters:
            if parameter.name != 'chassis_spin_rate':
                continue
            value = parameter.value
            if (isinstance(value, bool) or not isinstance(value, (int, float)) or
                    not math.isfinite(value) or abs(value) > 2.0):
                return SetParametersResult(successful=False, reason='Spin rate must be within +/-2 rad/s')
            if value and not self.has_independent_gimbal:
                return SetParametersResult(successful=False, reason='This robot has no independent gimbal yaw joint')
        return SetParametersResult(successful=True)

    def _ramp(self, cur, tgt, lim):
        step = lim * self.dt
        return cur + clamp(tgt - cur, -step, step)

    def step(self):
        now = self.now_s()
        # command latency: activate twists whose age has reached cmd_latency
        while self.pending and now - self.pending[0][0] >= self.latency:
            t_recv, tw = self.pending.popleft()
            self.target = tw
            self.last_cmd_time = t_recv
        # timeout
        if self.last_cmd_time is None or now - self.last_cmd_time > self.timeout:
            self.target = (0.0, 0.0, 0.0)
        # Explicit simulation spin mode owns drivetrain yaw only. The Type C
        # emulator counter-rotates the separate yaw joint to hold world aim.
        spin = float(self.get_parameter('chassis_spin_rate').value)
        yaw_target = spin if spin and self.has_independent_gimbal else self.target[2]
        # acceleration ramp
        self.cur[0] = self._ramp(self.cur[0], self.target[0], self.max_a)
        self.cur[1] = self._ramp(self.cur[1], self.target[1], self.max_a)
        self.cur[2] = self._ramp(self.cur[2], clamp(yaw_target, -self.max_w, self.max_w), self.max_aw)
        vx, vy, wz = self.cur

        state = Float64MultiArray()
        wheel_targets = []
        if self.fixed:
            # mecanum / xdrive: no steer loop, wheel speeds straight from the drive kinematics
            ww = fixed_wheel_targets(self.drive, vx, vy, wz, self.pos, self.r)
            for m in MODULES:
                w = ww[m]
                if abs(w) < self.wheel_deadband:
                    w = 0.0
                w = clamp(w, -self.wheel_max_rate, self.wheel_max_rate)
                self.wheel_cmd[m] = w
                self.pub_wheel[m].publish(Float64(data=float(w)))
                wheel_targets.append(float(w))
            state.data = ([0.0] * len(MODULES) + wheel_targets
                          + [float(self.wheel_actual[m]) for m in MODULES])
            self.pub_state.publish(state)
            return

        raw = module_targets(vx, vy, wz, self.pos, self.r)
        for m in MODULES:
            ang, wheel_w = raw[m]          # wheel_w already in rad/s (= ground speed / r)
            speed = wheel_w * self.r       # module ground speed, m/s
            actual = self.steer_actual[m] if self.have_joints else None
            if speed >= 1e-3:
                self.steer_cmd[m], self.flip[m] = choose_steer(ang, actual, self.steer_cmd[m])
            # else: hold the last steer target (wheels stay put while stopped)

            if self.have_joints:
                err = wrap(self.steer_cmd[m] - self.steer_actual[m])
                sv = clamp(self.steer_kp * err, -self.steer_max_rate, self.steer_max_rate)
                sv = self._ramp(self.steer_vel_cmd[m], sv, self.steer_max_accel)
            else:
                err = 0.0
                sv = 0.0
            self.steer_vel_cmd[m] = sv

            w = self.flip[m] * wheel_w * steer_gain(abs(err), self.tol)
            if abs(w) < self.wheel_deadband:
                w = 0.0
            w = clamp(w, -self.wheel_max_rate, self.wheel_max_rate)
            self.wheel_cmd[m] = w

            self.pub_steer[m].publish(Float64(data=float(sv)))
            self.pub_wheel[m].publish(Float64(data=float(w)))
            wheel_targets.append(float(w))

        state.data = ([float(self.steer_actual[m]) for m in MODULES] + wheel_targets
                      + [float(self.wheel_actual[m]) for m in MODULES])
        self.pub_state.publish(state)

    def publish_zeros(self):
        for m in MODULES:
            if m in self.pub_steer:
                self.pub_steer[m].publish(Float64(data=0.0))
            self.pub_wheel[m].publish(Float64(data=0.0))


def main(args=None):
    if not _HAVE_ROS:
        sys.exit('swerve_controller.py needs rclpy (source a ROS 2 Humble install)')
    rclpy.init(args=args)
    node = SwerveController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as e:  # rclpy raises ExternalShutdownException on Ctrl-C in Humble
        if type(e).__name__ != 'ExternalShutdownException':
            raise
    finally:
        try:
            if rclpy.ok():
                node.publish_zeros()
        except Exception:
            pass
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
