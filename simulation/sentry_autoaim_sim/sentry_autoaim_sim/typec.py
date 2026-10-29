"""Python port of the Type C board's vision command path (controls_typec, ROBOT_TYPE=sentry).

The Jetson sends absolute yaw/pitch targets (the "SP" frame; velocity and acceleration are always 0,
stm32_serial_bridge_node.cpp). The board filters each packet, then every 5 ms moves a command reference
toward the filtered target with a slew limiter, clamps pitch, and its cascaded PID tracks that reference.
This module reproduces the filter and slew limiter; the PID and motor are a separate plant model.

Two firmware variants, selected with `variant` (see config/typec_sentry.yaml for values and sources):

  accel_limited  ApplyVisionAxisSlew: rate- AND acceleration-limited reference with a proportional
                 rate (error * slew_error_gain_s). This is the firmware snapshot in CV_Detection's
                 yolo_cpp/test/fixtures/typec_vision_reference.hpp (Type C revision ac220f66), which
                 CV_Detection's closed-loop test uses.
  rate_limited   ApplyVisionCmdSlew on controls_typec main (application/cmd/robot_cmd.c:1441): the
                 target plus velocity lead, then a per-tick rate limit only.

Angles are in degrees, as in the firmware.
"""
import math


def wrap_deg180(value):
    return (value + 180.0) % 360.0 - 180.0


def unwrap_vision_yaw(vision_yaw_deg, gimbal_yaw_total_deg):
    """UnwrapVisionYawToGimbalTotal (robot_cmd.c:1258): nearest equivalent of the target to the
    continuous gimbal yaw."""
    return gimbal_yaw_total_deg + wrap_deg180(vision_yaw_deg - wrap_deg180(gimbal_yaw_total_deg))


def _finite(value):
    return value if math.isfinite(value) else 0.0


def _limit(delta, max_abs):
    return max(-max_abs, min(max_abs, delta))


class TypeCVision:
    """Filter and slew state for both gimbal axes."""

    def __init__(self, variant='accel_limited', yaw_max_slew_deg_s=60.0, pitch_max_slew_deg_s=60.0,
                 yaw_max_accel_deg_s2=360.0, pitch_max_accel_deg_s2=240.0, slew_error_gain_s=8.0,
                 target_filter_alpha=0.20, target_vel_filter_alpha=0.20, target_acc_filter_alpha=0.35,
                 vel_lead_time_s=0.0, use_accel_lead=False, tracking_keep_s=0.2,
                 pitch_max_deg=25.0, pitch_min_deg=-28.0, ctrl_dt_s=0.005):
        if variant not in ('accel_limited', 'rate_limited'):
            raise ValueError(f'variant must be accel_limited or rate_limited, not {variant!r}')
        self.variant = variant
        self.yaw_max_slew = yaw_max_slew_deg_s
        self.pitch_max_slew = pitch_max_slew_deg_s
        self.yaw_max_accel = yaw_max_accel_deg_s2
        self.pitch_max_accel = pitch_max_accel_deg_s2
        self.slew_error_gain_s = slew_error_gain_s
        self.alpha = target_filter_alpha
        self.vel_alpha = target_vel_filter_alpha
        self.acc_alpha = target_acc_filter_alpha
        self.vel_lead_time_s = vel_lead_time_s
        self.use_accel_lead = use_accel_lead
        self.tracking_keep_s = tracking_keep_s
        self.pitch_max = pitch_max_deg
        self.pitch_min = pitch_min_deg
        self.ctrl_dt_s = ctrl_dt_s
        self.inited = False
        self.yaw_cmd = self.pitch_cmd = 0.0
        self.yaw_target = self.pitch_target = 0.0
        self.yaw_vel = self.pitch_vel = 0.0
        self.yaw_acc = self.pitch_acc = 0.0
        self.yaw_rate = self.pitch_rate = 0.0
        self.tracking = False
        self.last_packet_time = None

    # ---- firmware functions ------------------------------------------------------------------
    def reset(self, hold_yaw, hold_pitch):
        """ResetVisionCmdFilter."""
        self.inited = True
        self.yaw_cmd = self.yaw_target = hold_yaw
        self.pitch_cmd = self.pitch_target = hold_pitch
        self.yaw_vel = self.pitch_vel = 0.0
        self.yaw_acc = self.pitch_acc = 0.0
        self.yaw_rate = self.pitch_rate = 0.0

    def update_target(self, target_yaw, target_pitch, actual_yaw, actual_pitch,
                      yaw_vel=0.0, pitch_vel=0.0, yaw_acc=0.0, pitch_acc=0.0):
        """UpdateVisionTargetFilter, once per received packet."""
        target_yaw, target_pitch = _finite(target_yaw), _finite(target_pitch)
        yaw_vel, pitch_vel = _finite(yaw_vel), _finite(pitch_vel)
        yaw_acc, pitch_acc = _finite(yaw_acc), _finite(pitch_acc)
        if not self.inited:
            if self.variant == 'accel_limited':
                # Acquire from the measured pose so the first packet cannot jump the target.
                self.reset(actual_yaw, actual_pitch)
            else:
                self.inited = True
                self.yaw_cmd = self.yaw_target = target_yaw
                self.pitch_cmd = self.pitch_target = target_pitch
                self.yaw_vel, self.pitch_vel = yaw_vel, pitch_vel
                self.yaw_acc, self.pitch_acc = yaw_acc, pitch_acc
                return
        self.yaw_target += (target_yaw - self.yaw_target) * self.alpha
        self.pitch_target += (target_pitch - self.pitch_target) * self.alpha
        self.yaw_vel += (yaw_vel - self.yaw_vel) * self.vel_alpha
        self.pitch_vel += (pitch_vel - self.pitch_vel) * self.vel_alpha
        self.yaw_acc += (yaw_acc - self.yaw_acc) * self.acc_alpha
        self.pitch_acc += (pitch_acc - self.pitch_acc) * self.acc_alpha

    def _axis_slew(self, target, command, rate, max_rate, max_accel, dt):
        """ApplyVisionAxisSlew (accel_limited). Returns (command, rate)."""
        error = target - command
        max_rate_delta = max_accel * dt
        settle_rate = error / dt
        if abs(settle_rate - rate) <= max_rate_delta and abs(settle_rate) <= max_rate_delta:
            return target, settle_rate
        desired = 0.0
        if error != 0.0:
            magnitude = min(max_rate, min(abs(error) * self.slew_error_gain_s,
                                          math.sqrt(2.0 * max_accel * abs(error))))
            desired = math.copysign(magnitude, error)
        rate += _limit(desired - rate, max_rate_delta)
        return command + rate * dt, rate

    def _apply_slew(self, dt):
        if self.variant == 'accel_limited':
            self.yaw_cmd, self.yaw_rate = self._axis_slew(
                self.yaw_target, self.yaw_cmd, self.yaw_rate, self.yaw_max_slew, self.yaw_max_accel, dt)
            self.pitch_cmd, self.pitch_rate = self._axis_slew(
                self.pitch_target, self.pitch_cmd, self.pitch_rate, self.pitch_max_slew,
                self.pitch_max_accel, dt)
        else:
            # ApplyVisionCmdSlew (controls_typec main, robot_cmd.c:1441)
            lead = self.vel_lead_time_s
            yaw_target = self.yaw_target + self.yaw_vel * lead
            pitch_target = self.pitch_target + self.pitch_vel * lead
            if self.use_accel_lead:
                yaw_target += 0.5 * self.yaw_acc * lead * lead
                pitch_target += 0.5 * self.pitch_acc * lead * lead
            self.yaw_cmd += _limit(yaw_target - self.yaw_cmd, self.yaw_max_slew * dt)
            self.pitch_cmd += _limit(pitch_target - self.pitch_cmd, self.pitch_max_slew * dt)

    def limit_pitch(self, pitch):
        """LimitPitchAngle (robot_cmd.c:1071): clamp on the IMU-domain pitch command."""
        return max(self.pitch_min, min(self.pitch_max, pitch))

    # ---- one 200 Hz command-task tick ---------------------------------------------------------
    def on_packet(self, now, target_yaw, target_pitch, actual_yaw, actual_pitch, aim=True):
        """A received SP packet. aim=False is mode 0 (no target): hold the current pose."""
        if not aim:
            self.tracking = False
            self.last_packet_time = None
            self.hold(actual_yaw, actual_pitch)
            return
        self.last_packet_time = now
        self.tracking = True
        self.update_target(unwrap_vision_yaw(target_yaw, actual_yaw), target_pitch,
                           actual_yaw, actual_pitch)

    def hold(self, actual_yaw, actual_pitch):
        """ApplyVisionNoFireHold: keep the measured pose and resynchronise the filter."""
        self.reset(actual_yaw, self.limit_pitch(actual_pitch))

    def tick(self, now, actual_yaw, actual_pitch):
        """Run one control tick; returns the (yaw, pitch) command sent to the motor loops, in degrees."""
        if self.tracking and self.last_packet_time is not None \
                and now - self.last_packet_time > self.tracking_keep_s:
            self.tracking = False
            self.hold(actual_yaw, actual_pitch)
        if not self.inited:
            self.hold(actual_yaw, actual_pitch)
        if self.tracking:
            self._apply_slew(self.ctrl_dt_s)
        return self.yaw_cmd, self.limit_pitch(self.pitch_cmd)


class FirstOrderPlant:
    """Stand-in for the board's cascaded angle/speed PID and the GM6020: the measured angle follows
    the command with time constant tau (0 = ideal). Uncalibrated; Phase 3 fits it to a real log."""

    def __init__(self, tau_s=0.035, max_rate_deg_s=0.0):
        self.tau_s = tau_s
        self.max_rate = max_rate_deg_s
        self.angle = 0.0

    def step(self, command, dt):
        if self.tau_s <= 0.0:
            delta = command - self.angle
        else:
            delta = (command - self.angle) * min(1.0, dt / self.tau_s)
        if self.max_rate > 0.0:
            delta = _limit(delta, self.max_rate * dt)
        self.angle += delta
        return self.angle
