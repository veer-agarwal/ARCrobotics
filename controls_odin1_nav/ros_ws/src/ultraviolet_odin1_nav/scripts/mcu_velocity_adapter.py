#!/usr/bin/env python3
"""Forward bounded Nav2 velocity commands to the external MCU bridge PTY."""

import errno
import math
import os
import select
import time

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool

from mcu_velocity_protocol import apply_axis_signs
from mcu_velocity_protocol import build_control_frame
from mcu_velocity_protocol import build_velocity_frame
from mcu_velocity_protocol import CHASSIS_CONTROL_FLAGS
from mcu_velocity_protocol import gate_velocity_for_cloud
from mcu_velocity_protocol import limit_velocity
from mcu_velocity_protocol import normalize_command_echo
from mcu_velocity_protocol import TelemetryParser


class McuVelocityAdapter(Node):
    """Own the radar PTY and fail closed when ROS velocity input is stale."""

    def __init__(self):
        super().__init__("mcu_velocity_adapter")
        self.declare_parameter("device", "/dev/nyush-rm-sentry-radar")
        self.declare_parameter("cmd_vel_topic", "/cmd_vel")
        self.declare_parameter("echo_topic", "/mcu/cmd_vel_echo")
        self.declare_parameter("health_topic", "/mcu/bridge_healthy")
        self.declare_parameter(
            "safety_cloud_topic", "/odin1/cloud_obstacles_host_time"
        )
        self.declare_parameter("send_rate_hz", 20.0)
        self.declare_parameter("command_timeout_s", 0.25)
        self.declare_parameter("echo_timeout_s", 0.25)
        self.declare_parameter("safety_cloud_timeout_s", 0.50)
        self.declare_parameter("max_linear_speed", 0.20)
        self.declare_parameter("max_angular_speed", 0.35)
        self.declare_parameter("firmware_angular_command_scale", 15000.0)
        self.declare_parameter("wire_vx_sign", 1.0)
        self.declare_parameter("wire_vy_sign", -1.0)
        self.declare_parameter("wire_wz_sign", 1.0)
        self.declare_parameter("echo_vx_sign", -1.0)
        self.declare_parameter("echo_vy_sign", -1.0)
        self.declare_parameter("echo_wz_sign", 1.0)

        self.device = str(self.get_parameter("device").value)
        self.send_rate_hz = float(self.get_parameter("send_rate_hz").value)
        self.command_timeout_s = float(
            self.get_parameter("command_timeout_s").value
        )
        self.echo_timeout_s = float(self.get_parameter("echo_timeout_s").value)
        self.safety_cloud_timeout_s = float(
            self.get_parameter("safety_cloud_timeout_s").value
        )
        self.max_linear_speed = float(
            self.get_parameter("max_linear_speed").value
        )
        self.max_angular_speed = float(
            self.get_parameter("max_angular_speed").value
        )
        self.firmware_angular_command_scale = float(
            self.get_parameter("firmware_angular_command_scale").value
        )
        self.wire_signs = tuple(
            float(self.get_parameter(name).value)
            for name in ("wire_vx_sign", "wire_vy_sign", "wire_wz_sign")
        )
        self.echo_signs = tuple(
            float(self.get_parameter(name).value)
            for name in ("echo_vx_sign", "echo_vy_sign", "echo_wz_sign")
        )
        if self.send_rate_hz < 10.0 or self.send_rate_hz > 50.0:
            raise ValueError("send_rate_hz must be from 10 through 50")
        if self.command_timeout_s <= 0.0 or self.command_timeout_s > 0.50:
            raise ValueError(
                "command_timeout_s must be greater than 0 and at most 0.50"
            )
        if self.echo_timeout_s <= 0.0 or self.echo_timeout_s > 1.0:
            raise ValueError("echo_timeout_s must be greater than 0 and at most 1.0")
        if (
            self.safety_cloud_timeout_s <= 0.0
            or self.safety_cloud_timeout_s > 2.0
        ):
            raise ValueError(
                "safety_cloud_timeout_s must be greater than 0 and at most 2.0"
            )
        limit_velocity(
            0.0,
            0.0,
            0.0,
            self.max_linear_speed,
            self.max_angular_speed,
        )
        normalize_command_echo(
            0.0,
            0.0,
            0.0,
            self.firmware_angular_command_scale,
        )
        apply_axis_signs(0.0, 0.0, 0.0, *self.wire_signs)
        apply_axis_signs(0.0, 0.0, 0.0, *self.echo_signs)

        self.fd = os.open(
            self.device,
            os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK,
        )
        self.parser = TelemetryParser()
        self.command = (0.0, 0.0, 0.0)
        self.last_command_time = None
        self.last_echo_time = None
        self.last_safety_cloud_time = None
        self.safety_gate_open = False
        self.last_echo_log_time = 0.0
        self.failed = False
        self.closed = False

        self.echo_publisher = self.create_publisher(
            Twist,
            str(self.get_parameter("echo_topic").value),
            10,
        )
        self.health_publisher = self.create_publisher(
            Bool,
            str(self.get_parameter("health_topic").value),
            10,
        )
        self.subscription = self.create_subscription(
            Twist,
            str(self.get_parameter("cmd_vel_topic").value),
            self.command_received,
            10,
        )
        self.safety_cloud_subscription = self.create_subscription(
            PointCloud2,
            str(self.get_parameter("safety_cloud_topic").value),
            self.safety_cloud_received,
            qos_profile_sensor_data,
        )

        self._write(build_velocity_frame(0.0, 0.0, 0.0))
        self._write(build_control_frame(CHASSIS_CONTROL_FLAGS))
        self._write(build_velocity_frame(0.0, 0.0, 0.0))
        self.timer = self.create_timer(1.0 / self.send_rate_hz, self.tick)
        self.get_logger().warning(
            "MCU chassis output armed on %s; limits are %.2f m/s and %.2f rad/s; "
            "wire signs are (%+.0f, %+.0f, %+.0f)."
            % (
                self.device,
                self.max_linear_speed,
                self.max_angular_speed,
                *self.wire_signs,
            )
        )

    def command_received(self, message):
        """Accept finite planar commands and remember their steady-clock age."""
        values = (
            message.linear.x,
            message.linear.y,
            message.linear.z,
            message.angular.x,
            message.angular.y,
            message.angular.z,
        )
        if not all(math.isfinite(value) for value in values):
            self.get_logger().error("Rejected a non-finite /cmd_vel message.")
            self.command = (0.0, 0.0, 0.0)
            self.last_command_time = None
            return
        if any(abs(value) > 1e-6 for value in values[2:5]):
            self.get_logger().error("Rejected a non-planar /cmd_vel message.")
            self.command = (0.0, 0.0, 0.0)
            self.last_command_time = None
            return

        self.command = limit_velocity(
            message.linear.x,
            message.linear.y,
            message.angular.z,
            self.max_linear_speed,
            self.max_angular_speed,
        )
        self.last_command_time = time.monotonic()

    def safety_cloud_received(self, _message):
        """Record local receipt time; message stamps are not trusted here."""
        self.last_safety_cloud_time = time.monotonic()

    def _write(self, payload):
        view = memoryview(payload)
        while view:
            try:
                written = os.write(self.fd, view)
                view = view[written:]
            except BlockingIOError:
                _, writable, _ = select.select([], [self.fd], [], 0.10)
                if not writable:
                    raise TimeoutError("MCU radar PTY write timed out")

    def _read_echoes(self):
        while True:
            try:
                chunk = os.read(self.fd, 4096)
            except OSError as error:
                if error.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                    break
                raise
            if not chunk:
                break
            for vx, vy, firmware_wz in self.parser.feed(chunk):
                vx, vy, wz = normalize_command_echo(
                    vx,
                    vy,
                    firmware_wz,
                    self.firmware_angular_command_scale,
                )
                vx, vy, wz = apply_axis_signs(vx, vy, wz, *self.echo_signs)
                self.last_echo_time = time.monotonic()
                message = Twist()
                message.linear.x = float(vx)
                message.linear.y = float(vy)
                message.angular.z = float(wz)
                self.echo_publisher.publish(message)
                now = time.monotonic()
                if now - self.last_echo_log_time >= 1.0:
                    self.get_logger().info(
                        "MCU echo vx=%+.3f vy=%+.3f wz=%+.3f"
                        % (vx, vy, wz)
                    )
                    self.last_echo_log_time = now

    def tick(self):
        """Send one bounded command/control refresh and publish link health."""
        try:
            now = time.monotonic()
            command = self.command
            if (
                self.last_command_time is None
                or now - self.last_command_time > self.command_timeout_s
            ):
                command = (0.0, 0.0, 0.0)
            cloud_age_s = (
                None
                if self.last_safety_cloud_time is None
                else now - self.last_safety_cloud_time
            )
            command = gate_velocity_for_cloud(
                command,
                cloud_age_s,
                self.safety_cloud_timeout_s,
            )
            gate_open = command != (0.0, 0.0, 0.0) or (
                cloud_age_s is not None
                and 0.0 <= cloud_age_s <= self.safety_cloud_timeout_s
            )
            if gate_open != self.safety_gate_open:
                self.safety_gate_open = gate_open
                if gate_open:
                    self.get_logger().info("MCU obstacle-cloud safety gate is open.")
                else:
                    self.get_logger().warning(
                        "MCU obstacle-cloud safety gate is closed; sending zero."
                    )
            wire_command = apply_axis_signs(*command, *self.wire_signs)
            self._write(build_velocity_frame(*wire_command))
            self._write(build_control_frame(CHASSIS_CONTROL_FLAGS))
            self._read_echoes()
            healthy = self.last_echo_time is not None and (
                now - self.last_echo_time <= self.echo_timeout_s
            )
            self.health_publisher.publish(Bool(data=healthy))
        except (OSError, TimeoutError) as error:
            if not self.failed:
                self.failed = True
                self.get_logger().fatal(f"MCU bridge I/O failed: {error}")
                self.safe_close()
                rclpy.shutdown()

    def safe_close(self):
        """Make zero authoritative before releasing external control."""
        if self.closed:
            return
        self.closed = True
        if self.fd is None:
            return
        try:
            for _ in range(8):
                self._write(build_velocity_frame(0.0, 0.0, 0.0))
                self._write(build_control_frame(CHASSIS_CONTROL_FLAGS))
            for _ in range(2):
                self._write(build_control_frame(0))
        except (OSError, TimeoutError):
            pass
        try:
            os.close(self.fd)
        except OSError:
            pass
        self.fd = None

    def destroy_node(self):
        self.safe_close()
        return super().destroy_node()


def main():
    rclpy.init()
    node = None
    try:
        node = McuVelocityAdapter()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
