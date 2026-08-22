"""Codec helpers for the external sentry MCU bridge radar PTY."""

import math
import struct


RADAR_COMMAND_HEADER = b"\xA5\x5A"
RADAR_TELEMETRY_HEADER = b"\xA6\x6A"
ROBOT_CONTROL_HEADER = b"\xA3"
GAME_STATUS_HEADER = b"\x5C"
ROBOT_STATUS_HEADER = b"\x5D"

RADAR_FRAME_SIZE = 19
ROBOT_CONTROL_FRAME_SIZE = 16
GAME_STATUS_FRAME_SIZE = 6
ROBOT_STATUS_FRAME_SIZE = 10

CONTROL_VALID = 0x01
STOP_GIMBAL_SCAN = 0x02
CHASSIS_CONTROL_FLAGS = CONTROL_VALID | STOP_GIMBAL_SCAN


def crc8(data):
    """Return the radar protocol CRC-8 value."""
    value = 0
    for byte in data:
        value ^= byte
        for _ in range(8):
            if value & 0x80:
                value = ((value << 1) ^ 0x07) & 0xFF
            else:
                value = (value << 1) & 0xFF
    return value


def crc16(data):
    """Return the firmware CRC-16 value with no final XOR."""
    value = 0xFFFF
    for byte in data:
        value ^= byte
        for _ in range(8):
            if value & 0x0001:
                value = (value >> 1) ^ 0x8408
            else:
                value >>= 1
    return value & 0xFFFF


def build_velocity_frame(vx, vy, wz):
    """Build one A5 radar velocity frame."""
    payload = struct.pack(
        "<2s4f",
        RADAR_COMMAND_HEADER,
        float(vx),
        float(vy),
        float(wz),
        0.0,
    )
    return payload + bytes([crc8(payload)])


def build_control_frame(flags=CHASSIS_CONTROL_FLAGS):
    """Build one A3 authority frame with scan functions disabled."""
    payload = struct.pack(
        "<BBfff",
        ROBOT_CONTROL_HEADER[0],
        int(flags) & 0xFF,
        0.0,
        0.0,
        float("nan"),
    )
    return payload + struct.pack("<H", crc16(payload))


def limit_velocity(vx, vy, wz, max_linear_speed, max_angular_speed):
    """Validate and clamp a holonomic velocity without changing direction."""
    values = (vx, vy, wz, max_linear_speed, max_angular_speed)
    if not all(math.isfinite(value) for value in values):
        raise ValueError("velocity and limits must be finite")
    if max_linear_speed <= 0.0 or max_angular_speed <= 0.0:
        raise ValueError("velocity limits must be positive")

    linear_speed = math.hypot(vx, vy)
    if linear_speed > max_linear_speed:
        scale = max_linear_speed / linear_speed
        vx *= scale
        vy *= scale
    wz = max(-max_angular_speed, min(max_angular_speed, wz))
    return vx, vy, wz


def apply_axis_signs(vx, vy, wz, vx_sign, vy_sign, wz_sign):
    """Apply an explicit ROS-to-interface axis calibration."""
    values = (vx, vy, wz, vx_sign, vy_sign, wz_sign)
    if not all(math.isfinite(value) for value in values):
        raise ValueError("velocity and axis signs must be finite")
    signs = (vx_sign, vy_sign, wz_sign)
    if any(isinstance(sign, bool) or sign not in (-1.0, 1.0) for sign in signs):
        raise ValueError("axis signs must be exactly -1 or 1")
    return vx * vx_sign, vy * vy_sign, wz * wz_sign


def normalize_command_echo(vx, vy, firmware_wz, angular_command_scale):
    """Convert the firmware's scaled angular command echo back to ROS units."""
    values = (vx, vy, firmware_wz, angular_command_scale)
    if not all(math.isfinite(value) for value in values):
        raise ValueError("command echo and scale must be finite")
    if angular_command_scale <= 0.0:
        raise ValueError("angular command scale must be positive")
    return vx, vy, firmware_wz / angular_command_scale


def gate_velocity_for_cloud(command, cloud_age_s, cloud_timeout_s):
    """Fail closed unless the obstacle cloud reached the actuator recently."""
    if len(command) != 3 or not all(math.isfinite(value) for value in command):
        raise ValueError("command must contain three finite values")
    if not math.isfinite(cloud_timeout_s) or cloud_timeout_s <= 0.0:
        raise ValueError("cloud timeout must be finite and positive")
    if (
        cloud_age_s is None
        or not math.isfinite(cloud_age_s)
        or cloud_age_s < 0.0
        or cloud_age_s > cloud_timeout_s
    ):
        return (0.0, 0.0, 0.0)
    return tuple(command)


class TelemetryParser:
    """Incrementally parse A6 command echoes from the mixed radar PTY stream."""

    def __init__(self):
        self.buffer = bytearray()
        self.crc_failures = 0

    def feed(self, data):
        """Consume bytes and return valid echoed velocity triples."""
        echoes = []
        self.buffer.extend(data)

        while self.buffer:
            if self.buffer.startswith(RADAR_TELEMETRY_HEADER):
                if len(self.buffer) < RADAR_FRAME_SIZE:
                    break
                frame = bytes(self.buffer[:RADAR_FRAME_SIZE])
                if crc8(frame[:-1]) == frame[-1]:
                    _, vx, vy, wz, _reserved = struct.unpack(
                        "<2s4f", frame[:-1]
                    )
                    echoes.append((vx, vy, wz))
                    del self.buffer[:RADAR_FRAME_SIZE]
                else:
                    self.crc_failures += 1
                    del self.buffer[0]
                continue

            status_size = 0
            if self.buffer.startswith(GAME_STATUS_HEADER):
                status_size = GAME_STATUS_FRAME_SIZE
            elif self.buffer.startswith(ROBOT_STATUS_HEADER):
                status_size = ROBOT_STATUS_FRAME_SIZE
            if status_size:
                if len(self.buffer) < status_size:
                    break
                frame = bytes(self.buffer[:status_size])
                expected = struct.unpack("<H", frame[-2:])[0]
                if crc16(frame[:-2]) == expected:
                    del self.buffer[:status_size]
                else:
                    self.crc_failures += 1
                    del self.buffer[0]
                continue

            del self.buffer[0]

        return echoes
