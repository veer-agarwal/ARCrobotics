"""The firmware side of the Sentry's MCU radar PTY, for simulation. Pure Python,
no ROS (tests/unit/test_vmcu.py).

On the robot: production mcu_velocity_adapter.py (controls_odin1_nav) writes
A5 velocity and A3 authority frames to the MCU bridge's radar PTY; the MCU
firmware executes them and echoes A6 frames back. In ArcSim, the same
unchanged adapter writes to a PTY whose other end is this virtual MCU.

Framing, CRCs and constants come from the production codec,
mcu_velocity_protocol.py, passed in as `protocol`; nothing about the wire
format is copied here. What is modelled is only the firmware's behaviour:

  * velocity frames are executed only while authority (A3 with CONTROL_VALID)
    is held;
  * the wire axes are the MCU's: the adapter multiplies ROS values by
    wire_*_sign, so the MCU's body command is wire * wire_sign again (a
    correctly calibrated MCU, ADR 0030);
  * every executed velocity frame is echoed as A6 in the firmware's own echo
    conventions (echo_*_sign, angular scaled by firmware_angular_command_scale),
    so the adapter's echo decoding and health check run as on the robot;
  * ADR 0028: when authority is removed without an explicit zero first, the
    firmware kept the last commanded translation. retain_translation_on_release
    models that (default on, as observed).
"""
import struct


class VirtualMcu:
    def __init__(self, protocol, wire_signs=(1.0, -1.0, 1.0), echo_signs=(-1.0, -1.0, 1.0),
                 angular_scale=15000.0, retain_translation_on_release=True):
        self.p = protocol
        self.wire_signs, self.echo_signs = tuple(wire_signs), tuple(echo_signs)
        self.angular_scale = float(angular_scale)
        self.retain = retain_translation_on_release
        self.buffer = bytearray()
        self.authority = False
        self.command = (0.0, 0.0, 0.0)       # what the motors execute, ROS body frame
        self.crc_failures = 0
        self.frames = {'velocity': 0, 'control': 0}

    # ---- decoding -------------------------------------------------------------
    def feed(self, data):
        """Consume PTY bytes. Returns the A6 echo frames to write back."""
        self.buffer.extend(data)
        echoes = []
        p = self.p
        while self.buffer:
            if self.buffer.startswith(p.RADAR_COMMAND_HEADER):
                if len(self.buffer) < p.RADAR_FRAME_SIZE:
                    break
                frame = bytes(self.buffer[:p.RADAR_FRAME_SIZE])
                if p.crc8(frame[:-1]) != frame[-1]:
                    self.crc_failures += 1
                    del self.buffer[:1]
                    continue
                del self.buffer[:p.RADAR_FRAME_SIZE]
                _, vx, vy, wz, _reserved = struct.unpack('<2s4f', frame[:-1])
                self.frames['velocity'] += 1
                echo = self._velocity(vx, vy, wz)
                if echo is not None:
                    echoes.append(echo)
            elif self.buffer.startswith(p.ROBOT_CONTROL_HEADER):
                if len(self.buffer) < p.ROBOT_CONTROL_FRAME_SIZE:
                    break
                frame = bytes(self.buffer[:p.ROBOT_CONTROL_FRAME_SIZE])
                (crc,) = struct.unpack('<H', frame[-2:])
                if p.crc16(frame[:-2]) != crc:
                    self.crc_failures += 1
                    del self.buffer[:1]
                    continue
                del self.buffer[:p.ROBOT_CONTROL_FRAME_SIZE]
                self.frames['control'] += 1
                self._control(frame[1])
            else:
                del self.buffer[:1]          # resynchronise on the next header
        return echoes

    def _control(self, flags):
        held = bool(flags & self.p.CONTROL_VALID)
        if self.authority and not held:
            vx, vy, _ = self.command
            # ADR 0028: released without an explicit zero -> translation kept.
            self.command = (vx, vy, 0.0) if self.retain else (0.0, 0.0, 0.0)
        self.authority = held

    def _velocity(self, wire_vx, wire_vy, wire_wz):
        if not self.authority:
            return None
        sx, sy, sw = self.wire_signs
        self.command = (wire_vx * sx, wire_vy * sy, wire_wz * sw)
        return self.echo_frame(*self.command)

    # ---- encoding -------------------------------------------------------------
    def echo_frame(self, vx, vy, wz):
        """The A6 frame the firmware sends for an executed ROS-frame command, in
        its own echo conventions; the adapter's normalize_command_echo and echo
        signs turn it back into (vx, vy, wz)."""
        ex, ey, ew = self.echo_signs
        payload = struct.pack('<2s4f', self.p.RADAR_TELEMETRY_HEADER, vx * ex, vy * ey,
                              wz * ew * self.angular_scale, 0.0)
        return payload + bytes([self.p.crc8(payload)])
