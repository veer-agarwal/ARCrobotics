"""Virtual Type C USB CDC endpoint for CV_Detection@c510a54.

The production executable uses SP/ST, not its unused seasky_protocol.cpp.
SP commands: 29 bytes, mode + six float32 radians/rates + reflected CRC16.
SP feedback: 43 bytes, mode + wxyz quaternion + attitude/rates + speed + count.
See yolo_cpp/src/stm32_serial_bridge_node.cpp and test/test_serial_reconnect.py.
This endpoint owns bytes only; the existing TypeCVision and Gazebo own motion.
"""
import errno
import math
import os
import pty
import struct
import tty


def crc16(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0x8408 if crc & 1 else 0)
    return crc


class CommandParser:
    def __init__(self):
        self.buffer = bytearray()
        self.frames = 0
        self.rejected = 0

    def feed(self, data):
        self.buffer.extend(data)
        commands = []
        while len(self.buffer) >= 2:
            if self.buffer[:2] != b'SP':
                del self.buffer[0]
                continue
            if len(self.buffer) < 29:
                break
            frame = self.buffer[:29]
            if crc16(frame[:-2]) != struct.unpack_from('<H', frame, 27)[0]:
                self.rejected += 1
                del self.buffer[0]
                continue
            del self.buffer[:29]
            mode, *values = struct.unpack_from('<B6f', frame, 2)
            if mode not in (0, 1, 2) or not all(math.isfinite(v) for v in values):
                self.rejected += 1
                continue
            self.frames += 1
            commands.append((mode, values[0], values[3]))
        return commands


def attitude_frame(yaw, pitch, roll, yaw_rate, pitch_rate):
    """Angles/rates in controller inertial coordinates, radians and rad/s."""
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    quaternion = (cr*cp*cy + sr*sp*sy, sr*cp*cy - cr*sp*sy,
                  cr*sp*cy + sr*cp*sy, cr*cp*sy - sr*sp*cy)
    payload = b'SP\x01' + struct.pack('<9fH', *quaternion, yaw, yaw_rate,
                                     pitch, pitch_rate, 0.0, 0)
    return payload + struct.pack('<H', crc16(payload))


class TypeCSerial:
    def __init__(self, link):
        if os.path.lexists(link):
            raise RuntimeError(f'virtual Type C path already exists: {link}')
        self.master, self.slave = pty.openpty()
        self.link = link
        tty.setraw(self.slave)
        os.set_blocking(self.master, False)
        try:
            os.symlink(os.ttyname(self.slave), link)
        except Exception:
            os.close(self.master)
            os.close(self.slave)
            raise
        self.parser = CommandParser()
        self.pending = b''

    def receive(self):
        commands = []
        # Bound each tick's work so a bad sender cannot starve the motor loop.
        for _ in range(8):
            try:
                data = os.read(self.master, 4096)
            except BlockingIOError:
                break
            if not data:
                break
            commands.extend(self.parser.feed(data))
        return commands

    def feedback(self, *attitude):
        # Finish a partial frame before sending the newest sample. Drop whole
        # unsent samples under backpressure; never accumulate stale telemetry.
        if not self.pending:
            self.pending = attitude_frame(*attitude)
        try:
            self.pending = self.pending[os.write(self.master, self.pending):]
        except OSError as error:
            if error.errno not in (errno.EAGAIN, errno.EWOULDBLOCK):
                raise

    def close(self):
        if os.path.islink(self.link) and os.readlink(self.link) == os.ttyname(self.slave):
            os.unlink(self.link)
        os.close(self.master)
        os.close(self.slave)
