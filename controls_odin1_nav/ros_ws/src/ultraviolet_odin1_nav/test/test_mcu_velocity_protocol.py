import math
import struct

import pytest

from mcu_velocity_protocol import apply_axis_signs
from mcu_velocity_protocol import build_control_frame
from mcu_velocity_protocol import build_velocity_frame
from mcu_velocity_protocol import CHASSIS_CONTROL_FLAGS
from mcu_velocity_protocol import crc8
from mcu_velocity_protocol import crc16
from mcu_velocity_protocol import gate_velocity_for_cloud
from mcu_velocity_protocol import limit_velocity
from mcu_velocity_protocol import normalize_command_echo
from mcu_velocity_protocol import TelemetryParser


def telemetry_frame(vx, vy, wz):
    payload = struct.pack("<2s4f", b"\xA6\x6A", vx, vy, wz, 0.0)
    return payload + bytes([crc8(payload)])


def test_builds_reference_compatible_frames():
    velocity = build_velocity_frame(0.10, -0.05, 0.20)
    assert len(velocity) == 19
    assert velocity[:2] == b"\xA5\x5A"
    assert crc8(velocity[:-1]) == velocity[-1]

    control = build_control_frame()
    assert len(control) == 16
    assert control[:2] == bytes([0xA3, CHASSIS_CONTROL_FLAGS])
    assert crc16(control[:-2]) == struct.unpack("<H", control[-2:])[0]


def test_limits_holonomic_speed_without_changing_direction():
    vx, vy, wz = limit_velocity(0.30, 0.40, 0.80, 0.20, 0.35)
    assert math.hypot(vx, vy) == pytest.approx(0.20)
    assert vx / vy == pytest.approx(0.30 / 0.40)
    assert wz == pytest.approx(0.35)


def test_normalizes_firmware_angular_command_echo():
    assert normalize_command_echo(-0.10, 0.05, 3000.0, 15000.0) == pytest.approx(
        (-0.10, 0.05, 0.20)
    )


def test_adapts_ros_axes_for_the_currently_flashed_firmware():
    wire = apply_axis_signs(0.10, 0.05, 0.20, 1.0, -1.0, 1.0)
    assert wire == pytest.approx((0.10, -0.05, 0.20))

    ros_echo = apply_axis_signs(-0.10, -0.05, 0.20, -1.0, -1.0, 1.0)
    assert ros_echo == pytest.approx((0.10, 0.05, 0.20))


@pytest.mark.parametrize("sign", [0.0, 0.5, -2.0, float("nan"), True])
def test_rejects_invalid_axis_sign(sign):
    with pytest.raises(ValueError):
        apply_axis_signs(0.0, 0.0, 0.0, 1.0, sign, 1.0)


@pytest.mark.parametrize("scale", [0.0, -1.0, float("nan")])
def test_rejects_invalid_firmware_angular_command_scale(scale):
    with pytest.raises(ValueError):
        normalize_command_echo(0.0, 0.0, 0.0, scale)


def test_cloud_gate_passes_only_with_fresh_local_receipt():
    command = (0.10, -0.05, 0.20)
    assert gate_velocity_for_cloud(command, 0.25, 0.50) == command
    assert gate_velocity_for_cloud(command, None, 0.50) == (0.0, 0.0, 0.0)
    assert gate_velocity_for_cloud(command, 0.51, 0.50) == (0.0, 0.0, 0.0)


@pytest.mark.parametrize("age", [-0.01, float("nan"), float("inf")])
def test_cloud_gate_fails_closed_on_invalid_age(age):
    assert gate_velocity_for_cloud((0.10, 0.0, 0.0), age, 0.50) == (
        0.0,
        0.0,
        0.0,
    )


@pytest.mark.parametrize(
    "values",
    [
        (float("nan"), 0.0, 0.0, 0.2, 0.35),
        (0.0, 0.0, 0.0, 0.0, 0.35),
        (0.0, 0.0, 0.0, 0.2, -0.35),
    ],
)
def test_rejects_invalid_velocity_or_limits(values):
    with pytest.raises(ValueError):
        limit_velocity(*values)


def test_parser_resynchronizes_and_rejects_bad_crc():
    first = telemetry_frame(-0.10, 0.05, 0.0)
    second = telemetry_frame(0.0, 0.0, 0.0)
    bad = bytearray(first)
    bad[-1] ^= 0x01

    parser = TelemetryParser()
    assert parser.feed(b"junk" + first[:7]) == []
    echoes = parser.feed(first[7:] + bytes(bad) + second)

    assert echoes[0] == pytest.approx((-0.10, 0.05, 0.0))
    assert echoes[1] == pytest.approx((0.0, 0.0, 0.0))
    assert parser.crc_failures == 1
