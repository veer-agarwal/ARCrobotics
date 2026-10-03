"""The Python Type C port (accel_limited variant) must match the firmware snapshot in CV_Detection.

Compiles a small C++ program against yolo_cpp/test/fixtures/typec_vision_reference.hpp (generated from
the Type C firmware by CV_Detection's tools/snapshot-typec-vision.py), feeds it and the Python port the
same random packets and ticks, and compares every command. Skipped when CV_Detection or a C++ compiler
is not available. Set CV_DETECTION_DIR to the checkout (default: ../CV_Detection next to this repo).
"""
import os
from pathlib import Path
import random
import shutil
import subprocess
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sentry_autoaim_sim.typec import TypeCVision  # noqa: E402

REPO = Path(__file__).resolve().parents[4]
FIXTURE = Path(os.environ.get('CV_DETECTION_DIR', REPO.parent / 'CV_Detection')) \
    / 'yolo_cpp' / 'test' / 'fixtures' / 'typec_vision_reference.hpp'

HARNESS = r'''
#include <cmath>
#include <cstdio>
#include "typec_vision_reference.hpp"
using namespace sentry_reference;
int main() {
  char kind; float a, b, c, d;
  while (std::scanf(" %c %f %f %f %f", &kind, &a, &b, &c, &d) == 5) {
    if (kind == 'R') { ResetVisionCmdFilter(a, b); }
    else if (kind == 'P') {
      gimbal_fetch_data.yaw_actual_angle = c; gimbal_fetch_data.pitch_actual_angle = d;
      UpdateVisionTargetFilter(a, b, 0, 0, 0, 0);
    } else {
      ApplyVisionAxisSlew(vision_yaw_target_filtered, &vision_yaw_cmd_filtered,
        &vision_yaw_slew_rate_deg_s, VISION_YAW_MAX_SLEW_DEG_S, VISION_YAW_MAX_ACCEL_DEG_S2, .005F);
      ApplyVisionAxisSlew(vision_pitch_target_filtered, &vision_pitch_cmd_filtered,
        &vision_pitch_slew_rate_deg_s, VISION_PITCH_MAX_SLEW_DEG_S, VISION_PITCH_MAX_ACCEL_DEG_S2, .005F);
      std::printf("%.6f %.6f\n", vision_yaw_cmd_filtered, vision_pitch_cmd_filtered);
    }
  }
}
'''


@pytest.mark.skipif(not FIXTURE.is_file(), reason=f'CV_Detection fixture not found at {FIXTURE}')
@pytest.mark.skipif(shutil.which('g++') is None, reason='g++ not available')
def test_accel_limited_port_matches_firmware_fixture(tmp_path):
    source = tmp_path / 'harness.cpp'
    source.write_text(HARNESS)
    binary = tmp_path / 'harness'
    subprocess.run(['g++', '-std=c++17', '-O1', '-I', str(FIXTURE.parent), str(source), '-o', str(binary)],
                   check=True)

    rng = random.Random(4242)
    commands = ['R 0 0 0 0']
    port = TypeCVision(variant='accel_limited')
    port.reset(0.0, 0.0)
    expected = []
    target_yaw, target_pitch = 0.0, 0.0
    for tick in range(4000):
        if tick % 6 == 0:
            # Packets at ~33 Hz with occasional large target jumps and reversals.
            if rng.random() < 0.05:
                target_yaw = rng.uniform(-90, 90)
                target_pitch = rng.uniform(-20, 20)
            else:
                target_yaw += rng.uniform(-3, 3)
                target_pitch += rng.uniform(-1, 1)
            actual_yaw, actual_pitch = port.yaw_cmd, port.pitch_cmd
            commands.append(f'P {target_yaw:.6f} {target_pitch:.6f} {actual_yaw:.6f} {actual_pitch:.6f}')
            port.update_target(target_yaw, target_pitch, actual_yaw, actual_pitch)
        commands.append('T 0 0 0 0')
        port._apply_slew(0.005)
        expected.append((port.yaw_cmd, port.pitch_cmd))

    result = subprocess.run([str(binary)], input='\n'.join(commands) + '\n', capture_output=True,
                            text=True, check=True)
    firmware = [tuple(map(float, line.split())) for line in result.stdout.splitlines()]
    assert len(firmware) == len(expected)
    worst = max(max(abs(f[0] - p[0]), abs(f[1] - p[1])) for f, p in zip(firmware, expected))
    # The firmware computes in float32; the port in float64.
    assert worst < 0.05, f'largest yaw/pitch command difference {worst:.4f} deg'
