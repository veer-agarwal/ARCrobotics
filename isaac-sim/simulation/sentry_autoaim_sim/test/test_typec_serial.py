"""Wire compatibility against the pinned production C++ implementation.

Compiles the actual packet functions from stm32_serial_bridge_node.cpp without
ROS. This verifies bytes and a real PTY; it does not claim Gazebo integration.
"""
import os
from pathlib import Path
import shutil
import subprocess
import sys

import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sentry_autoaim_sim.typec_serial import CommandParser, TypeCSerial, attitude_frame

REPO = Path(__file__).resolve().parents[3]
SOURCE = Path(os.environ.get('CV_DETECTION_DIR', REPO / 'deps/CV_Detection')) / 'yolo_cpp/src/stm32_serial_bridge_node.cpp'


def production_codec(root):
    if not SOURCE.is_file() or not shutil.which('g++'):
        raise unittest.SkipTest('pinned CV_Detection and g++ required')
    production = SOURCE.read_text()
    packet_code = production[production.index('constexpr uint8_t SP_HEADER_0'):
                             production.index('/// Convert an integer baud rate')]
    cpp = root / 'codec.cpp'
    cpp.write_text('''#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <cstdio>
#include <optional>
#include <vector>
''' + packet_code + r'''
int main(int argc, char**) {
  if (argc == 1) {
    auto frame = build_sp_command_frame(1, 0.4F, 0, 0, -0.2F, 0, 0);
    std::fwrite(frame.data(), 1, frame.size(), stdout);
  } else {
    std::vector<uint8_t> bytes;
    int c;
    while ((c = std::getchar()) != EOF) bytes.push_back(c);
    auto frames = parse_sp_st_frames(bytes);
    if (frames.size() != 1 || !bytes.empty()) return 1;
    auto f = frames[0];
    std::printf("%.7f %.7f %.7f %.7f %.7f", f.yaw, f.pitch, f.roll, f.yaw_rate, f.pitch_rate);
  }
}
''')
    binary = root / 'codec'
    subprocess.run(['g++', '-std=c++17', '-O1', str(cpp), '-o', str(binary)], check=True)
    return binary


class SerialCompatibility(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory(prefix='arc-production-typec-')
        cls.addClassCleanup(cls.temp.cleanup)
        cls.binary = production_codec(Path(cls.temp.name))

    def assert_command(self, commands):
        self.assertEqual(len(commands), 1)
        mode, yaw, pitch = commands[0]
        self.assertEqual(mode, 1)
        self.assertAlmostEqual(yaw, 0.4, places=6)
        self.assertAlmostEqual(pitch, -0.2, places=6)

    def test_commands_from_unchanged_production_cpp(self):
        packet = subprocess.check_output([str(self.binary)])
        parser = CommandParser()
        corrupt = bytearray(packet)
        corrupt[4] ^= 1
        self.assertEqual(parser.feed(b'noise' + corrupt + packet[:8]), [])
        self.assert_command(parser.feed(packet[8:]))
        self.assertEqual(parser.frames, 1)
        self.assertEqual(parser.rejected, 1)

    def test_feedback_decoded_by_unchanged_production_cpp(self):
        expected = (0.4, -0.2, 0.1, 0.5, -0.6)
        result = subprocess.check_output([str(self.binary), 'decode'], input=attitude_frame(*expected))
        for got, want in zip(map(float, result.split()), expected):
            self.assertAlmostEqual(got, want, places=6)

    def test_real_pty_round_trip_and_cleanup(self):
        with tempfile.TemporaryDirectory(prefix='arc-typec-pty-') as directory:
            link = Path(directory) / 'typec'
            serial = TypeCSerial(str(link))
            slave = os.open(link, os.O_RDWR | os.O_NONBLOCK)
            try:
                os.write(slave, subprocess.check_output([str(self.binary)]))
                import select
                self.assertTrue(select.select([serial.master], [], [], 1)[0])
                self.assert_command(serial.receive())
                serial.feedback(0.4, -0.2, 0.1, 0.5, -0.6)
                self.assertTrue(select.select([slave], [], [], 1)[0])
                feedback = os.read(slave, 4096)
                subprocess.run([str(self.binary), 'decode'], input=feedback, check=True,
                               stdout=subprocess.PIPE)
            finally:
                os.close(slave)
                serial.close()
            self.assertFalse(link.exists())

    def test_existing_device_path_is_preserved(self):
        with tempfile.TemporaryDirectory(prefix='arc-typec-path-') as directory:
            link = Path(directory) / 'typec'
            link.write_text('user file')
            with self.assertRaisesRegex(RuntimeError, 'already exists'):
                TypeCSerial(str(link))
            self.assertEqual(link.read_text(), 'user file')


if __name__ == '__main__':
    unittest.main()
