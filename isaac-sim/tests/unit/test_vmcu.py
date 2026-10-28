"""The ArcSim virtual MCU against the PRODUCTION chassis codec (controls_odin1_nav
mcu_velocity_protocol.py at its pin): what the adapter sends, the virtual MCU
executes; what the virtual MCU echoes, the adapter decodes back."""
import ast
import os
import sys
import unittest

from arc_sim import paths

from ._deps import needs

SCRIPTS = os.path.join(paths.dep('controls_odin1_nav'), 'ros_ws', 'src', 'ultraviolet_odin1_nav',
                       'scripts')
sys.path.insert(0, os.path.join(paths.SIMULATION_DIR, 'arc_hardware'))


def adapter_defaults():
    """The production adapter's declared parameter defaults, read from its source."""
    with open(os.path.join(SCRIPTS, 'mcu_velocity_adapter.py'), encoding='utf-8') as handle:
        tree = ast.parse(handle.read())
    out = {}
    for node in ast.walk(tree):
        if (isinstance(node, ast.Call) and getattr(node.func, 'attr', '') == 'declare_parameter'
                and len(node.args) == 2):
            try:
                out[ast.literal_eval(node.args[0])] = ast.literal_eval(node.args[1])
            except ValueError:
                pass
    return out


@needs('controls_odin1_nav')
class VirtualMcuParity(unittest.TestCase):
    def setUp(self):
        sys.path.insert(0, SCRIPTS)
        import mcu_velocity_protocol as protocol
        from vmcu import VirtualMcu
        self.p = protocol
        d = adapter_defaults()
        self.d = d
        self.wire = (d['wire_vx_sign'], d['wire_vy_sign'], d['wire_wz_sign'])
        self.echo = (d['echo_vx_sign'], d['echo_vy_sign'], d['echo_wz_sign'])
        self.mcu = VirtualMcu(protocol, self.wire, self.echo, d['firmware_angular_command_scale'])

    def adapter_send(self, vx, vy, wz):
        """What production mcu_velocity_adapter.py writes for one /cmd_vel."""
        p, d = self.p, self.d
        vx, vy, wz = p.limit_velocity(vx, vy, wz, d['max_linear_speed'], d['max_angular_speed'])
        return p.build_velocity_frame(*p.apply_axis_signs(vx, vy, wz, *self.wire)), (vx, vy, wz)

    def adapter_decode(self, frames):
        """How production mcu_velocity_adapter.py reads the echoes."""
        p, d = self.p, self.d
        out = []
        for vx, vy, fw in p.TelemetryParser().feed(b''.join(frames)):
            vx, vy, wz = p.normalize_command_echo(vx, vy, fw, d['firmware_angular_command_scale'])
            out.append(p.apply_axis_signs(vx, vy, wz, *self.echo))
        return out

    def test_the_defaults_match_the_production_adapter(self):
        self.assertEqual(self.wire, (1.0, -1.0, 1.0))
        self.assertEqual(self.echo, (-1.0, -1.0, 1.0))
        self.assertEqual(self.d['max_linear_speed'], 0.20)

    def test_no_motion_without_authority(self):
        frame, _ = self.adapter_send(0.1, 0.0, 0.0)
        self.assertEqual(self.mcu.feed(frame), [])
        self.assertEqual(self.mcu.command, (0.0, 0.0, 0.0))

    def test_commands_round_trip_through_the_production_codec(self):
        self.mcu.feed(self.p.build_control_frame(self.p.CHASSIS_CONTROL_FLAGS))
        for command in ((0.15, 0.0, 0.0), (0.0, -0.1, 0.0), (0.0, 0.0, 0.3), (0.1, 0.1, -0.2),
                        (1.0, 0.0, 2.0)):                       # the last one is limited
            with self.subTest(command=command):
                frame, limited = self.adapter_send(*command)
                echoes = self.mcu.feed(frame)
                for got, want in zip(self.mcu.command, limited):
                    self.assertAlmostEqual(got, want, places=6)   # the motors get the ROS command
                decoded = self.adapter_decode(echoes)
                self.assertEqual(len(decoded), 1)
                for got, want in zip(decoded[0], limited):
                    self.assertAlmostEqual(got, want, places=5)   # the adapter sees its own command

    def test_split_frames_and_garbage_resynchronise(self):
        self.mcu.feed(self.p.build_control_frame(self.p.CHASSIS_CONTROL_FLAGS))
        frame, _ = self.adapter_send(0.1, 0.0, 0.0)
        corrupt = bytearray(frame)
        corrupt[5] ^= 0xFF
        self.assertEqual(self.mcu.feed(b'\x00\x13' + bytes(corrupt) + frame[:7]), [])
        self.assertEqual(len(self.mcu.feed(frame[7:])), 1)
        self.assertGreaterEqual(self.mcu.crc_failures, 1)

    def test_authority_release_keeps_translation_as_the_firmware_did(self):
        """ADR 0028: released without an explicit zero first -> translation retained."""
        self.mcu.feed(self.p.build_control_frame(self.p.CHASSIS_CONTROL_FLAGS))
        self.mcu.feed(self.adapter_send(0.15, 0.05, 0.3)[0])
        self.mcu.feed(self.p.build_control_frame(0))
        self.assertAlmostEqual(self.mcu.command[0], 0.15, places=6)
        self.assertEqual(self.mcu.command[2], 0.0)
        # The adapter's own shutdown sends zero with authority first, so it stops.
        self.mcu.feed(self.p.build_control_frame(self.p.CHASSIS_CONTROL_FLAGS))
        self.mcu.feed(self.adapter_send(0.0, 0.0, 0.0)[0])
        self.mcu.feed(self.p.build_control_frame(0))
        self.assertEqual(self.mcu.command, (0.0, 0.0, 0.0))


if __name__ == '__main__':
    unittest.main()
