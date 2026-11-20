"""Exercise drivetrain spin through the existing controller step without ROS."""
from collections import deque
import importlib.util
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location('spin_controller', ROOT / 'simulation/sentry_sim/scripts/swerve_controller.py')
controller = importlib.util.module_from_spec(spec)
spec.loader.exec_module(controller)


class ChassisSpinTest(unittest.TestCase):
    def drive(self, rate, independent=True, target=(0., 0., 0.), drive='mecanum'):
        node = controller.SwerveController.__new__(controller.SwerveController)
        node.now_s = lambda: 1.
        node.get_parameter = lambda name: SimpleNamespace(value=rate)
        node.has_independent_gimbal = independent
        node.pending = deque()
        node.target, node.last_cmd_time = target, 1.
        node.timeout, node.latency, node.dt = .5, .02, .01
        node.cur, node.max_a, node.max_aw, node.max_w = [0., 0., 0.], 4., 12., 6.
        node.fixed, node.drive, node.r = drive != 'swerve', drive, .065
        node.have_joints, node.tol = False, .35
        node.steer_actual = {name: 0. for name in controller.MODULES}
        node.steer_cmd = {name: 0. for name in controller.MODULES}
        node.steer_vel_cmd = {name: 0. for name in controller.MODULES}
        node.flip = {name: 1 for name in controller.MODULES}
        node.pub_steer = {name: Mock() for name in controller.MODULES}
        node.pos = controller.module_positions(.18, .18)
        node.wheel_max_rate, node.wheel_deadband = 50., .3
        node.pub_wheel = {name: Mock() for name in controller.MODULES}
        node.wheel_actual = {name: 0. for name in controller.MODULES}
        node.wheel_cmd = {name: 0. for name in controller.MODULES}
        node.pub_state = Mock()
        with patch.object(controller, 'Float64', SimpleNamespace, create=True), \
             patch.object(controller, 'Float64MultiArray', SimpleNamespace, create=True):
            node.step()
        return node

    def test_spin_without_translation_drives_wheels(self):
        left = self.drive(1.)
        right = self.drive(-1.)
        self.assertGreater(left.cur[2], 0.)
        self.assertEqual(left.cur[2], -right.cur[2])
        self.assertEqual(left.cur[:2], [0., 0.])
        self.assertTrue(any(abs(pub.publish.call_args.args[0].data) > 0.
                            for pub in left.pub_wheel.values()))

    def test_swerve_spin_produces_individual_wheel_commands(self):
        node = self.drive(1., drive='swerve')
        self.assertTrue(all(abs(pub.publish.call_args.args[0].data) > 0.
                            for pub in node.pub_wheel.values()))
        self.assertTrue(any(abs(angle) > .1 for angle in node.steer_cmd.values()))

    def test_follow_restores_commanded_yaw(self):
        self.assertLess(self.drive(0., target=(.5, 0., -.5)).cur[2], 0.)

    def test_spin_requires_separate_gimbal_joint(self):
        self.assertEqual(self.drive(1., independent=False).cur[2], 0.)

    def test_translation_preserved_during_spin(self):
        node = self.drive(1., target=(.5, -.5, -1.))
        self.assertGreater(node.cur[0], 0.)
        self.assertLess(node.cur[1], 0.)
        self.assertGreater(node.cur[2], 0.)

    def test_rejects_invalid_rates_and_missing_gimbal(self):
        import sys
        node = controller.SwerveController.__new__(controller.SwerveController)
        node.has_independent_gimbal = True
        messages = SimpleNamespace(SetParametersResult=SimpleNamespace)
        with patch.dict(sys.modules, {'rcl_interfaces.msg': messages}):
            for rate in (float('nan'), float('inf'), 3., True, 'left'):
                result = node.validate_spin([SimpleNamespace(name='chassis_spin_rate', value=rate)])
                self.assertFalse(result.successful)
            node.has_independent_gimbal = False
            self.assertFalse(node.validate_spin([SimpleNamespace(name='chassis_spin_rate', value=1.)]).successful)
            self.assertTrue(node.validate_spin([SimpleNamespace(name='chassis_spin_rate', value=0.)]).successful)


class ChassisRoutingTest(unittest.TestCase):
    def test_dashboard_routes_to_simulation_chassis_endpoint(self):
        from arc_sim.launcher import Launcher
        launcher = Launcher.__new__(Launcher)
        launcher._bridge = Mock(return_value=((200, b'{"ok": true}'), None))
        self.assertEqual(launcher.operator_action({'kind': 'chassis', 'motion': 'left'}), {'ok': True})
        launcher._bridge.assert_called_once_with('/chassis', body={'kind': 'chassis', 'motion': 'left'})
