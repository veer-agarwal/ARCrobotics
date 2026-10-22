"""The dashboard bridge's state (simulation/arc_dashboard/dashboard_state.py),
from synthetic messages: poses, headings, plate facings, the estimate's frame
conversion, trails. Pure Python: no ROS, no simulator."""
import math
import os
import sys
import unittest

from arc_sim import paths

sys.path.insert(0, os.path.join(paths.SIMULATION_DIR, 'arc_dashboard'))
import dashboard_state as ds  # noqa: E402


def quat_from_matrix(m):
    trace = m[0][0] + m[1][1] + m[2][2]
    if trace > 0:
        s = math.sqrt(trace + 1.0) * 2
        return ((m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s, 0.25 * s)
    if m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        s = math.sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2
        return (0.25 * s, (m[0][1] + m[1][0]) / s, (m[0][2] + m[2][0]) / s, (m[2][1] - m[1][2]) / s)
    if m[1][1] > m[2][2]:
        s = math.sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2
        return ((m[0][1] + m[1][0]) / s, 0.25 * s, (m[1][2] + m[2][1]) / s, (m[0][2] - m[2][0]) / s)
    s = math.sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2
    return ((m[0][2] + m[2][0]) / s, (m[1][2] + m[2][1]) / s, 0.25 * s, (m[1][0] - m[0][1]) / s)


def yaw_quat(yaw):
    return (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))


def plate(center, robot_yaw, index, radius=0.26):
    """A plate of a four-plate robot, as Gazebo reports it: its frame's +z
    points into the robot (geometry.py, armor plate frame)."""
    a = robot_yaw + index * math.pi / 2
    out = (math.cos(a), math.sin(a), 0.0)
    z = (-out[0], -out[1], 0.0)                      # into the robot
    x = (-math.sin(a), math.cos(a), 0.0)             # along the plate
    y = (z[1] * x[2] - z[2] * x[1], z[2] * x[0] - z[0] * x[2], z[0] * x[1] - z[1] * x[0])
    m = [[x[0], y[0], z[0]], [x[1], y[1], z[1]], [x[2], y[2], z[2]]]
    return (center[0] + radius * out[0], center[1] + radius * out[1], 0.192) + quat_from_matrix(m)


class Truth(unittest.TestCase):
    def test_sentry_pose_and_heading(self):
        state = ds.State()
        state.sentry_pose = (-2.05, 0.4, 0.05) + yaw_quat(0.6)
        state.sentry_twist = (0.3, 0.4, 0.0)
        s = state.snapshot()['truth']['sentry']
        self.assertEqual((s['x'], s['y']), (-2.05, 0.4))
        self.assertAlmostEqual(s['yaw'], 0.6, places=4)
        self.assertAlmostEqual(s['speed'], 0.5)

    def test_opponent_centre_heading_and_plate_facings(self):
        for yaw in (0.0, 1.0, -2.5):
            with self.subTest(yaw=yaw):
                state = ds.State()
                state.plates = [plate((1.0, -0.5), yaw, i) for i in range(4)]
                o = state.snapshot()['truth']['opponent']
                self.assertAlmostEqual(o['x'], 1.0, places=3)
                self.assertAlmostEqual(o['y'], -0.5, places=3)
                self.assertAlmostEqual(math.atan2(math.sin(o['yaw'] - yaw), math.cos(o['yaw'] - yaw)),
                                       0.0, places=3)
                for i, p in enumerate(o['plates']):
                    want = yaw + i * math.pi / 2
                    self.assertAlmostEqual(math.cos(p['facing'] - want), 1.0, places=4)

    def test_no_opponent_until_every_plate_is_known(self):
        state = ds.State()
        state.plates[0] = plate((0, 0), 0, 0)
        self.assertIsNone(state.snapshot()['truth']['opponent'])

    def test_gimbal_yaw_from_tf(self):
        state = ds.State()
        state.sentry_pose = (0, 0, 0) + yaw_quat(0.0)
        state.link = (0.0, 0.0, 0.5) + yaw_quat(0.8)
        s = state.snapshot()['truth']['sentry']
        self.assertAlmostEqual(s['gimbal_yaw'], 0.8, places=4)
        # The camera is the mount offset (0.05, 0, 0.06) on pitch_link.
        self.assertAlmostEqual(s['camera']['x'], 0.05 * math.cos(0.8), places=3)
        self.assertAlmostEqual(s['camera']['z'], 0.56, places=3)


class Estimate(unittest.TestCase):
    def _state(self, link_yaw=0.0):
        state = ds.State()
        state.link = (-2.0, 0.0, 0.494) + yaw_quat(link_yaw)
        return state

    def test_gimbal_inertial_is_world_aligned(self):
        # gimbal_inertial: x right, y down, z forward at attitude zero = world +x.
        state = self._state(link_yaw=0.7)          # the gimbal's own yaw does not matter
        state.set_target('processor', 'gimbal_inertial', True, 1, [0.5, 0.0, 2.0], [0.4, 0.0, 2.3],
                         True, False)
        e = state.snapshot()['estimate']['processor']
        camera = state.camera_pose()[0]
        self.assertAlmostEqual(e['position']['x'], camera[0] + 2.0, places=3)   # forward
        self.assertAlmostEqual(e['position']['y'], camera[1] - 0.5, places=3)   # right = -y
        self.assertAlmostEqual(e['robot_center']['x'], camera[0] + 2.3, places=3)

    def test_camera_optical_follows_the_link(self):
        state = self._state(link_yaw=math.pi / 2)
        state.set_target('tracker', 'camera_optical_frame', True, 1, [0.0, 0.0, 1.0], None, True, False)
        e = state.snapshot()['estimate']['tracker']
        camera = state.camera_pose()[0]
        self.assertAlmostEqual(e['position']['x'], camera[0], places=3)
        self.assertAlmostEqual(e['position']['y'], camera[1] + 1.0, places=3)    # forward = +y
        self.assertNotIn('robot_center', e)

    def test_estimate_is_never_mixed_with_truth(self):
        state = self._state()
        state.set_target('processor', 'gimbal_inertial', True, 1, [0, 0, 2], None, True, False)
        snap = state.snapshot()
        self.assertIn('processor', snap['estimate'])
        self.assertNotIn('processor', snap['truth'])
        self.assertIsNone(snap['truth']['opponent'])

    def test_no_target_and_unknown_frames(self):
        state = self._state()
        state.set_target('processor', 'gimbal_inertial', False, 0, None, None, False, False)
        self.assertIsNone(state.snapshot()['estimate']['processor'])
        state.set_target('processor', 'map', True, 1, [1, 0, 0], None, True, False)
        self.assertEqual(state.snapshot()['estimate']['processor'], {'unsupported_frame': 'map'})
        self.assertIsNone(ds.State().snapshot()['estimate']['processor'])   # no TF yet

    def test_aim_ray_direction(self):
        state = self._state()
        state.aim = {'has_solution': True, 'yaw': 0.2, 'pitch': 0.05, 'suggest_fire': False,
                     'status': 'ok', 'range': 2.0}
        aim = state.snapshot()['aim']
        self.assertAlmostEqual(aim['ray_world_yaw'], -0.2)       # +yaw is to the right
        self.assertAlmostEqual(aim['ray_world_pitch'], 0.05)


class Evaluation(unittest.TestCase):
    def test_gimbal_error_against_tf_and_its_sign(self):
        state = ds.State()
        state.link = (0.0, 0.0, 0.5) + yaw_quat(0.2)            # gimbal turned 0.2 rad LEFT
        yaw, pitch = ds.attitude_of_link(ds.quat_to_matrix(*yaw_quat(0.2)))
        self.assertAlmostEqual(yaw, -0.2, places=6)              # +yaw is to the RIGHT
        self.assertAlmostEqual(pitch, 0.0, places=6)
        state.gimbal = (-0.2, 0.0)
        e = state.evaluation(None)
        self.assertAlmostEqual(e['gimbal_yaw_error_deg'], 0.0, places=3)
        state.gimbal = (-0.1, 0.0)
        self.assertAlmostEqual(state.evaluation(None)['gimbal_yaw_error_deg'], 5.7296, places=3)

    def test_target_errors(self):
        state = ds.State()
        state.link = (-2.0, 0.0, 0.494) + yaw_quat(0.0)
        state.plates = [plate((0.0, 0.0), 0.0, i) for i in range(4)]
        camera = state.camera_pose()[0]
        # Estimate: centre 2.10 m ahead of the camera (0.05 behind truth), plate on plate 2's spot.
        state.set_target('processor', 'gimbal_inertial', True, 1,
                         [0.0, -(0.192 - camera[2]), -0.26 - camera[0]],
                         [0.0, 0.0, 0.05 - camera[0]], True, False)
        e = state.snapshot()['evaluation']
        self.assertAlmostEqual(e['target_center_error_m'], 0.05, places=3)
        self.assertAlmostEqual(e['target_plate_error_m'], 0.0, places=3)


class Trails(unittest.TestCase):
    def test_trails_are_sampled_and_windowed(self):
        state = ds.State()
        for k in range(300):
            state.sim_time = k * 0.1
            state.sentry_pose = (k * 0.01, 0.0, 0.0) + yaw_quat(0.0)
            snap = state.snapshot()
        trail = snap['trails']['sentry']
        self.assertTrue(all(b[0] - a[0] >= ds.TRAIL_DT_S - 1e-6 for a, b in zip(trail, trail[1:])))
        self.assertLessEqual(trail[-1][0] - trail[0][0], ds.TRAIL_S)
        self.assertGreater(len(trail), 90)
        self.assertEqual(snap['trails']['opponent'], [])

    def test_trails_restart_when_simulation_time_goes_back(self):
        state = ds.State()
        state.sentry_pose = (0, 0, 0) + yaw_quat(0)
        for t in (10.0, 10.5, 11.0):
            state.sim_time = t
            state.snapshot()
        state.sim_time = 0.5                     # a new world (Reset Scenario)
        self.assertEqual(len(state.snapshot()['trails']['sentry']), 1)


class BrowserControlRegression(unittest.TestCase):
    def test_actual_bridge_drive_handler_and_stop(self):
        # Execute the real handler with ROS message stand-ins, without ROS/Docker.
        import ast
        import threading
        import time
        from pathlib import Path
        from types import SimpleNamespace as NS, ModuleType
        from unittest.mock import patch
        source = Path(paths.SIMULATION_DIR) / 'arc_dashboard/dashboard_bridge.py'
        tree = ast.parse(source.read_text())
        bridge = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'Bridge')
        method = next(n for n in bridge.body if isinstance(n, ast.FunctionDef) and n.name == 'operator_action')
        namespace = dict(math=math, time=time)
        exec(compile(ast.Module(body=[method], type_ignores=[]), str(source), 'exec'), namespace)
        def twist():
            return NS(linear=NS(x=0., y=0., z=0.), angular=NS(x=0., y=0., z=0.))
        geom, std = ModuleType('geometry_msgs.msg'), ModuleType('std_msgs.msg')
        geom.Twist, std.Int32 = twist, lambda **kw: NS(**kw)
        messages = []
        node = NS(lock=threading.Lock(), autonomy=False, clock_wall=time.monotonic(),
                  control_owner='browser', control_file=True,
                  control_pub=NS(publish=messages.append))
        def release():
            messages.append(twist())
            node.control_owner = node.control_file = None
        node.release_control = release
        handle = namespace['operator_action']
        with patch.dict(sys.modules, {'geometry_msgs.msg': geom, 'std_msgs.msg': std}):
            self.assertTrue(handle(node, '/control', dict(owner='browser', kind='browser_keyboard',
                                 deadman=True, x=1, y=-1, w=1))['ok'])
            self.assertEqual((messages[-1].linear.x, messages[-1].linear.y, messages[-1].angular.z),
                             (.2, -.2, .35))
            handle(node, '/control', dict(owner='browser', deadman=False, x=1))
            self.assertEqual(messages[-1].linear.x, 0.)
            with self.assertRaises(ValueError):
                handle(node, '/control', dict(owner='browser', x=float('nan')))
            node.clock_wall = time.monotonic() - 1
            handle(node, '/control', dict(owner='browser', deadman=True, x=1))
            self.assertEqual(messages[-1].linear.x, 0.)
            handle(node, '/control', dict(owner='browser', release=True))
            self.assertIsNone(node.control_owner)
            node.autonomy = True
            with self.assertRaises(ValueError):
                handle(node, '/control', dict(owner='browser', x=1))


if __name__ == '__main__':
    unittest.main()
