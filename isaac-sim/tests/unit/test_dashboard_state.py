"""The dashboard bridge's state (simulation/arc_dashboard/dashboard_state.py),
from synthetic messages: poses, headings, plate facings, the estimate's frame
conversion, trails. Pure Python: no ROS, no simulator."""
import math
import os
import sys
import unittest


class CameraDecoding(unittest.TestCase):
    def test_discarded_pov_frames_are_not_deserialized(self):
        import ast
        import threading
        import types
        from unittest.mock import Mock, patch
        path = os.path.join(paths.SIMULATION_DIR, 'arc_dashboard', 'dashboard_bridge.py')
        with open(path) as handle:
            tree = ast.parse(handle.read())
        method = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == 'on_image_raw')
        clock = Mock()
        namespace = {'time': clock}
        exec(compile(ast.Module(body=[method], type_ignores=[]), path, 'exec'), namespace)
        decode = Mock(return_value='decoded')
        bridge = types.SimpleNamespace(lock=threading.Lock(), state=types.SimpleNamespace(camera_frames=0),
                                       camera_requested_until=999,
                                       camera_period=.125, _last_encode=0, on_image=Mock())
        with patch.dict(sys.modules, {'rclpy.serialization': types.SimpleNamespace(deserialize_message=decode),
                                    'sensor_msgs.msg': types.SimpleNamespace(Image=object)}):
            for now in (1.0, 1.03, 1.06, 1.09, 1.13):
                clock.monotonic.return_value = now
                namespace['on_image_raw'](bridge, b'image')
        self.assertEqual(bridge.state.camera_frames, 5)
        self.assertEqual(decode.call_count, 2)
        self.assertEqual(bridge.on_image.call_count, 2)

    def test_shooter_state_starts_ready_not_firing(self):
        self.assertEqual(ds.State().snapshot()['shooting'],
                         {'enabled': False, 'firing': False, 'shots': 0, 'impacts': []})

    def test_confirmed_shot_turns_firing_on_then_watchdog_turns_it_off(self):
        import ast
        import threading
        import types
        from unittest.mock import Mock
        path = os.path.join(paths.SIMULATION_DIR, 'arc_dashboard', 'dashboard_bridge.py')
        with open(path) as handle:
            tree = ast.parse(handle.read())
        methods = [node for node in ast.walk(tree)
                   if isinstance(node, ast.FunctionDef) and node.name in ('on_shot', 'on_sim_time')]
        wall = Mock(return_value=10.0)
        namespace = {'time': types.SimpleNamespace(monotonic=wall)}
        exec(compile(ast.Module(body=methods, type_ignores=[]), path, 'exec'), namespace)
        ros_now = types.SimpleNamespace(nanoseconds=25_000_000_000)
        bridge = types.SimpleNamespace(
            lock=threading.Lock(), state=types.SimpleNamespace(
                shooting={'enabled': True, 'firing': False, 'shots': 0, 'impacts': []}, sim_time=None),
            last_shot_wall=0.0, _last_sim_ns=None, clock_wall=0.0,
            get_clock=Mock(return_value=types.SimpleNamespace(now=Mock(return_value=ros_now))))

        namespace['on_shot'](bridge, types.SimpleNamespace(data='sentry/small_shooter,1'))
        self.assertEqual((bridge.state.shooting['shots'], bridge.state.shooting['firing']), (1, True))
        wall.return_value = 10.79
        namespace['on_sim_time'](bridge)
        self.assertTrue(bridge.state.shooting['firing'])
        wall.return_value = 10.8
        namespace['on_sim_time'](bridge)
        self.assertFalse(bridge.state.shooting['firing'])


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
        self.assertAlmostEqual(s['yaw_rate'], 0.0)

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


class SavedMapFrame(unittest.TestCase):
    """On a saved map the nav stack's odometry starts again at the spawn point. Seen live: the
    dashboard drew the robot 2.3 m from where it was and called every arrival "stopped short"."""

    def test_an_odom_pose_is_moved_by_where_odom_sits_in_the_map(self):
        odom_in_map = (-1.8, -1.5, 0.0, 0.0, 0.0, 0.0, 1.0)             # the spawn point, no turn
        pose = ds.pose_in(odom_in_map, (4.27, 1.21, -0.05, 0.0, 0.0, 0.856, 0.518))
        for got, want in zip(pose, (2.47, -0.29, -0.05, 0.0, 0.0, 0.856, 0.518)):
            self.assertAlmostEqual(got, want, places=6)

    def test_a_turned_spawn_turns_position_and_heading(self):
        half = math.sqrt(0.5)
        odom_in_map = (1.0, 2.0, 0.0, 0.0, 0.0, half, half)             # spawned facing +Y
        pose = ds.pose_in(odom_in_map, (1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0))
        self.assertAlmostEqual(pose[0], 1.0)
        self.assertAlmostEqual(pose[1], 3.0)
        self.assertAlmostEqual(ds.yaw_of_quat(*pose[3:]), math.pi / 2)

    def test_while_mapping_odom_is_the_map_and_nothing_moves(self):
        pose = (0.4, -0.2, 0.0, 0.0, 0.0, 0.1, 0.995)
        self.assertEqual(ds.pose_in((0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0), pose), pose)

    def test_the_bridge_draws_in_the_map_frame_when_the_nav_stack_runs(self):
        with open(os.path.join(paths.SIMULATION_DIR, 'arc_dashboard', 'dashboard_bridge.py'), encoding='utf-8') as handle:
            bridge = handle.read()
        self.assertIn("self.world = 'map' if autonomy else 'odom'", bridge)
        self.assertIn("self.tf.lookup_transform('map', 'odom', Time())", bridge)
        self.assertIn('pose = pose_in(self.odom_in_world, pose)', bridge)
        # Until the simulated Odin has localized there is no position, not one in the wrong frame.
        self.assertIn('if self.odom_in_world is None:\n                return', bridge)
        self.assertNotIn("'odom', 'pitch_link'", bridge)                 # the gimbal and camera follow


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


class RefereeInputs(unittest.TestCase):
    def test_autonomy_dashboard_never_writes_placeholder_match_state(self):
        import json
        from unittest.mock import Mock, patch
        from arc_sim import launcher
        ui = launcher.Launcher.__new__(launcher.Launcher)
        ui._match_run = Mock(return_value={'dir': '/unused'})
        ui.match_status = Mock(return_value={'referee_ros': True, 'robots': [{'id': 'red_sentry'}]})
        ui._bridge = Mock(return_value=((200, json.dumps({'ok': True}).encode(), 'application/json'), None))
        with patch.object(launcher.match, 'set_value') as placeholder, patch.object(launcher.runsummary, 'add_bookmark'):
            ui.match_action({'action': 'set', 'robot': 'red_sentry', 'field': 'hp', 'value': '20'})
            placeholder.assert_not_called()
            self.assertEqual(ui._bridge.call_args.args, ('/referee',))
            with self.assertRaises(launcher.ActionError):
                ui.match_action({'action': 'set', 'robot': 'opponent', 'field': 'hp', 'value': '20'})
            ui._bridge.return_value = ((409, b'{"error":"source stale"}', 'application/json'), None)
            with self.assertRaisesRegex(launcher.ActionError, 'source stale'):
                ui.match_action({'action': 'start'})

    def test_commands_use_production_source_without_optimistic_state(self):
        import ast
        import threading
        import time
        import types
        from pathlib import Path
        source = Path(paths.SIMULATION_DIR) / 'arc_dashboard/dashboard_bridge.py'
        tree = ast.parse(source.read_text())
        methods = [n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef)
                   and n.name in ('on_referee', 'referee_status', 'referee_action')]
        # The bridge reads the HP scale from sentry_sim/health.py; so does this test.
        from arc_sim.sources import sentry_health
        self.assertIn('from sentry_sim.health import SENTRY_MAX_HP', source.read_text())
        namespace = {'time': time, 'SENTRY_MAX_HP': sentry_health.MAX_HP}
        exec(compile(ast.Module(body=methods, type_ignores=[]), str(source), 'exec'), namespace)
        ns = types.SimpleNamespace
        sent_game, sent_robot = [], []
        sources = [ns(node_name='fake_referee', node_namespace='/')]
        node = ns(lock=threading.Lock(), autonomy=True, referee_enabled=True,
                  clock_wall=time.monotonic(),
                  referee_messages={}, referee_pending=None, referee_ammo=0, behavior=None,
                  get_publishers_info_by_topic=lambda topic: sources,
                  referee_game_pub=ns(publish=sent_game.append),
                  referee_robot_pub=ns(publish=sent_robot.append))
        for name in ('on_referee', 'referee_status', 'referee_action'):
            setattr(node, name, types.MethodType(namespace[name], node))
        self.assertFalse(node.referee_status()['available'])
        node.on_referee('/game_status', ns(game_progress=0, stage_remain_time=120))
        node.on_referee('/robot_status', ns(robot_id=7, current_hp=400, shooter_heat=20,
                                           team_color=False, is_attacked=False))
        self.assertTrue(node.referee_status()['available'])
        node.referee_action({'action': 'set', 'field': 'hp', 'value': '10'})
        self.assertEqual(node.referee_status()['robot']['current_hp'], 400)
        self.assertEqual(sent_robot[-1].current_hp, 10)
        self.assertEqual(sent_robot[-1].shooter_heat, 20)
        with self.assertRaises(ValueError):
            node.referee_action({'action': 'set', 'field': 'heat', 'value': '50'})
        node.on_referee('/robot_status', sent_robot[-1])
        self.assertEqual(node.referee_status()['robot']['current_hp'], 10)
        for field, value in [('unknown', '1'), ('heat', '-1'), ('hp', '401'), ('hp', '1000'), ('hp', True), ('hp', '2.5')]:
            with self.assertRaises(ValueError) as caught:
                node.referee_action({'action': 'set', 'field': field, 'value': value})
            if field == 'hp' and value in ('401', '1000'):
                self.assertEqual(str(caught.exception), 'HP must be a whole number from 0 to 400')
        node.referee_action({'action': 'set', 'field': 'hp', 'value': 400})
        self.assertEqual(sent_robot[-1].current_hp, 400)
        node.on_referee('/robot_status', sent_robot[-1])
        node.referee_action({'action': 'set', 'field': 'heat', 'value': 350})
        self.assertEqual(sent_robot[-1].shooter_heat, 350)
        node.on_referee('/robot_status', sent_robot[-1])
        node.referee_action({'action': 'start'})
        self.assertEqual(sent_game[-1].game_progress, 4)
        self.assertEqual(sent_game[-1].stage_remain_time, 120)
        node.on_referee('/game_status', sent_game[-1])
        node.referee_action({'action': 'end'})
        self.assertEqual(sent_game[-1].game_progress, 5)
        node.on_referee('/game_status', sent_game[-1])
        sources.append(sources[0])
        self.assertFalse(node.referee_status()['available'])
        with self.assertRaises(ValueError):
            node.referee_action({'action': 'reset'})
        sources.pop()
        node.clock_wall -= 2
        self.assertFalse(node.referee_status()['available'])


if __name__ == '__main__':
    unittest.main()
