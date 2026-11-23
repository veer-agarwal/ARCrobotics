"""The contract: internal consistency, and no drift from its sources.

The drift tests read the simulator packages in simulation/ (ArcSim's own) and
the production files at their pinned commits in deps/. When either renames a
topic, changes a type or a rate, these fail and name it.
"""
import ast
import os
import re
import unittest

import yaml

from arc_sim import contract, paths, scenario

from ._deps import needs

CONTROLS = 'controls_odin1_nav'
ARC = 'arc'
SIM = ('simulation', 'sentry_sim')
AUTOAIM = ('simulation', 'sentry_autoaim_sim')


def _read(dep, *parts):
    path = os.path.join(paths.REPO_ROOT, *parts) if dep == ARC else paths.dep_file(dep, *parts)
    with open(path, encoding='utf-8') as handle:
        return handle.read()


def _bridge(*parts):
    entries = yaml.safe_load(_read(ARC, *parts))
    return {('/' + e['ros_topic_name'].lstrip('/')): e for e in entries}


def _text(path):
    with open(path, encoding='utf-8', errors='replace') as handle:
        return handle.read()


def _assigned(source, name):
    for node in ast.walk(ast.parse(source)):
        if isinstance(node, ast.Assign) and any(
                isinstance(t, ast.Name) and t.id == name for t in node.targets):
            return ast.literal_eval(node.value)
    raise AssertionError(f'{name} not found')


class Internal(unittest.TestCase):
    def setUp(self):
        self.data = contract.load()

    def test_roles_and_scopes(self):
        for t in self.data['topics']:
            self.assertIn(t['role'], contract.ROLES, t['name'])
            self.assertIn(t['scope'], contract.SCOPES, t['name'])

    def test_no_duplicate_topics(self):
        names = [t['name'] for t in self.data['topics']]
        self.assertEqual(len(names), len(set(names)))

    def test_backend_private_names_are_not_contract_topics(self):
        names = {t['name'] for t in self.data['topics']}
        for p in self.data['backend_private']:
            self.assertNotIn(p['name'], names)

    def test_commands_are_the_hardware_boundary(self):
        commands = {t['name'] for t in self.data['topics'] if t['role'] == 'command'}
        self.assertEqual(commands, {'/cmd_vel', 'aim_solution'})

    def test_name_resolution(self):
        self.assertEqual(contract.resolve('/cmd_vel', 'robot'), '/cmd_vel')
        self.assertEqual(contract.resolve('/cmd_vel', 'robot', 'red_sentry'),
                         '/red_sentry/cmd_vel')
        self.assertEqual(contract.resolve('aim_solution', 'robot', 'blue_sentry'),
                         '/blue_sentry/aim_solution')
        self.assertEqual(contract.resolve('/clock', 'global', 'red_sentry'), '/clock')
        self.assertEqual(contract.tf_frame('lidar', 'red_sentry'), 'red_sentry/lidar')
        self.assertEqual(contract.tf_frame('map', 'red_sentry'), 'map')
        self.assertEqual(contract.tf_frame('lidar'), 'lidar')

    def test_smoke_edges_are_in_the_frame_tree(self):
        tree = {(e['parent'], e['child']) for e in self.data['frames']}
        for edge in self.data['smoke_tf_edges']:
            self.assertIn(tuple(edge), tree)

    def test_every_arc_source_and_tool_exists(self):
        specs = [t['source'] for t in self.data['topics']] + [c['tool'] for c in self.data['checks']]
        for spec in specs:
            if spec.startswith('arc:'):
                with self.subTest(spec):
                    self.assertTrue(os.path.isfile(contract.source_path(spec)), spec)

    def test_simulator_sources_are_arcsim_not_controls(self):
        for t in self.data['topics']:
            self.assertNotIn('ros_ws/src/sentry_', t['source'], t['name'])

    def test_aim_gimbal_variant_is_consistent(self):
        variant = self.data['variants']['aim_gimbal']
        self.assertEqual(variant['joint_names_added'], ['yaw_joint'])
        tree = {(e['parent'], e['child']) for e in self.data['frames']}
        for edge in variant['frames_replaced']:
            self.assertIn((edge['parent'], edge['child']), tree)

    def test_contract_doc_is_generated_from_the_yaml(self):
        with open(contract.CONTRACT_MD, encoding='utf-8') as handle:
            self.assertEqual(handle.read(), contract.render_markdown(),
                             'run ./arc contract doc')


class AgainstSimulation(unittest.TestCase):
    """ArcSim's own simulator packages."""
    def setUp(self):
        self.data = contract.load()
        self.by_name = {t['name']: t for t in self.data['topics']}

    def _sourced(self, suffix):
        return [t for t in self.data['topics'] if t['source'].endswith(suffix)]

    def test_gazebo_bridge_topics_and_types(self):
        bridge = _bridge(*SIM, 'config', 'gazebo_bridge.yaml')
        for t in self._sourced('sentry_sim/config/gazebo_bridge.yaml'):
            with self.subTest(t['name']):
                self.assertIn(t['name'], bridge)
                self.assertEqual(bridge[t['name']]['ros_type_name'], t['type'])

    def test_odin1_cloud_relay_publishes_the_cloud(self):
        cloud = self.by_name['/odin1/cloud_raw']
        self.assertTrue(cloud['source'].endswith('sentry_sim/scripts/odin1_cloud_relay.py'))
        relay = _read(ARC, *SIM, 'scripts', 'odin1_cloud_relay.py')
        self.assertIn("'output_topic', '/odin1/cloud_raw'", relay)
        self.assertIn('PointCloud2', relay)
        self.assertEqual(cloud['type'], 'sensor_msgs/msg/PointCloud2')

    def test_every_bridged_topic_is_classified(self):
        private = '\n'.join(p['name'] for p in self.data['backend_private'])
        for name in _bridge(*SIM, 'config', 'gazebo_bridge.yaml'):
            if name not in self.by_name:
                stem = re.sub(r'/(fl|fr|rl|rr)/', '/{fl,fr,rl,rr}/', name)
                self.assertIn(stem, private, f'{name} is neither contract nor backend-private')

    def test_autoaim_bridges(self):
        base = AUTOAIM + ('config',)
        bridge = dict(_bridge(*base, 'camera_bridge.yaml'), **_bridge(*base, 'autoaim_bridge.yaml'))
        for t in (self._sourced('camera_bridge.yaml') + self._sourced('autoaim_bridge.yaml')):
            with self.subTest(t['name']):
                self.assertEqual(bridge[t['name']]['ros_type_name'], t['type'])

    def test_smoke_check_rates_and_tf_edges(self):
        source = _read(ARC, *SIM, 'scripts', 'smoke_check.py')
        self.assertEqual(_assigned(source, 'DEFAULT_RATES'),
                         {k: float(v) for k, v in self.data['smoke_rates'].items()})
        self.assertEqual([list(e) for e in _assigned(source, 'DEFAULT_TF_EDGES')],
                         self.data['smoke_tf_edges'])

    def test_aim_gimbal_tf_edges_match_the_variant(self):
        source = _read(ARC, *SIM, 'scripts', 'smoke_check.py')
        aim = {tuple(e) for e in _assigned(source, 'AIM_GIMBAL_TF_EDGES')}
        variant = self.data['variants']['aim_gimbal']
        for edge in variant['frames_added']:
            self.assertIn((edge['parent'], edge['child']), aim)
        for edge in variant['frames_replaced']:
            self.assertNotIn((edge['parent'], edge['child']), aim)

    def test_virtual_mcu_listens_on_cmd_vel(self):
        source = _read(ARC, *SIM, 'scripts', 'swerve_controller.py')
        self.assertIn("create_subscription(Twist, '/cmd_vel'", source)

    def test_opponent_plate_topics(self):
        bridge = _bridge(*AUTOAIM, 'config', 'robot_bridge.yaml')
        topic = next(t for t in self.data['topics'] if t['name'] == '/aim_target/plate_<i>/pose')
        for i in range(4):
            name = f'/aim_target/plate_{i}/pose'
            self.assertEqual(bridge[name]['ros_type_name'], topic['type'])
        from arc_sim.backends import gazebo
        self.assertEqual(gazebo.PLATE_TOPICS, [f'/aim_target/plate_{i}/pose' for i in range(4)])

    def test_ideal_detector_and_validation_topics(self):
        detector = _read(ARC, *AUTOAIM, 'scripts', 'gt_armor_detector.py')
        self.assertIn("create_publisher(Armors, 'detector/armors'", detector)
        self.assertIn("'/aim/plate_visible'", detector)
        metrics = _read(ARC, *AUTOAIM, 'scripts', 'aim_metrics.py')
        self.assertIn("create_publisher(Vector3Stamped, '/aim/error'", metrics)
        self.assertIn("create_publisher(Bool, '/aim/hit'", metrics)
        truth_eval = _read(ARC, *AUTOAIM, 'scripts', 'aim_truth_eval.py')
        self.assertIn("'/aim/truth_error'", truth_eval)
        emulator = _read(ARC, *AUTOAIM, 'scripts', 'typec_gimbal_emulator.py')
        self.assertIn("'/aim/commanded'", emulator)
        driver = _read(ARC, *AUTOAIM, 'scripts', 'aim_target_driver.py')
        self.assertEqual(_assigned(driver, 'WORLD_KEYBOARD_TOPIC'), '/aim_target/cmd_vel_world')
        self.assertEqual(_assigned(driver, 'KEYBOARD_TOPIC'), '/aim_target/cmd_vel')
        params = _read(ARC, *AUTOAIM, 'sentry_autoaim_sim', 'params.py')
        self.assertEqual(_assigned(params, 'T0_TOPIC'), '/aim_target/t0')

    def test_truth_topic(self):
        truth = _read(ARC, *AUTOAIM, 'sentry_autoaim_sim', 'truth.py')
        self.assertEqual(_assigned(truth, 'PANEL_TRUTH_TOPIC'), '/sim/armor_truth')

    def test_gimbal_emulator_contract(self):
        emulator = _read(ARC, *AUTOAIM, 'scripts', 'typec_gimbal_emulator.py')
        self.assertIn("'attitude_rate': 100.0", emulator)
        self.assertIn("'gimbal_inertial'", emulator)

    def _urdf(self):
        return _read(ARC, *SIM, 'urdf', 'sentry.urdf.xacro')

    def test_aim_gimbal_adds_yaw_joint(self):
        urdf = self._urdf()
        self.assertIn('<joint name="yaw_joint"', urdf)
        self.assertIn('gimbal_yaw_link', urdf)

    def test_controller_topics(self):
        controller = _read(ARC, *AUTOAIM, 'scripts', 'autoaim_control.py')
        self.assertEqual(_assigned(controller, 'SENTRY_TOPIC'), '/cmd_vel')
        self.assertEqual(_assigned(controller, 'TARGET_TOPIC'), '/aim_target/cmd_vel_world')


@needs(CONTROLS)
class AgainstControls(unittest.TestCase):
    """Production code that stays in controls_odin1_nav, at its pin."""
    def setUp(self):
        self.data = contract.load()
        self.by_name = {t['name']: t for t in self.data['topics']}

    def test_referee_and_mission_topics(self):
        referee = _read(CONTROLS, 'ros_ws', 'src', 'ultraviolet_referee_sim',
                        'ultraviolet_referee_sim', 'fake_referee.py')
        for const, name in (('GAME_STATUS_TOPIC', '/game_status'),
                            ('ROBOT_STATUS_TOPIC', '/robot_status'),
                            ('ALL_ROBOT_HP_TOPIC', '/all_robot_hp'),
                            ('GAME_STATUS_COMMAND_TOPIC', '/referee_sim/set_game_status'),
                            ('ROBOT_STATUS_COMMAND_TOPIC', '/referee_sim/set_robot_status')):
            self.assertEqual(_assigned(referee, const), name)
            self.assertIn(name, self.by_name)
        mission = _read(CONTROLS, 'ros_ws', 'src', 'ultraviolet_mission_manager',
                        'ultraviolet_mission_manager', 'mission_manager.py')
        self.assertEqual(_assigned(mission, 'MISSION_STATE_TOPIC'), '/mission/state')

    def test_nav_consumes_the_contract_odometry(self):
        nav = os.path.join(paths.dep(CONTROLS), 'ros_ws', 'src', 'ultraviolet_odin1_nav', 'config')
        text = ''.join(_text(os.path.join(nav, f)) for f in os.listdir(nav)
                       if f.endswith('.yaml'))
        self.assertIn('odom_topic: /robot/odometry', text)

    def test_odin1_mount_calibration_source_exists(self):
        """sentry_sim's test_odin1_mount.py compares the model with this production file."""
        profile = _read(CONTROLS, 'config', 'deployments', 'shanghai_sentry.yaml')
        self.assertIn('body_to_imu', profile)


class ModelFacts(unittest.TestCase):
    """The robot description in simulation/sentry_sim."""
    def _urdf(self):
        return _read(ARC, *SIM, 'urdf', 'sentry.urdf.xacro')

    def test_joint_names_match_the_robot_description(self):
        urdf = self._urdf()
        names = contract.load()['joint_names']
        modules = re.findall(r'<xacro:swerve_module name="(\w+)"', urdf)
        self.assertEqual(sorted(modules), ['fl', 'fr', 'rl', 'rr'])
        self.assertIn('<joint name="${name}_steer_joint" type="continuous">', urdf)
        self.assertIn('<joint name="${name}_wheel_joint" type="continuous">', urdf)
        self.assertIn('<joint name="pitch_joint" type="revolute">', urdf)
        expected = [f'{m}_steer_joint' for m in modules] + \
                   [f'{m}_wheel_joint' for m in modules] + ['pitch_joint']
        self.assertEqual(sorted(names), sorted(expected))
        # No turret yaw unless aim_gimbal: the base-to-turret joint is fixed.
        self.assertIn('<joint name="base_footprint_to_turret" type="fixed">', urdf)

    def test_operator_camera_intrinsics_follow_the_robot_description(self):
        import math
        urdf = self._urdf()
        arg = lambda name: float(re.search(r'<xacro:arg name="%s" default="([^"]+)"' % name,
                                           urdf).group(1))
        cam = contract.load()['operator_camera']
        self.assertEqual((cam['width'], cam['height'], cam['hfov_rad']),
                         (arg('camera_width'), arg('camera_height'), arg('camera_hfov')))
        self.assertAlmostEqual(cam['fx'], cam['width'] / 2 / math.tan(cam['hfov_rad'] / 2),
                               places=1)
        self.assertEqual((cam['cx'], cam['cy']), (cam['width'] / 2, cam['height'] / 2))

    def test_odometry_has_no_offset_so_odom_is_the_world_frame(self):
        block = re.search(r'OdometryPublisher">(.*?)</plugin>', self._urdf(), re.S).group(1)
        self.assertNotIn('offset', block)
        self.assertIn('<robot_base_frame>base_footprint</robot_base_frame>', block)

    def test_imu_to_lidar_is_the_vendor_default(self):
        # Odin1 firmware 0.13.1 nominal extrinsic; the contract notes say so.
        odin = _read(ARC, *SIM, 'urdf', 'odin1.urdf.xacro')
        self.assertIn("lidar_xyz:='-0.02810 0.02410 0.03456'", odin)
        self.assertIn("lidar_rpy:='0.01653 0.00414 0.00951'", odin)
        cloud = {t['name']: t for t in contract.load()['topics']}['/odin1/cloud_raw']
        self.assertIn('vendor default', cloud['notes'])

    def test_drivetrains_listed_are_the_ones_the_model_has(self):
        drives = contract.load()['drivetrains']
        urdf = self._urdf()
        for name in drives['supported'] + list(drives['not_portable']):
            self.assertIn(f"drive == '{name}'", urdf)

    def test_named_spawns_match_the_launch_file(self):
        launch = _read(ARC, *SIM, 'launch', 'sim.launch.py')
        tree = ast.parse(launch)
        poses = None
        for node in ast.walk(tree):
            if isinstance(node, ast.Assign) and any(
                    isinstance(t, ast.Name) and t.id == 'START_POSES' for t in node.targets):
                poses = {k.value: v for k, v in zip(node.value.keys, node.value.values)}
        spawns = scenario.worlds()['arc_2026_3v3']['spawns']
        self.assertEqual(ast.unparse(poses['red']), '(-5.25, 0.0, 0.0)')
        self.assertEqual(ast.unparse(poses['blue']), '(5.25, 0.0, math.pi)')
        self.assertEqual((spawns['red_start']['x'], spawns['red_start']['yaw']), (-5.25, 0.0))
        self.assertAlmostEqual(spawns['blue_start']['yaw'], 3.141592653589793)


@needs('CV_Detection')
class AgainstCV(unittest.TestCase):
    def _cpp(self):
        src = os.path.join(paths.dep('CV_Detection'), 'yolo_cpp', 'src')
        return {f: _text(os.path.join(src, f)) for f in os.listdir(src) if f.endswith('.cpp')}

    def test_aim_command_and_attitude_names(self):
        sources = self._cpp()
        for msg, name in (('AimSolution', 'aim_solution'), ('GimbalAttitude', 'gimbal/attitude')):
            pattern = re.compile(r'create_publisher<cv_auto_aim_interfaces::msg::%s>\(\s*"%s"'
                                 % (msg, re.escape(name)))
            self.assertTrue(any(pattern.search(text) for text in sources.values()),
                            f'no publisher of {msg} on {name} in CV_Detection')

    def test_contract_message_types_exist(self):
        msgs = os.listdir(os.path.join(paths.dep('CV_Detection'), 'cv_auto_aim_interfaces', 'msg'))
        for t in contract.load()['topics']:
            if t['type'].startswith('cv_auto_aim_interfaces/'):
                self.assertIn(t['type'].split('/')[-1] + '.msg', msgs)


if __name__ == '__main__':
    unittest.main()
