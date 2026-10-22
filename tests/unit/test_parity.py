"""The parity matrix (contract/parity.yaml) and the report logic (arc_sim/parity.py):
complete rows, honest verdicts, live checks that can confirm or fail a row but
never upgrade it."""
import ast
import os
import re
import unittest

from arc_sim import parity, paths, scenario
from arc_sim.backends import gazebo

STATUSES = {'MATCHED', 'PARTIAL', 'WRONG', 'MISSING', 'SIM_ONLY'}
REQUIRED = ('/cmd_vel', '/joint_states', '/odin1/cloud_raw', '/odin1/imu', '/robot/odometry',
            '/clock', 'camera', 'aim_solution', 'gimbal/attitude', '/tf', '/game_status',
            '/mission/state')


def load(name):
    path = os.path.join(paths.SCENARIOS_DIR, name + '.yaml')
    if not os.path.exists(path):
        path = os.path.join(paths.PLANNED_DIR, name + '.yaml')
    return scenario.load(path)


class Matrix(unittest.TestCase):
    def setUp(self):
        self.rows = parity.load()['interfaces']

    def test_every_row_is_complete(self):
        ids = [r['id'] for r in self.rows]
        self.assertEqual(len(ids), len(set(ids)))
        for row in self.rows:
            with self.subTest(row['id']):
                for key in ('name', 'group', 'interface', 'real', 'sim', 'evidence'):
                    self.assertTrue(row.get(key), key)
                statuses = row['status_by_mode'].values() if 'status_by_mode' in row else [row['status']]
                self.assertLessEqual(set(statuses), STATUSES)
                if any(s != 'MATCHED' and s != 'SIM_ONLY' for s in statuses):
                    self.assertTrue(row.get('differences') or row['id'] in ('odin_odometry', 'map_odom', 'mission', 'detector', 'referee'),
                                    'a non-matching row must say how it differs')

    def test_the_audit_covers_the_required_interfaces(self):
        text = ' '.join(r['interface'] for r in self.rows)
        for name in REQUIRED:
            self.assertIn(name, text)

    def test_blocked_components_are_not_reported_better_than_they_are(self):
        by_id = {r['id']: r for r in self.rows}
        for row_id in ('detector', 'nav2', 'odin_odometry', 'camera'):
            self.assertEqual(by_id[row_id]['status'], 'MISSING')
        self.assertEqual(by_id['robot_odometry']['status'], 'WRONG')
        self.assertEqual(by_id['tf']['status'], 'WRONG')
        self.assertEqual(by_id['chassis_command']['status_by_mode'],
                         {'direct': 'WRONG', 'mcu': 'PARTIAL'})


class Verdicts(unittest.TestCase):
    def test_live_checks_confirm_or_fail_but_never_upgrade(self):
        ok, bad = {'pass': True}, {'pass': False}
        self.assertEqual(parity.verdict('MATCHED', ok), 'PASS')
        self.assertEqual(parity.verdict('MATCHED', None), 'MATCHED')
        self.assertEqual(parity.verdict('PARTIAL', ok), 'PARTIAL')
        self.assertEqual(parity.verdict('MISSING', ok), 'MISSING')
        self.assertEqual(parity.verdict('WRONG', ok), 'WRONG')
        self.assertEqual(parity.verdict('PARTIAL', bad), 'FAIL')

    def test_chassis_mode_selects_the_row_status(self):
        smoke, direct = load('hardware_parity_smoke'), load('opponent_spin')
        row = next(r for r in parity.load()['interfaces'] if r['id'] == 'chassis_command')
        self.assertEqual(parity.static_status(row, smoke), 'PARTIAL')
        self.assertEqual(parity.static_status(row, direct), 'WRONG')

    def test_report_from_live_results(self):
        live = parity.parse_live('noise\nPARITY_JSON {"sensors": {"pass": true, "checks": '
                                 '{"lidar": {"pass": true}, "imu": {"pass": false}}}}\n'
                                 'PARITY_JSON {"gimbal": {"pass": true, "checks": {"commands": {"pass": true}}}}')
        data = parity.report(load('hardware_parity_smoke'), live, {'pass': True}, 'R')
        verdicts = {r['id']: r['verdict'] for r in data['rows']}
        self.assertEqual(verdicts['lidar'], 'PARTIAL')          # passes, but rates differ
        self.assertEqual(verdicts['imu'], 'FAIL')
        self.assertEqual(verdicts['aim_solution'], 'PASS')
        self.assertEqual(verdicts['gimbal_attitude'], 'PARTIAL')
        self.assertEqual(verdicts['detector'], 'MISSING')
        self.assertEqual(verdicts['truth_isolation'], 'PASS')
        self.assertEqual(data['modes']['chassis'], 'mcu')
        text = parity.render_text(data)
        self.assertRegex(text, r'Production detector\s+MISSING')
        self.assertRegex(text, r'Odin1 LiDAR\s+PARTIAL\s+\(live checks pass\)')

    def test_live_commands_follow_the_scenario(self):
        names = [n for n, _ in parity.live_commands(load('sentry_solo'), gazebo)]
        self.assertEqual(names, ['sensors'])
        smoke = dict(parity.live_commands(load('hardware_parity_smoke'), gazebo, drive=True))
        self.assertIn('--camera', smoke['sensors'])
        self.assertIn('--mode mcu --max-linear 0.2 --max-angular 0.35 --timeout 0.25',
                      smoke['chassis_response'])
        direct = dict(parity.live_commands(load('opponent_spin'), gazebo, drive=True))
        self.assertIn('--mode direct --max-linear 3.0 --max-angular 6.0 --timeout 0.5',
                      direct['chassis_response'])
        self.assertNotIn('chassis_response', dict(parity.live_commands(load('opponent_spin'), gazebo)))


class HardwareLayer(unittest.TestCase):
    def test_defaults_launch_exactly_as_before(self):
        for name in ('opponent_spin', 'sentry_solo'):
            loaded = load(name)
            self.assertEqual(gazebo.hardware_launch_args(loaded), [])
            self.assertEqual(gazebo.services(loaded, 'R'), {'early': [], 'late': []})

    def test_mcu_mode_runs_the_production_adapter_unchanged(self):
        loaded = load('hardware_parity_smoke')
        self.assertEqual(gazebo.hardware_launch_args(loaded), ['chassis_cmd_topic:=/arc/vmcu/cmd_vel'])
        late = dict(gazebo.services(loaded, 'R')['late'])
        self.assertEqual(list(late), ['virtual MCU', 'production MCU adapter'])
        adapter = late['production MCU adapter']
        self.assertIn('/deps/controls_odin1_nav/ros_ws/src/ultraviolet_odin1_nav/scripts/$a.py', adapter)
        self.assertIn('-p device:=/tmp/arc_mcu_radar -p safety_cloud_topic:=/odin1/cloud_raw', adapter)
        self.assertIn('--wire-signs=1,-1,1 --echo-signs=-1,-1,1 --angular-scale 15000',
                      late['virtual MCU'])
        self.assertIn('mcu_velocity_adapter', gazebo.production_nodes(loaded))

    def test_faults_relocate_only_their_channels(self):
        lidar = load('lidar_dropout')
        self.assertEqual(gazebo.hardware_launch_args(lidar), ['raw_sensor_topics:=/odin1/cloud_raw'])
        early = gazebo.services(lidar, 'R')['early']
        self.assertEqual([n for n, _ in early], ['fault relay'])
        self.assertIn('"lidar":{"dropout":0.3,"latency_s":0.05}', early[0][1])
        self.assertEqual(gazebo.hardware_launch_args(load('gimbal_delay')),
                         ['aim_command_topic:=/arc/faults/aim_solution'])

    def test_service_scripts_never_match_their_own_patterns(self):
        for name in ('hardware_parity_smoke', 'lidar_dropout'):
            for stage in gazebo.services(load(name), 'R').values():
                for _, shell in stage:
                    for pattern in ('[f]ault_relay[.]py', '[v]irtual_mcu[.]py',
                                    '[m]cu_velocity_adapter[.]py'):
                        self.assertIsNone(re.search(pattern, shell), (name, pattern))

    def test_every_planned_scenario_is_listed_here(self):
        self.assertEqual(sorted(f[:-5] for f in os.listdir(paths.PLANNED_DIR) if f.endswith('.yaml')),
                         sorted(['real_detector_spin', 'real_detector_strafe', 'gamepad_practice']))

    def test_planned_scenarios_are_refused_with_their_blocker(self):
        for name, words in (('real_detector_spin', 'CV-1'),
                            ('real_detector_strafe', 'CV-1'),
                            ('gamepad_practice', 'joy')):
            with self.subTest(name):
                errors = gazebo.capability_errors(load(name))
                self.assertTrue(any(words in e for e in errors), errors)


class CaptureTiming(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # Execute the actual time-selection function without importing ROS or
        # NumPy. Pose payloads are opaque here; no production algorithm is mocked.
        source = os.path.join(paths.SIMULATION_DIR, 'sentry_autoaim_sim', 'scripts',
                              'gt_armor_detector.py')
        with open(source, encoding='utf-8') as handle:
            node = next(n for n in ast.parse(handle.read()).body
                        if isinstance(n, ast.FunctionDef) and n.name == 'capture_snapshot')
        scope = {}
        exec(compile(ast.Module(body=[node], type_ignores=[]), source, 'exec'), scope)
        cls.snapshot = staticmethod(scope['capture_snapshot'])

    def test_camera_and_every_plate_use_the_same_source_time(self):
        histories = [{950: 'a950', 960: 'a960', 970: 'a970'},
                     {950: 'b950', 960: 'b960'}]
        self.assertEqual(self.snapshot(histories, 965, 940), (960, ['a960', 'b960']))
        self.assertEqual(self.snapshot(histories, 955, 940), (950, ['a950', 'b950']))

    def test_missing_stale_or_uncovered_samples_do_not_become_new_frames(self):
        for histories, camera, after in [([], 1000, 0), ([{}], 1000, 0),
                                        ([{960: 'a'}, {970: 'b'}], 1000, 0),
                                        ([{960: 'a'}], 950, 0),
                                        ([{960: 'a'}], 1000, 960)]:
            self.assertIsNone(self.snapshot(histories, camera, after))


if __name__ == '__main__':
    unittest.main()
