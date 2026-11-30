"""Scenario -> launch translation, Docker argv, gates and checks for the Gazebo backend."""
import os
import shlex
import subprocess
import sys
import tempfile
import unittest

import yaml

from arc_sim import paths, scenario
from arc_sim.backends import gazebo

SOLO = os.path.join(paths.SCENARIOS_DIR, 'sentry_solo.yaml')
VS = os.path.join(paths.SCENARIOS_DIR, 'sentry_vs_opponent.yaml')
VS_HEADLESS = os.path.join(paths.SCENARIOS_DIR, 'check_opponent_spin.yaml')
DOCK = ['docker']
# Some tests run the container's shell snippets on the host: GNU timeout, wc, etc.
GNU_USERLAND = sys.platform.startswith('linux')


def _variant(base=SOLO, robot=0, **changes):
    with open(base, encoding='utf-8') as handle:
        data = yaml.safe_load(handle)
    target_robot = data['robots'][robot]
    for key, value in changes.items():
        if key in ('sensors', 'stack', 'motion', 'perception'):
            target_robot.setdefault(key, {}).update(value)
        elif key in ('spawn', 'control', 'gimbal'):
            target_robot[key] = value
        else:
            data[key] = value
    handle = tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False)
    yaml.safe_dump(data, handle)
    handle.close()
    try:
        return scenario.load(handle.name)
    finally:
        os.unlink(handle.name)


class Capabilities(unittest.TestCase):
    def test_shipped_scenarios_run(self):
        for name in sorted(f for f in os.listdir(paths.SCENARIOS_DIR)
                           if f.endswith('.yaml') and f != 'worlds.yaml'):
            with self.subTest(name):
                self.assertEqual(gazebo.capability_errors(
                    scenario.load(os.path.join(paths.SCENARIOS_DIR, name))), [])

    def test_refuses_what_it_cannot_do_yet(self):
        cases = {
            'mode': ({'mode': 'battle'}, 'not implemented'),
            'aim camera': ({'sensors': {'aim_camera': True}}, 'aim_camera'),
            'half an Odin1': ({'sensors': {'imu': False}}, 'one device'),
            'nav': ({'stack': {'nav': True}}, 'stack.nav'),
            'real detector': ({'stack': {'detector': 'real'}}, 'ROS image'),
            'auto-aim without a target': ({'stack': {'autoaim': True}, 'gimbal': 'tracking'},
                                          'needs a target'),
            'tracking gimbal alone': ({'gimbal': 'tracking'}, 'nothing would command'),
            'aim layout without auto-aim': ({'spawn': 'red_aim_layout'}, 'auto-aim layout'),
        }
        for label, (change, words) in cases.items():
            with self.subTest(label):
                errors = gazebo.capability_errors(_variant(**change))
                self.assertTrue(any(words in e for e in errors), errors)

    def test_combined_refusals(self):
        fixed = _variant(VS, gimbal='fixed')
        self.assertTrue(any('gimbal: tracking' in e for e in gazebo.capability_errors(fixed)))
        turned = _variant(VS, robot=1, spawn={'x': 0.5, 'y': 0.0, 'yaw': 1.0})
        self.assertTrue(any('yaw must be 0' in e for e in gazebo.capability_errors(turned)))
        other_side = _variant(VS, spawn='blue_aim_layout')
        self.assertTrue(any("other team" in e for e in gazebo.capability_errors(other_side)))


class SoloLaunch(unittest.TestCase):
    def test_behavior_mode_enables_existing_launch_integration(self):
        selected = scenario.load(os.path.join(paths.SCENARIOS_DIR, 'jetson_autonomy.yaml'), 'full')
        package, launch_file, args = gazebo.launch(selected)
        self.assertEqual((package, launch_file), ('sentry_sim', 'sim.launch.py'))
        self.assertIn('autonomy:=true', args)
        self.assertIn('behavior:=true', args)
        self.assertIn('referee_sim:=true', args)
        self.assertIn('aim_gimbal:=true', args)

    def test_ros_clock_rate_is_opt_in(self):
        from unittest.mock import patch
        battle = scenario.load(VS, 'full')
        with patch.dict(os.environ, {}, clear=False):
            os.environ.pop('ARC_ROS_CLOCK_HZ', None)
            self.assertFalse(any(a.startswith('ros_clock_hz') for a in gazebo.launch(battle)[2]))
        with patch.dict(os.environ, {'ARC_ROS_CLOCK_HZ': '200'}):
            self.assertIn('ros_clock_hz:=200', gazebo.launch(battle)[2])
            self.assertIn('ros_clock_hz:=200', gazebo.launch(scenario.load(SOLO))[2])
        with patch.dict(os.environ, {'ARC_ROS_CLOCK_HZ': 'fast'}):
            with self.assertRaises(ValueError):
                gazebo.launch(battle)

    def test_default_scenario_is_a_plain_red_start(self):
        package, launch_file, args = gazebo.launch(scenario.load(SOLO))
        self.assertEqual((package, launch_file), ('sentry_sim', 'sim.launch.py'))
        self.assertEqual(args[:2], ['world:=arc_arena', 'start:=red'])
        # Visual by default: Gazebo headless, windows on demand (no longer a scenario setting).
        self.assertIn('headless:=true', args)
        self.assertIn('enable_lidar:=true', args)
        # 1.0 is the world's own value; passing it would add a set_physics call.
        self.assertFalse(any(a.startswith('real_time_factor') for a in args))

    def test_autonomy_practice_keeps_mapping_and_safety_topics(self):
        loaded = scenario.load(os.path.join(paths.SCENARIOS_DIR, 'jetson_autonomy.yaml'))
        original = gazebo.launch_args(loaded)
        self.assertIn('enable_camera:=true', original)
        self.assertIn('autonomy_profile:=validation', original)
        loaded['autonomy_profile'] = 'practice'
        args = gazebo.launch_args(loaded)
        self.assertIn('enable_camera:=false', args)
        self.assertFalse(any(a.startswith('physics_step:=') for a in args))
        self.assertIn('enable_lidar:=true', args)
        self.assertIn('autonomy:=true', args)
        topics = gazebo.required_topics(loaded)
        self.assertNotIn('/mission/state', topics)
        self.assertNotIn('/camera/image', topics)
        for topic in ('/map', '/odin1/cloud_raw', '/odin1/cloud_obstacles_host_time',
                      '/robot/odometry', '/odin1/odometry_highfreq'):
            self.assertIn(topic, topics)

    def test_custom_pose(self):
        args = gazebo.launch_args(_variant(spawn={'x': -4.0, 'y': 1.5, 'yaw': -1.5708}))
        self.assertEqual(args[1:5], ['start:=custom', 'x:=-4', 'y:=1.5', 'yaw:=-1.5708'])

    def test_views_are_a_launch_option_not_a_scenario_setting(self):
        def flags(view, foxglove=False):
            args = gazebo.launch(scenario.load(SOLO), view=view, foxglove=foxglove)[2]
            return [a for a in args if a.split(':=')[0] in ('headless', 'rviz', 'foxglove')]
        # Visual and Headless both run Gazebo headless; they differ in whether
        # windows can open later (the X11 socket, start_command).
        self.assertEqual(flags('visual'), ['headless:=true', 'rviz:=false', 'foxglove:=false'])
        self.assertEqual(flags('headless'), ['headless:=true', 'rviz:=false', 'foxglove:=false'])
        self.assertEqual(flags('gui'), ['headless:=false', 'rviz:=true', 'foxglove:=false'])
        self.assertEqual(flags('visual', foxglove=True)[-1], 'foxglove:=true')   # hidden option
        with self.assertRaises(ValueError):
            gazebo.display('windows')
        self.assertNotIn('display', scenario.load(SOLO))

    def test_time_settings(self):
        args = gazebo.launch_args(_variant(time={'real_time_factor': 0.5, 'physics_hz': 500}))
        self.assertIn('real_time_factor:=0.5', args)
        self.assertIn('physics_step:=0.002', args)

    def test_arguments_are_single_words(self):
        for s in (scenario.load(SOLO), scenario.load(VS), scenario.load(VS_HEADLESS)):
            for arg in gazebo.launch(s, run_name='20261020-120000-x')[2]:
                self.assertRegex(arg, r'^[A-Za-z_][A-Za-z0-9_]*:=[A-Za-z0-9_.+/:,=~-]*$')


class CombinedLaunch(unittest.TestCase):
    def test_combined_scenario_uses_the_combined_launch(self):
        package, launch_file, args = gazebo.launch(scenario.load(VS), run_name='RUN')
        self.assertEqual((package, launch_file), ('sentry_autoaim_sim', 'combined_sim.launch.py'))
        for expected in ('team:=red', 'start:=auto', 'gimbal_mode:=tracking', 'trajectory:=static',
                         'headless:=true', 'foxglove:=false', 'rviz:=false', 'with_camera:=true',
                         'log_dir:=/runs/RUN/autoaim', 'run_label:=sentry_vs_opponent'):
            self.assertIn(expected, args)
        # The opponent at the capture point needs no offset.
        self.assertFalse(any(a.startswith('target_offset') for a in args))

    def test_only_free_practice_and_camera_checks_turn_the_camera_on(self):
        on = []
        for name in sorted(os.listdir(paths.SCENARIOS_DIR)):
            if name.endswith('.yaml') and name != 'worlds.yaml':
                loaded = scenario.load(os.path.join(paths.SCENARIOS_DIR, name))
                if gazebo.sentry(loaded)['sensors']['operator_camera']:
                    on.append(name)
        # Checks never need a camera, except the ones that check the camera itself (P2).
        self.assertEqual(on, ['camera_latency.yaml', 'hardware_parity_smoke.yaml', 'jetson_autonomy.yaml',
                              'sentry_tournament_duel.yaml', 'sentry_vs_opponent.yaml'])

    def test_spinning_opponent(self):
        args = gazebo.launch_args(scenario.load(VS_HEADLESS))
        self.assertIn('trajectory:=spin', args)
        self.assertIn('spin_rate:=6', args)
        self.assertIn('headless:=true', args)
        self.assertIn('foxglove:=false', args)

    def test_motion_and_offset(self):
        s = _variant(VS, robot=1, spawn={'x': 0.5, 'y': -0.25, 'yaw': 0.0},
                     motion={'trajectory': 'strafe', 'amplitude': 0.8, 'speed_scale': 1.0})
        args = gazebo.launch_args(s)
        for expected in ('trajectory:=strafe', 'amplitude:=0.8', 'target_speed_scale:=1',
                         'target_offset_x:=0.5', 'target_offset_y:=-0.25'):
            self.assertIn(expected, args)

    def test_nav_start_with_auto_aim(self):
        args = gazebo.launch_args(_variant(VS, spawn='red_start'))
        self.assertIn('start:=red', args)


class Docker(unittest.TestCase):
    def test_compose_env_names_every_mount(self):
        env = gazebo.compose_env(scenario.load(VS))
        with open(gazebo.COMPOSE_FILE, encoding='utf-8') as handle:
            text = handle.read()
        import re
        needed = set(re.findall(r'\$\{(\w+):\?', text))
        self.assertLessEqual(needed, set(env))
        self.assertEqual(env['ARC_GZ_PARTITION'], 'arc_42')
        self.assertEqual(env['ARC_REPO'], paths.REPO_ROOT)
        self.assertEqual(env['ARC_DEP_CV_DIR'], os.path.abspath(paths.dep('CV_Detection')))
        self.assertEqual(env['SIM_BASE_IMAGE'], 'ros:humble-ros-base-jammy')

    def test_names_never_collide_with_the_fallback(self):
        self.assertNotEqual(gazebo.CONTAINER, 'ultraviolet-sentry-sim')
        self.assertFalse(gazebo.IMAGE.startswith('robomaster-nav'))
        self.assertIn('ultraviolet-sentry-sim', gazebo.LEGACY_CONTAINERS)

    def test_start_command(self):
        s = scenario.load(VS)
        argv = gazebo.start_command(s, DOCK, gpu_file='/x/gpu-runtime.yaml', run_name='R', display='')
        self.assertEqual(argv[:4], ['docker', 'compose', '-f', gazebo.COMPOSE_FILE])
        self.assertEqual(argv[4:6], ['-f', '/x/gpu-runtime.yaml'])
        run = argv.index('run')
        self.assertEqual(argv[run:run + 4], ['run', '--rm', '--name', 'arc-sim'])
        self.assertNotIn('DISPLAY', ' '.join(argv))       # no display given: no X11 at all
        self.assertEqual(argv[argv.index('sim'):][:4],
                         ['sim', 'ros2', 'launch', 'sentry_autoaim_sim'])

    def test_debug_gui_passes_the_display(self):
        argv = gazebo.start_command(scenario.load(VS), DOCK, view='gui', display=':1')
        self.assertIn('/tmp/.X11-unix:/tmp/.X11-unix:rw', argv)
        self.assertIn('DISPLAY=:1', argv)
        self.assertIn('headless:=false', argv)

    @unittest.skipUnless(os.path.isdir('/tmp/.X11-unix'), 'no X11 socket directory here')
    def test_a_visual_run_can_open_windows_later(self):
        argv = gazebo.start_command(scenario.load(VS), DOCK, display=':1')
        self.assertIn('DISPLAY=:1', argv)                  # for ./arc view later
        self.assertIn('headless:=true', argv)              # but Gazebo starts headless

    def test_a_headless_run_never_gets_a_display(self):
        argv = gazebo.start_command(scenario.load(VS), DOCK, view='headless', display=':1')
        self.assertNotIn('DISPLAY=:1', argv)
        self.assertFalse(any('X11' in a for a in argv))

    def test_prepare_and_test_commands(self):
        steps = gazebo.prepare_commands(DOCK, image_present=False, workspace_built=False)
        self.assertEqual(steps[0][-2:], ['build', 'sim'])
        self.assertEqual(steps[1][-2:], ['sim', 'build'])
        self.assertEqual(gazebo.prepare_commands(DOCK, True, True), [])
        self.assertEqual(gazebo.test_command(DOCK)[-2:], ['sim', 'test'])

    def test_exec_goes_through_the_workspace_entry(self):
        argv = gazebo.exec_command(DOCK, 'ros2 topic list')
        self.assertEqual(argv, ['docker', 'exec', 'arc-sim', '/arc/docker/entry.sh', 'bash', '-c',
                                'ros2 topic list'])

    def test_entry_script_builds_what_run_autoaim_built(self):
        with open(os.path.join(gazebo.DOCKER_DIR, 'entry.sh'), encoding='utf-8') as handle:
            text = handle.read()
        for needle in ('/arc/simulation', '/deps/CV_Detection/cv_auto_aim_interfaces',
                       '/deps/CV_Detection/yolo_cpp', '--packages-up-to sentry_autoaim_sim',
                       'SENTRY_DEPLOYMENT_PROFILE=/deps/controls_odin1_nav/'):
            self.assertIn(needle, text)


class Views(unittest.TestCase):
    def _run(self, script, fake_procs=''):
        """Run a view script with stand-in pgrep/ros2/gz/rviz2 that only record."""
        import subprocess
        with tempfile.TemporaryDirectory() as d:
            calls = os.path.join(d, 'calls')
            procs = os.path.join(d, 'procs')
            with open(procs, 'w') as handle:
                handle.write(fake_procs)
            scripts = {
                'pgrep': f'#!/bin/bash\necho "pgrep $*" >> {calls}\n'
                         f'pat="${{@: -1}}"; grep -E -- "$pat" {procs} >/dev/null',
                'ros2': f'#!/bin/bash\necho "ros2 $*" >> {calls}\n'
                        f'[[ "$1" == pkg ]] && {{ echo {d}/ws/install/$3; exit 0; }}\n'
                        f'echo "rviz2 -d $5" >> {procs}; sleep 5',
                'gz': f'#!/bin/bash\necho "gz $*" >> {calls}\necho "gz sim -g" >> {procs}; sleep 5',
            }
            for package, config in (('sentry_autoaim_sim', 'combined.rviz'),
                                    ('sentry_sim', 'sentry.rviz')):
                share = os.path.join(d, 'ws', 'install', package, 'share', package, 'rviz')
                os.makedirs(share)
                open(os.path.join(share, config), 'w').close()
            for name, text in scripts.items():
                path = os.path.join(d, name)
                with open(path, 'w') as handle:
                    handle.write(text)
                os.chmod(path, 0o755)
            result = subprocess.run(['bash', '-c', script], capture_output=True, text=True,
                                    env=dict(os.environ, PATH=d + ':' + os.environ['PATH']))
            with open(calls) as handle:
                return result, handle.read()

    def test_patterns_never_match_the_script_that_uses_them(self):
        import re
        for which in gazebo.VIEWS:
            for base in (VS, SOLO):
                script = gazebo.view_shell(scenario.load(base), which, '/tmp/x.log')
                for pattern in list(gazebo.VIEW_PATTERNS.values()) + [gazebo.SERVER_PATTERN]:
                    self.assertIsNone(re.search(pattern, script), (which, pattern))
            self.assertIsNone(re.search(gazebo.VIEW_PATTERNS[which], gazebo.views_open_shell()))

    def test_open_rviz_uses_the_runs_config(self):
        result, calls = self._run(gazebo.view_shell(scenario.load(VS), 'rviz', '/dev/null'))
        self.assertEqual(result.stdout.strip(), 'opened', result.stdout + result.stderr)
        # RViz gets a copy of the run's config, never the (symlinked) source file.
        self.assertIn('ros2 run rviz2 rviz2 -d /tmp/arc_view_combined.rviz '
                      '--ros-args -p use_sim_time:=true', calls)
        script = gazebo.view_shell(scenario.load(VS), 'rviz', '/dev/null')
        self.assertIn('cp "$(ros2 pkg prefix sentry_autoaim_sim)/share/sentry_autoaim_sim/rviz/'
                      'combined.rviz" /tmp/arc_view_combined.rviz', script)
        self.assertIn('sentry_sim/rviz/sentry.rviz',
                      gazebo.view_shell(scenario.load(SOLO), 'rviz', '/dev/null'))

    def test_navigation_layout_opens_without_workspace_install(self):
        loaded = scenario.load(os.path.join(paths.SCENARIOS_DIR, 'jetson_autonomy.yaml'), 'nav')
        script = gazebo.view_shell(loaded, 'rviz', '/dev/null')
        source = '/arc/simulation/sentry_sim/rviz/navigation.rviz'
        self.assertIn(source, script)
        # Simulate a workspace built before this layout was introduced.
        with tempfile.TemporaryDirectory() as directory:
            layout = os.path.join(directory, 'navigation.rviz')
            with open(layout, 'w') as handle:
                handle.write('Fixed Frame: map\n')
            result, calls = self._run(script.replace(source, layout))
        self.assertEqual(result.stdout.strip(), 'opened', result.stdout + result.stderr)
        self.assertIn('-d /tmp/arc_view_navigation.rviz', calls)

    def test_already_open_is_not_opened_twice(self):
        result, calls = self._run(gazebo.view_shell(scenario.load(VS), 'gazebo', '/dev/null'),
                                  fake_procs='gz sim -g --gui-config x\n')
        self.assertEqual(result.stdout.strip(), 'already open')
        self.assertNotIn('gz sim', calls)

    def test_open_gazebo_needs_a_running_server(self):
        result, calls = self._run(gazebo.view_shell(scenario.load(VS), 'gazebo', '/dev/null'))
        self.assertNotEqual(result.returncode, 0)
        self.assertNotIn('gz sim -g', calls)

    def test_controller_help_is_the_controllers_own(self):
        self.assertIn('W/S A/D Q/E', gazebo.controller_help(scenario.load(VS)))
        self.assertIn('Esc', gazebo.controller_help(scenario.load(SOLO)))


class ResetsAndRecording(unittest.TestCase):
    def _run(self, script, gz_ok=True, procs=''):
        import subprocess
        with tempfile.TemporaryDirectory() as d:
            calls, state = os.path.join(d, 'calls'), os.path.join(d, 'procs')
            with open(state, 'w') as handle:
                handle.write(procs)
            fakes = {
                'ros2': f'#!/bin/bash\necho "ros2 $*" >> {calls}\n'
                        '[[ "$1 $2" == "service call" ]] && echo "response: std_srvs.srv.Trigger_Response(success=True)"\n'
                        f'[[ "$1 $2" == "bag record" ]] && {{ echo "ros2 bag record" >> {state}; sleep 30; }}\n'
                        'exit 0',
                'gz': f'#!/bin/bash\necho "gz $*" >> {calls}\n' + ('echo "data: true"' if gz_ok else 'echo "data: false"'),
                'pgrep': f'#!/bin/bash\ngrep -E -- "${{@: -1}}" {state} >/dev/null',
                'pkill': f'#!/bin/bash\necho "pkill $*" >> {calls}\n: > {state}',
                'sleep': '#!/bin/bash\nexit 0',
            }
            for name, text in fakes.items():
                path = os.path.join(d, name)
                with open(path, 'w') as handle:
                    handle.write(text)
                os.chmod(path, 0o755)
            result = subprocess.run(['bash', '-c', script], capture_output=True, text=True, timeout=20,
                                    env=dict(os.environ, PATH=d + ':' + os.environ['PATH']))
            calls_text = ''
            if os.path.exists(calls):
                with open(calls) as handle:
                    calls_text = handle.read()
            return result, calls_text

    @unittest.skipUnless(GNU_USERLAND, 'runs container shell on the host; needs GNU coreutils (Linux)')
    def test_reset_target_uses_the_drivers_own_service(self):
        result, calls = self._run(gazebo.reset_target_shell(scenario.load(VS)))
        self.assertEqual(result.returncode, 0, result.stdout)
        self.assertIn('ros2 service call /aim_target_driver/reset_target std_srvs/srv/Trigger', calls)
        self.assertIsNone(gazebo.reset_target_shell(scenario.load(SOLO)))

    @unittest.skipUnless(GNU_USERLAND, 'runs container shell on the host; needs GNU coreutils (Linux)')
    def test_reset_robots_stops_then_teleports_never_resets_the_world(self):
        script = gazebo.reset_robots_shell(scenario.load(VS))
        self.assertNotIn('/control', script)          # no world reset: it rewinds simulation time
        self.assertNotIn('reset', script.replace('reset_target', ''))
        result, calls = self._run(script)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        lines = calls.splitlines()
        self.assertTrue(lines[0].startswith('ros2 topic pub --times 10 --rate 20 /cmd_vel'))
        self.assertIn('gz service -s /world/arc_arena/set_pose', lines[1])
        self.assertIn('name: "sentry", position: {x: -2.0500, y: 0.0000, z: 0.05}', lines[1])
        self.assertTrue(lines[2].startswith('ros2 topic pub'))
        self.assertIn('reset_target', lines[3])

    @unittest.skipUnless(GNU_USERLAND, 'runs container shell on the host; needs GNU coreutils (Linux)')
    def test_reset_robots_reports_a_refused_teleport(self):
        result, calls = self._run(gazebo.reset_robots_shell(scenario.load(VS)), gz_ok=False)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('Gazebo refused set_pose', result.stdout)
        self.assertNotIn('reset_target', calls)

    def test_reset_robots_heading_for_a_custom_spawn(self):
        script = gazebo.reset_robots_shell(scenario.load(os.path.join(
            paths.SCENARIOS_DIR, 'long_range_duel.yaml')))
        self.assertIn('x: -3.4000, y: -2.4000', script)
        import math
        self.assertIn(f'z: {math.sin(0.614663 / 2):.6f}', script)

    def test_recording_topics_follow_sim_launch(self):
        topics = gazebo.bag_topics(scenario.load(VS))
        self.assertIn('/robot/odometry', topics)                 # sim.launch.py BAG_TOPICS
        self.assertNotIn('/odin1/cloud_raw', topics)             # heavy: only on request
        self.assertIn('/odin1/cloud_raw', gazebo.bag_topics(scenario.load(VS), with_cloud=True))
        self.assertIn('/aim_solution', topics)
        self.assertNotIn('/aim_solution', gazebo.bag_topics(scenario.load(SOLO)))

    def test_record_start_and_stop(self):
        start = gazebo.record_start_shell(scenario.load(VS), '/runs/r/bags/rec-1')
        self.assertIn('--use-sim-time -o /runs/r/bags/rec-1', start)
        result, _ = self._run(start, procs='ros2 bag record\n')
        self.assertEqual((result.returncode, result.stdout.strip()), (3, 'already recording'))
        result, calls = self._run(gazebo.record_stop_shell(), procs='ros2 bag record\n')
        self.assertEqual(result.stdout.strip(), 'stopped')
        self.assertIn('pkill -INT -f', calls)
        result, _ = self._run(gazebo.record_stop_shell())
        self.assertEqual(result.stdout.strip(), 'not recording')

    def test_perception_and_duration_reach_the_launch(self):
        loaded = _variant(VS, perception={'dropout': 0.2, 'angle_noise_deg': 1.5},
                          run={'duration_s': 30})
        args = gazebo.launch_args(loaded)
        for expected in ('dropout:=0.2', 'angle_noise_deg:=1.5', 'duration_s:=30'):
            self.assertIn(expected, args)
        self.assertFalse(any(a.startswith('latency_s') for a in args))    # zero: left out
        self.assertIn('gt_detections', dict(gazebo.skipped_checks(loaded)))   # noise: no 0.01 px
        errors = gazebo.capability_errors(_variant(run={'duration_s': 30}))
        self.assertTrue(any('duration_s' in e for e in errors))

    def test_launch_time_recording_goes_into_the_run_folder(self):
        args = gazebo.launch(_variant(VS, metrics={'bag': True}), run_name='R')[2]
        self.assertIn('bag_dir:=/runs/R/bags/launch', args)


class DashboardBridge(unittest.TestCase):
    def test_bridge_script_never_matches_its_own_pattern(self):
        import re
        script = gazebo.bridge_start_shell('R', port=8767)
        self.assertIsNone(re.search(gazebo.BRIDGE_PATTERN, script))
        self.assertIn('--port 8767', script)
        self.assertIn('/runs/R/dashboard_bridge.log', script)
        self.assertIn("urlopen('http://127.0.0.1:8767/health'", script)

    def test_bridge_is_not_a_ros_package(self):
        """It runs from source; colcon must not pick it up (no package.xml)."""
        bridge = os.path.join(paths.SIMULATION_DIR, 'arc_dashboard')
        self.assertTrue(os.path.isfile(os.path.join(bridge, 'dashboard_bridge.py')))
        self.assertFalse(os.path.exists(os.path.join(bridge, 'package.xml')))

    def test_bridge_never_commands_gimbal_or_changes_production_aim_parameters(self):
        with open(os.path.join(paths.SIMULATION_DIR, 'arc_dashboard', 'dashboard_bridge.py')) as handle:
            text = handle.read()
        # The only parameter client selects the simulated opponent's existing
        # trajectory. The dashboard never writes production CV or gimbal nodes.
        self.assertIn("create_client(SetParameters, '/aim_target_driver/set_parameters')", text)
        for writer in ('/armor_tracker_node/set_parameters', '/armor_processor_node/set_parameters',
                       '/aim_solver_node/set_parameters', '/stm32_serial_bridge_node/set_parameters',
                       "create_publisher(AimSolution", "create_publisher(GimbalAttitude"):
            self.assertNotIn(writer, text)


class Gates(unittest.TestCase):
    @unittest.skipUnless(GNU_USERLAND, 'runs container shell on the host; needs GNU coreutils (Linux)')
    def test_nav2_gate_recovers_from_lost_response_and_rejects_inactive(self):
        s = scenario.load(os.path.join(paths.SCENARIOS_DIR, 'jetson_autonomy.yaml'))
        s['autonomy_profile'] = 'practice'
        self.assertNotIn('/mission/state', gazebo.required_topics(s))
        shell = next(command for name, command, _ in gazebo.gates(s) if name == 'Nav2 active')
        with tempfile.TemporaryDirectory() as directory:
            fake = os.path.join(directory, 'ros2')
            marker = os.path.join(directory, 'attempts')
            with open(fake, 'w') as handle:
                handle.write('#!/bin/bash\n'
                             'echo attempt >> "$ATTEMPTS"\n'
                             'case $(wc -l < "$ATTEMPTS") in\n'
                             '1) exec sleep 60;;\n'
                             '2) echo "inactive [2]";;\n'
                             '*) echo "active [3]";;\nesac\n')
            os.chmod(fake, 0o755)
            env = dict(os.environ, PATH=directory + os.pathsep + os.environ['PATH'], ATTEMPTS=marker)
            result = subprocess.run(['bash', '-c', shell], env=env, capture_output=True, timeout=15)
            self.assertEqual(result.returncode, 0, result.stderr)
            with open(marker) as handle:
                self.assertEqual(len(handle.readlines()), 3)

    def test_gate_order_and_topics(self):
        names = [g[0] for g in gazebo.gates(scenario.load(SOLO))]
        self.assertEqual(names, ['clock', 'topics', 'odometry', 'lidar'])
        self.assertIn('/odin1/cloud_raw', gazebo.required_topics(scenario.load(SOLO)))

    def test_no_lidar_gate_without_the_odin1(self):
        s = _variant(sensors={'odin1_lidar': False, 'imu': False})
        self.assertNotIn('lidar', [g[0] for g in gazebo.gates(s)])
        self.assertNotIn('/odin1/cloud_raw', gazebo.required_topics(s))

    def test_combined_gates_prove_the_aim_pipeline_runs(self):
        s = scenario.load(VS)
        self.assertEqual([g[0] for g in gazebo.gates(s)],
                         ['clock', 'topics', 'odometry', 'shooter_library', 'lidar', 'plates', 'detections',
                          'aim_solution', 'gimbal'])
        topics = gazebo.required_topics(s)
        for t in gazebo.PLATE_TOPICS + ['/detector/armors', '/aim_solution', '/gimbal/attitude']:
            self.assertIn(t, topics)


class Checks(unittest.TestCase):
    def _shell(self, argv):
        self.assertEqual(argv[:5], ['docker', 'exec', 'arc-sim', '/arc/docker/entry.sh', 'bash'])
        return argv[-1]

    def test_solo_runs_the_existing_checkers(self):
        checks = dict(gazebo.check_commands(scenario.load(SOLO), DOCK))
        self.assertEqual(list(checks), ['smoke', 'odin1_cloud', 'interfaces_stopped'])
        smoke = shlex.split(self._shell(checks['smoke']))
        self.assertEqual(smoke[:4], ['ros2', 'run', 'sentry_sim', 'smoke_check.py'])
        self.assertEqual(smoke[4:6], ['--min-rtf', '0.8'])
        # With the Odin1 on, smoke_check picks the TF tree itself (fixed or aim gimbal).
        self.assertNotIn('--tf', smoke)

    def test_without_odin1_the_smoke_check_gets_a_reduced_set(self):
        s = _variant(sensors={'odin1_lidar': False, 'imu': False})
        smoke = shlex.split(self._shell(dict(gazebo.check_commands(s, DOCK, min_rtf=0.5))['smoke']))
        self.assertIn('/robot/odometry=50', smoke)
        self.assertFalse(any(a.startswith('/odin1/') for a in smoke))
        self.assertIn('odom:base_footprint', smoke)
        self.assertFalse(any('odin1' in a or a.endswith(':lidar') for a in smoke))
        self.assertEqual(smoke[4:6], ['--min-rtf', '0.5'])

    def test_combined_adds_the_aim_checkers(self):
        checks = dict(gazebo.check_commands(scenario.load(VS_HEADLESS), DOCK, run_dir='/r/run'))
        self.assertEqual(list(checks), ['smoke', 'odin1_cloud', 'interfaces_stopped',
                                        'robot_target', 'gt_detections', 'truth_isolation',
                                        'aim_metrics'])
        self.assertIn('check_robot_target.py', self._shell(checks['robot_target']))
        gt = self._shell(checks['gt_detections'])
        self.assertIn('/aim_target/plate_3/pose', gt)
        # Run on a still opponent, the only condition the 0.01 px limit was validated
        # for, and released afterwards whatever the result; the limit itself is unchanged.
        self.assertTrue(gt.startswith('ros2 param set /aim_target_driver paused true'))
        self.assertIn("trap 'ros2 param set /aim_target_driver paused false", gt)
        self.assertNotIn('--tolerance-px', gt)
        self.assertLess(list(checks).index('robot_target'), list(checks).index('gt_detections'))
        self.assertEqual(checks['aim_metrics'][-2:], ['aim-csv', '/r/run/autoaim'])

    def test_truth_isolation_covers_every_truth_namespace(self):
        self.assertEqual(gazebo.truth_topic_prefixes(), ['/aim/', '/aim_target/', '/sim/'])
        shell = gazebo.truth_isolation_shell()
        for node in gazebo.PRODUCTION_AIM_NODES:
            self.assertIn(node, shell)

    def test_truth_isolation_shell_parses_ros2_node_info(self):
        import subprocess
        info = ('/armor_tracker_node\n  Subscribers:\n    /detector/armors: x/msg/Armors\n'
                '    /parameter_events: rcl_interfaces/msg/ParameterEvent\n  Publishers:\n'
                '    /tracker/target: x/msg/Target\n')
        bad = info.replace('/parameter_events', '/sim/armor_truth')
        for text, code in ((info, 0), (bad, 1)):
            with self.subTest(code=code), tempfile.TemporaryDirectory() as d:
                fake = os.path.join(d, 'ros2')
                with open(fake, 'w', encoding='utf-8') as handle:
                    handle.write(f'#!/bin/bash\ncat <<"EOF"\n{text}EOF\n')
                os.chmod(fake, 0o755)
                result = subprocess.run(['bash', '-c', gazebo.truth_isolation_shell()],
                                        env=dict(os.environ, PATH=d + ':' + os.environ['PATH']),
                                        capture_output=True, text=True)
                self.assertEqual(result.returncode, code, result.stdout)

    def test_gt_detections_shell_resumes_the_opponent_even_on_failure(self):
        import subprocess
        for code in (0, 1):
            with self.subTest(code=code), tempfile.TemporaryDirectory() as d:
                log = os.path.join(d, 'calls')
                fake = os.path.join(d, 'ros2')
                with open(fake, 'w', encoding='utf-8') as handle:
                    handle.write(f'#!/bin/bash\necho "$*" >> {log}\n'
                                 f'[[ "$1" == run ]] && exit {code}\nexit 0\n')
                os.chmod(fake, 0o755)
                result = subprocess.run(['bash', '-c', gazebo.gt_detections_shell()],
                                        env=dict(os.environ, PATH=d + ':' + os.environ['PATH']),
                                        capture_output=True, text=True)
                self.assertEqual(result.returncode, code)
                with open(log, encoding='utf-8') as handle:
                    calls = handle.read().splitlines()
                self.assertEqual(calls[0], 'param set /aim_target_driver paused true')
                self.assertTrue(calls[1].startswith('run sentry_autoaim_sim check_gt_detections.py'))
                self.assertEqual(calls[2], 'param set /aim_target_driver paused false')

    def test_controller(self):
        argv = gazebo.drive_command(scenario.load(VS), DOCK)
        self.assertEqual(argv[:4], ['docker', 'exec', '-it', 'arc-sim'])
        self.assertIn('autoaim_control.py', argv[-1])
        self.assertIn('drive_teleop.py', gazebo.drive_command(scenario.load(SOLO), DOCK)[-1])


if __name__ == '__main__':
    unittest.main()


class NativeBuildSafety(unittest.TestCase):
    def test_arm_build_budget_and_override(self):
        from unittest.mock import patch
        from arc_sim import hostgpu
        with patch.object(hostgpu.platform, 'machine', return_value='aarch64'), \
                patch.dict(os.environ, {'ARC_HOST_KIND': 'linux'}, clear=True):
            self.assertEqual(hostgpu.build_jobs(), '2')
            with patch.dict(os.environ, {'ARC_BUILD_JOBS': '4'}):
                self.assertEqual(hostgpu.build_jobs(), '4')
            with patch.dict(os.environ, {'ARC_BUILD_JOBS': '0'}):
                with self.assertRaises(ValueError):
                    hostgpu.build_jobs()

    def test_foreign_workspace_rejected_without_altering_it(self):
        import pathlib
        import struct
        import sys
        from unittest.mock import patch
        from arc_sim import hostgpu
        entry = pathlib.Path(paths.REPO_ROOT, 'docker/entry.sh').read_text()
        guard = entry.split("<<'ARCHCHECK'\n", 1)[1].split('\nARCHCHECK', 1)[0]
        with tempfile.TemporaryDirectory() as folder:
            root = pathlib.Path(folder)
            binary = root / 'install/lib/controller'
            binary.parent.mkdir(parents=True)
            header = bytearray(20)
            header[:6] = b'\x7fELF\x02\x01'
            header[18:20] = struct.pack('<H', 62)
            binary.write_bytes(header)
            with patch.object(hostgpu.platform, 'machine', return_value='aarch64'), patch.object(sys, 'argv', ['guard', folder, 'build']):
                with self.assertRaisesRegex(SystemExit, 'Foreign-architecture'):
                    exec(compile(guard, 'entry-architecture-check', 'exec'), {})
            self.assertEqual(binary.read_bytes(), header)
            self.assertFalse((root / '.arc-architecture').exists())
            binary.unlink()
            with patch.object(hostgpu.platform, 'machine', return_value='aarch64'), patch.object(sys, 'argv', ['guard', folder, 'build']):
                exec(compile(guard, 'entry-architecture-check', 'exec'), {})
            self.assertEqual((root / '.arc-architecture').read_text(), 'aarch64\n')
            with patch.object(hostgpu.platform, 'machine', return_value='x86_64'), patch.object(sys, 'argv', ['guard', folder, 'build']):
                with self.assertRaisesRegex(SystemExit, 'another architecture'):
                    exec(compile(guard, 'entry-architecture-check', 'exec'), {})
