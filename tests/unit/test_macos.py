"""Docker Desktop on a Mac: host detection, the compose overlay, XQuartz display."""
import os
import subprocess
import unittest
from unittest.mock import patch

from arc_sim import hostgpu, paths, scenario
from arc_sim.backends import gazebo

VS = os.path.join(paths.REPO_ROOT, 'scenarios', 'sentry_vs_opponent.yaml')
DOCK = ['docker']
XQUARTZ = '/private/tmp/com.apple.launchd.AbC123/org.xquartz:0'


class HostKind(unittest.TestCase):
    def test_darwin_is_macos(self):
        with patch.dict(os.environ, {'ARC_HOST_KIND': ''}), \
                patch.object(hostgpu.sys, 'platform', 'darwin'):
            self.assertEqual(hostgpu.host_kind(), 'macos')

    def test_override_is_checked(self):
        with patch.dict(os.environ, {'ARC_HOST_KIND': 'windows'}):
            with self.assertRaises(ValueError):
                hostgpu.host_kind()

    def test_macos_uses_its_overlay_without_asking_docker(self):
        with patch.dict(os.environ, {'ARC_HOST_KIND': 'macos'}), \
                patch.object(hostgpu.subprocess, 'run', side_effect=AssertionError('no probe')):
            mode = hostgpu.gpu_mode(DOCK)
        self.assertEqual(mode, 'macos')
        path = hostgpu.compose_file(mode)
        self.assertTrue(os.path.isfile(path), path)
        with open(path) as handle:
            text = handle.read()
        self.assertIn('LIBGL_ALWAYS_SOFTWARE', text)
        self.assertNotIn('nvidia', text.lower().split('services:')[1])


class Display(unittest.TestCase):
    def setUp(self):
        patcher = patch.dict(os.environ, {'ARC_HOST_KIND': 'macos'})
        patcher.start()
        self.addCleanup(patcher.stop)

    def test_xquartz_display_goes_over_tcp(self):
        self.assertEqual(hostgpu.container_display(XQUARTZ), 'host.docker.internal:0')
        self.assertEqual(hostgpu.container_display(':1.0'), 'host.docker.internal:1')
        self.assertEqual(hostgpu.container_display(''), '')
        self.assertEqual(hostgpu.container_display('garbage'), '')

    def test_linux_display_is_unchanged(self):
        with patch.dict(os.environ, {'ARC_HOST_KIND': 'linux'}):
            self.assertEqual(hostgpu.container_display(':1'), ':1')

    def test_visual_run_gets_tcp_display_and_no_socket(self):
        argv = gazebo.start_command(scenario.load(VS), DOCK, view='gui', display=XQUARTZ)
        self.assertIn('DISPLAY=host.docker.internal:0', argv)
        self.assertFalse(any('X11' in a for a in argv))

    def test_headless_and_no_xquartz_get_no_display(self):
        for view, display in (('headless', XQUARTZ), ('visual', '')):
            argv = gazebo.start_command(scenario.load(VS), DOCK, view=view, display=display)
            self.assertFalse(any(a.startswith('DISPLAY=') for a in argv), (view, argv))

    def test_xhost_grant_is_for_localhost(self):
        calls = []
        with patch.object(hostgpu, 'display_access_open', return_value=False), \
                patch.object(hostgpu.shutil, 'which', return_value='/opt/X11/bin/xhost'), \
                patch.object(hostgpu.subprocess, 'run',
                             side_effect=lambda argv, **kw: calls.append(argv)):
            self.assertTrue(hostgpu.grant_display('me'))
            hostgpu.revoke_display('me')
        self.assertEqual([c[1] for c in calls], ['+localhost', '-localhost'])

    def test_missing_xquartz_names_it(self):
        with patch.object(hostgpu, 'display_access_open', return_value=False), \
                patch.object(hostgpu.shutil, 'which', return_value=None):
            with self.assertRaisesRegex(RuntimeError, 'XQuartz'):
                hostgpu.grant_display('me')


class BuildJobs(unittest.TestCase):
    def setUp(self):
        hostgpu._docker_memory.clear()
        self.addCleanup(hostgpu._docker_memory.clear)

    def jobs(self, memory, env=None):
        hostgpu._docker_memory[:] = [memory]
        with patch.object(hostgpu.platform, 'machine', return_value='arm64'), \
                patch.dict(os.environ, dict({'ARC_HOST_KIND': 'macos'}, **(env or {})), clear=True):
            return hostgpu.build_jobs()

    def test_small_docker_vm_builds_with_one_job(self):
        self.assertEqual(self.jobs(6 * 1024 ** 3), '1')

    def test_large_docker_vm_keeps_the_arm64_default(self):
        self.assertEqual(self.jobs(16 * 1024 ** 3), '2')

    def test_unknown_memory_keeps_the_default(self):
        self.assertEqual(self.jobs(None), '2')

    def test_override_wins(self):
        self.assertEqual(self.jobs(6 * 1024 ** 3, {'ARC_BUILD_JOBS': '3'}), '3')


class LiveChecks(unittest.TestCase):
    def smoke(self, kind, min_rtf=None):
        with patch.dict(os.environ, {'ARC_HOST_KIND': kind}):
            commands = dict(gazebo.check_commands(scenario.load(VS), DOCK, min_rtf=min_rtf))
        return ' '.join(commands['smoke'])

    def test_macos_lowers_only_the_speed_floor(self):
        self.assertIn('--min-rtf 0.8', self.smoke('linux'))
        self.assertIn('--min-rtf 0.1', self.smoke('macos'))
        self.assertIn('--min-rtf 0.5', self.smoke('macos', min_rtf=0.5))   # --min-rtf wins


class Nav2Gate(unittest.TestCase):
    def gate(self, kind):
        s = scenario.load(os.path.join(paths.SCENARIOS_DIR, 'jetson_autonomy.yaml'))
        with patch.dict(os.environ, {'ARC_HOST_KIND': kind}):
            return next((c, t) for name, c, t in gazebo.gates(s) if name == 'Nav2 active')

    def test_mac_attempts_outlast_a_slow_ros2_cli(self):
        command, budget = self.gate('macos')
        probe = gazebo.MACOS_ROS_CLI_S
        self.assertIn(f'timeout -k 1 {probe} ros2 lifecycle get', command)
        # Every attempt (probe, kill grace, sleep) must fit in the gate's budget.
        self.assertIn('seq 5', command)
        self.assertGreaterEqual(budget, 5 * (probe + 2))

    def test_linux_gate_is_unchanged(self):
        command, budget = self.gate('linux')
        self.assertIn('seq 12', command)
        self.assertIn('timeout -k 1 5 ros2 lifecycle get', command)
        self.assertEqual(budget, 90)


class RosCliTimeouts(unittest.TestCase):
    def test_adapter_probe_waits_for_a_slow_cli_on_a_mac(self):
        s = scenario.load(VS)
        for kind, expected in (('linux', 'timeout 3 ros2 topic echo'),
                               ('macos', f'timeout {gazebo.MACOS_ROS_CLI_S} ros2 topic echo')):
            with patch.dict(os.environ, {'ARC_HOST_KIND': kind}):
                shells = dict(gazebo.services(s, 'run')['late'])
            self.assertIn(expected, shells['production MCU adapter'], kind)

    def test_safety_cloud_timeout_only_on_a_mac(self):
        s = scenario.load(os.path.join(paths.SCENARIOS_DIR, 'jetson_autonomy.yaml'))
        for kind, present in (('linux', False), ('macos', True)):
            with patch.dict(os.environ, {'ARC_HOST_KIND': kind}):
                shell = dict(gazebo.services(s, 'run')['late'])['production MCU adapter']
            for setting in ('safety_cloud_timeout_s:=2.0', 'echo_timeout_s:=1.0',
                            'command_timeout_s:=0.5'):
                self.assertEqual(setting in shell, present, (kind, setting))

    def test_floor_only_raises(self):
        with patch.dict(os.environ, {'ARC_HOST_KIND': 'macos'}):
            self.assertEqual(gazebo.ros_cli_s(3), gazebo.MACOS_ROS_CLI_S)
            self.assertEqual(gazebo.ros_cli_s(60), 60)
        with patch.dict(os.environ, {'ARC_HOST_KIND': 'linux'}):
            self.assertEqual(gazebo.ros_cli_s(3), 3)


class LargeDataTransport(unittest.TestCase):
    def test_overlay_loads_a_valid_fastdds_profile(self):
        import xml.etree.ElementTree as ET
        with open(os.path.join(paths.REPO_ROOT, 'docker', 'gpu-macos.yaml')) as handle:
            overlay = handle.read()
        self.assertIn('FASTRTPS_DEFAULT_PROFILES_FILE: /arc/docker/fastdds-large-data.xml', overlay)
        root = ET.parse(os.path.join(paths.REPO_ROOT, 'docker', 'fastdds-large-data.xml')).getroot()
        ns = {'p': 'http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles'}
        segment = root.find('.//p:transport_descriptor[p:type="SHM"]/p:segment_size', ns)
        self.assertGreaterEqual(int(segment.text), 4 * 1024 * 1024)       # a whole 1.3 MB cloud
        participant = root.find('.//p:participant', ns)
        self.assertEqual(participant.get('is_default_profile'), 'true')

    def test_overlay_uses_private_shared_memory(self):
        import yaml
        with open(os.path.join(paths.REPO_ROOT, 'docker', 'gpu-macos.yaml')) as handle:
            sim = yaml.safe_load(handle)['services']['sim']
        self.assertEqual(sim['ipc'], 'private')
        self.assertTrue(str(sim['shm_size']).endswith('gb'))


class CadVisuals(unittest.TestCase):
    def args(self, env):
        with patch.dict(os.environ, env):
            return gazebo.launch(scenario.load(VS))[2]

    def test_mac_defaults_to_box_visuals(self):
        self.assertIn('cad_visuals:=false', self.args({'ARC_HOST_KIND': 'macos', 'ARC_CAD_VISUALS': ''}))

    def test_override_and_linux(self):
        self.assertIn('cad_visuals:=true', self.args({'ARC_HOST_KIND': 'macos', 'ARC_CAD_VISUALS': 'true'}))
        self.assertFalse(any(a.startswith('cad_visuals') for a in
                             self.args({'ARC_HOST_KIND': 'linux', 'ARC_CAD_VISUALS': ''})))
        with self.assertRaises(ValueError):
            self.args({'ARC_HOST_KIND': 'linux', 'ARC_CAD_VISUALS': 'maybe'})


class ShooterGate(unittest.TestCase):
    def test_finds_the_library_without_the_ros2_cli(self):
        import tempfile
        s = scenario.load(VS)
        s['robots'][0]['shooter'] = True
        command = dict((n, c) for n, c, _ in gazebo.gates(s)).get('shooter_library')
        self.assertIsNotNone(command)
        self.assertNotIn('ros2', command)
        with tempfile.TemporaryDirectory() as root:
            empty, built = os.path.join(root, 'a'), os.path.join(root, 'b')
            os.makedirs(os.path.join(built, 'lib'))
            os.makedirs(empty)
            open(os.path.join(built, 'lib', 'libProjectileShooter.so'), 'w').close()
            run = lambda prefixes: subprocess.run(['bash', '-c', command], capture_output=True,
                                                 env=dict(os.environ, AMENT_PREFIX_PATH=prefixes)).returncode
            self.assertEqual(run(f'{empty}:{built}'), 0)
            self.assertEqual(run(empty), 1)


class GateBudgets(unittest.TestCase):
    def gates(self, kind):
        with patch.dict(os.environ, {'ARC_HOST_KIND': kind}):
            return {n: (c, t) for n, c, t in gazebo.gates(scenario.load(VS))}

    def test_mac_doubles_budgets_and_inner_ros2_timeouts(self):
        linux, mac = self.gates('linux'), self.gates('macos')
        self.assertEqual(linux.keys(), mac.keys())
        for name in linux:
            self.assertEqual(mac[name][1], linux[name][1] * gazebo.MACOS_GATE_SCALE, name)
        self.assertIn('timeout 30 ros2 topic echo', linux['plates'][0])
        self.assertIn('timeout 60 ros2 topic echo', mac['plates'][0])
        self.assertNotIn('timeout 30 ros2', mac['plates'][0])


class Dockerfile(unittest.TestCase):
    def test_existing_group_id_is_reused(self):
        # macOS users are in staff (gid 20), which is dialout in Ubuntu.
        with open(os.path.join(paths.REPO_ROOT, 'docker', 'Dockerfile')) as handle:
            text = handle.read()
        self.assertIn('getent group "${USER_GID}"', text)
        self.assertNotIn('chown "${USERNAME}:${USERNAME}"', text)


class Wrapper(unittest.TestCase):
    def test_arc_prefers_a_repo_venv(self):
        with open(os.path.join(paths.REPO_ROOT, 'arc')) as handle:
            text = handle.read()
        self.assertIn('.venv/bin/python3', text)
        result = subprocess.run(['bash', '-n', os.path.join(paths.REPO_ROOT, 'arc')])
        self.assertEqual(result.returncode, 0)


class VncViews(unittest.TestCase):
    """macOS windows: a virtual display per view, served over VNC."""

    def setUp(self):
        self.loaded = scenario.load(VS)

    def test_patterns_never_match_the_script_itself(self):
        # pgrep/pkill -f see the whole `bash -c` text; a pattern that matches it
        # kills the script (exit 143) or finds a server that is not there.
        import re
        for which in gazebo.VIEWS:
            number = gazebo.VNC_DISPLAYS[which][0]
            script = gazebo.view_shell(self.loaded, which, '/runs/x/log', vnc_password='abcd1234')
            patterns = [gazebo.VIEW_PATTERNS[which], f'[X]vfb :{number} ',
                        f'[m]atchbox-window-manager -display :{number}',
                        f'[x]11vnc -display :{number} ']
            for pattern in patterns:
                self.assertIn(pattern, script)
                self.assertIsNone(re.search(pattern, script), (which, pattern))

    def test_each_view_has_its_own_display_and_port(self):
        rviz = gazebo.view_shell(self.loaded, 'rviz', '/runs/x/log', vnc_password='abcd1234')
        gz = gazebo.view_shell(self.loaded, 'gazebo', '/runs/x/log', vnc_password='abcd1234')
        self.assertIn('export DISPLAY=:91;', rviz)
        self.assertIn('-rfbport 5901 -localhost', rviz)
        self.assertIn('export DISPLAY=:92;', gz)
        self.assertIn('-rfbport 5902 -localhost', gz)
        self.assertIn('-passwd abcd1234', rviz)

    def test_linux_views_are_unchanged(self):
        script = gazebo.view_shell(self.loaded, 'rviz', '/runs/x/log')
        self.assertNotIn('Xvfb', script)
        self.assertNotIn('DISPLAY=', script)

    def test_the_image_has_the_display_tools(self):
        with open(os.path.join(paths.REPO_ROOT, 'docker', 'Dockerfile')) as handle:
            text = handle.read()
        for package in ('xvfb', 'x11vnc', 'matchbox-window-manager'):
            self.assertIn(package, text)


class StreamRelay(unittest.TestCase):
    def test_bytes_cross_both_ways(self):
        import socket
        import sys
        import threading
        from arc_sim import stream_relay
        server = socket.socket()
        server.bind(('127.0.0.1', 0))
        server.listen(1)
        target = server.getsockname()[1]

        def echo():
            peer, _ = server.accept()
            peer.sendall(b'RFB 003.008\n')
            peer.sendall(peer.recv(64).upper())
            peer.close()
        threading.Thread(target=echo, daemon=True).start()
        argv = [sys.executable, os.path.join(paths.REPO_ROOT, 'arc_sim', 'stream_relay.py'),
                '--connect', str(target)]
        ready = []
        threading.Thread(target=stream_relay.serve, args=(0, argv, ready.append),
                         daemon=True).start()
        for _ in range(50):
            if ready:
                break
            __import__('time').sleep(0.05)
        client = socket.create_connection(('127.0.0.1', ready[0]), timeout=10)
        self.assertEqual(client.recv(12), b'RFB 003.008\n')
        client.sendall(b'hello')
        self.assertEqual(client.recv(5), b'HELLO')
        client.close()
        server.close()


if __name__ == '__main__':
    unittest.main()


class AutonomyCheckWaits(unittest.TestCase):
    """A Mac can run far below real time: the autonomy check's waits count
    simulation time there, with longer wall-clock ceilings."""
    def dry_run(self, kind):
        from arc_sim import cli
        printed = []
        with patch.dict(os.environ, {'ARC_HOST_KIND': kind}), \
                patch.object(cli, 'say', side_effect=lambda text='': printed.append(str(text))):
            self.assertEqual(cli.main(['check', '--autonomy', '--dry-run']), 0)
        return '\n'.join(printed)

    def test_macos_passes_the_wall_scale(self):
        from arc_sim import cli
        self.assertIn(f'--wall-scale {cli.MACOS_CHECK_WALL_SCALE:g}', self.dry_run('macos'))

    def test_linux_keeps_wall_clock_waits(self):
        self.assertNotIn('--wall-scale', self.dry_run('linux'))


class PowerWarning(unittest.TestCase):
    def warn(self, settings, battery, kind='macos'):
        outputs = {('-g',): settings, ('-g', 'batt'): battery}
        def run(argv, **_):
            return subprocess.CompletedProcess(argv, 0, stdout=outputs[tuple(argv[1:])])
        with patch.dict(os.environ, {'ARC_HOST_KIND': kind}), \
                patch.object(hostgpu.subprocess, 'run', side_effect=run):
            return hostgpu.macos_power_warning()

    def test_low_power_mode_is_named(self):
        self.assertIn('Low Power Mode', self.warn(' lowpowermode         1\n', "Now drawing from 'Battery Power'"))

    def test_battery_alone(self):
        self.assertIn('battery', self.warn(' lowpowermode         0\n', "Now drawing from 'Battery Power'"))

    def test_plugged_in_is_quiet(self):
        self.assertEqual(self.warn(' lowpowermode         0\n', "Now drawing from 'AC Power'"), '')

    def test_other_hosts_never_ask(self):
        self.assertEqual(self.warn('', '', kind='linux'), '')
