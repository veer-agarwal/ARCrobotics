"""`./arc up`, `status` and `down`, end to end, against stand-ins.

Stand-in `docker` (including `docker compose`), `sudo`, `nvidia-smi` and
`nvidia-ctk`, injected by absolute path (ARC_DOCKER_BIN, ARC_SUDO_BIN,
ARC_NVIDIA_SMI_BIN, ARC_NVIDIA_CTK_BIN), stand-in CV_Detection and
controls_odin1_nav under a temporary dependency root with their own pins
(ARC_DEPS_DIR, ARC_PINS_FILE, ARC_TRACKING_FILE) and a temporary built
workspace (ARC_WORKSPACE_DIR) let the real launcher run its whole lifecycle
with no Docker, no ROS and no Gazebo.

Isolation is enforced, not assumed:
  * tripwire `docker`, `sudo`, `nvidia-smi` and `nvidia-ctk` come first on PATH, so any call
    that bypasses the injected stand-ins is recorded and fails the test;
  * a logging `git` fails the test if anything runs git inside the real deps/
    or the sibling repositories;
  * `./arc` always gets /dev/null as stdin, so the result does not depend on
    whether the suite runs from a terminal;
  * every ARC_* variable from the caller's environment is dropped.
The tests therefore pass whether or not Gazebo or Docker is running on the
machine. What they cannot prove is that the real Gazebo container passes the
real gates; that needs `./arc check --live`.
"""
import json
import os
import re
import subprocess
import time
import unittest

from arc_sim import paths

from ._standins import REAL_ROOTS, StandIns


class Lifecycle(StandIns):
    def test_tripwires_fire(self):
        # Without the injected stand-in, arc's Docker call must hit the tripwire.
        env = {k: v for k, v in self.env.items() if k != 'ARC_DOCKER_BIN'}
        subprocess.run([os.path.join(paths.REPO_ROOT, 'arc'), 'down'], env=env,
                       stdin=subprocess.DEVNULL, capture_output=True)
        # `git --version` reads no repository; it only proves the watch fires
        # for a git call made from inside a real checkout's directory.
        if os.path.isdir(REAL_ROOTS[0]):
            subprocess.run(['git', '--version'], cwd=REAL_ROOTS[0], env=self.env,
                           capture_output=True)
        with open(self.tripwire_log) as handle:
            hits = handle.read()
        self.assertIn('docker info', hits)
        if os.path.isdir(REAL_ROOTS[0]):
            self.assertIn('git --version', hits)
        open(self.tripwire_log, 'w').close()      # expected hits; keep tearDown clean

    def test_up_status_down(self):
        up = self.arc('up', os.path.join(paths.SCENARIOS_DIR, 'sentry_solo.yaml'), '--headless',
                      '--detach')
        self.assertEqual(up.returncode, 0, up.stdout + up.stderr)
        self.assertIn('READY', up.stdout)
        for gate in ('clock', 'topics', 'odometry', 'lidar'):
            self.assertRegex(up.stdout, rf'{gate}\s+ok')
        state = self.run_json()
        self.assertEqual(state['state'], 'ready')
        self.assertEqual(set(state['events']), {'container', 'clock', 'topics', 'odometry', 'lidar'})

        with open(os.path.join(self.state, 'args')) as handle:
            args = handle.read()
        self.assertIn('domain=42 partition=arc_42', args)
        self.assertIn('sentry_sim sim.launch.py world:=arc_arena start:=red headless:=true', args)
        with open(os.path.join(self.tmp, 'runs', 'current', 'backend.log')) as handle:
            log = handle.read()
        self.assertIn('has a terminal', log)       # run on a pseudo-terminal

        status = self.arc('status')
        self.assertIn('ready, container running', status.stdout)

        second = self.arc('up', '--detach')
        self.assertEqual(second.returncode, 1)
        self.assertIn('already running', second.stdout)

        down = self.arc('down')
        self.assertEqual(down.returncode, 0, down.stdout)
        self.assertFalse(os.path.exists(os.path.join(self.state, 'running')))
        self.assertEqual(self.run_json()['state'], 'stopped')
        pgid = state['pgid']
        time.sleep(0.3)
        alive = subprocess.run(['pgrep', '-g', str(pgid)], capture_output=True, text=True)
        self.assertEqual(alive.stdout.strip(), '', 'processes left behind after down')

        self.assertIn('Nothing is running', self.arc('down').stdout)

    def test_check_runs_the_existing_checkers(self):
        up = self.arc('up', os.path.join(paths.SCENARIOS_DIR, 'sentry_solo.yaml'), '--headless',
                      '--detach', '--check')
        self.assertEqual(up.returncode, 0, up.stdout)
        for name in ('=== smoke ===', '=== odin1_cloud ===', '=== interfaces_stopped ==='):
            self.assertIn(name, up.stdout)
        self.assertIn('SMOKE PASS', up.stdout)
        self.assertIn('LIVE CHECKS PASSED', up.stdout)

    def test_combined_scenario_gates_checks_and_controller(self):
        up = self.arc('up', os.path.join(paths.SCENARIOS_DIR, 'check_opponent_spin.yaml'), '--headless',
                      '--detach', '--check')
        self.assertEqual(up.returncode, 0, up.stdout + up.stderr)
        for gate in ('plates', 'detections', 'aim_solution', 'gimbal'):
            self.assertRegex(up.stdout, rf'{gate}\s+ok')
        for name in ('robot_target', 'gt_detections', 'truth_isolation', 'aim_metrics'):
            self.assertIn(f'=== {name} ===', up.stdout)
        self.assertIn('PASS  aim metrics: run_1_x.csv: 30 aim solutions logged', up.stdout)
        self.assertIn('LIVE CHECKS PASSED', up.stdout)
        with open(os.path.join(self.state, 'args')) as handle:
            args = handle.read()
        self.assertIn('sentry_autoaim_sim combined_sim.launch.py', args)
        self.assertIn('trajectory:=spin', args)

        control = self.arc('control')
        self.assertEqual(control.returncode, 0, control.stdout)
        self.assertIn('I/J/K/L', control.stdout)
        with open(os.path.join(self.state, 'controller')) as handle:
            self.assertIn('autoaim_control.py', handle.read())

    def test_bridge_for_up_but_not_for_checks_or_no_bridge(self):
        up = self.arc('up', os.path.join(paths.SCENARIOS_DIR, 'sentry_solo.yaml'), '--detach')
        self.assertEqual(up.returncode, 0, up.stdout)
        self.assertIn('dashboard    ok', up.stdout)
        self.assertTrue(os.path.exists(os.path.join(self.state, 'bridge')))
        self.assertEqual(self.arc('down').returncode, 0)
        os.unlink(os.path.join(self.state, 'bridge'))
        for argv in (['check', '--live-only', os.path.join(paths.SCENARIOS_DIR, 'sentry_solo.yaml')],
                     ['up', os.path.join(paths.SCENARIOS_DIR, 'sentry_solo.yaml'), '--detach',
                      '--headless', '--no-bridge']):
            with self.subTest(argv[0]):
                result = self.arc(*argv, timeout=120)
                self.assertEqual(result.returncode, 0, result.stdout)
                self.assertFalse(os.path.exists(os.path.join(self.state, 'bridge')))
                self.arc('down')

    def test_fault_relay_starts_before_the_sensor_gates(self):
        up = self.arc('up', os.path.join(paths.SCENARIOS_DIR, 'lidar_dropout.yaml'), '--detach')
        self.assertEqual(up.returncode, 0, up.stdout)
        self.assertRegex(up.stdout, r'fault relay\s+up')
        with open(os.path.join(self.state, 'docker.log')) as handle:
            log = handle.read()
        self.assertLess(log.index('$r.py'), log.index('/clock rosgraph_msgs'))
        self.assertIn('raw_sensor_topics:=/odin1/cloud_raw', log)
        self.assertEqual(self.run_json()['faults'], {'lidar': {'dropout': 0.3, 'latency_s': 0.05}})

    def test_mcu_mode_starts_the_virtual_mcu_then_the_production_adapter(self):
        up = self.arc('up', os.path.join(paths.SCENARIOS_DIR, 'hardware_parity_smoke.yaml'),
                      '--detach', '--headless')
        self.assertEqual(up.returncode, 0, up.stdout)
        with open(os.path.join(self.state, 'services')) as handle:
            order = [line.split()[0] for line in handle]
        self.assertEqual(order, ['virtual_mcu', 'mcu_velocity_adapter'])
        self.assertEqual(self.run_json()['chassis'], 'mcu')
        self.assertIn('virtual_MCU', self.run_json()['events'])

    def test_a_failing_adapter_stops_the_start(self):
        open(os.path.join(self.state, 'fail_mcu_velocity_adapter'), 'w').close()
        up = self.arc('up', os.path.join(paths.SCENARIOS_DIR, 'hardware_parity_smoke.yaml'),
                      '--detach', '--headless')
        self.assertEqual(up.returncode, 1)
        self.assertIn('production MCU adapter did not start', up.stdout)
        self.assertFalse(os.path.exists(os.path.join(self.state, 'running')))
        self.assertEqual(self.run_json()['state'], 'stopped')

    def test_parity_report_is_saved_with_the_run(self):
        static = self.arc('parity')
        self.assertIn('static parity only', static.stdout)
        self.assertRegex(static.stdout, r'Production detector\s+MISSING')
        up = self.arc('up', os.path.join(paths.SCENARIOS_DIR, 'hardware_parity_smoke.yaml'),
                      '--detach', '--headless')
        self.assertEqual(up.returncode, 0, up.stdout)
        report = self.arc('parity', timeout=120)
        self.assertEqual(report.returncode, 0, report.stdout)
        self.assertFalse(os.path.exists(os.path.join(self.state, 'drove')))   # no --drive, no motion
        run_dir = os.path.join(self.tmp, 'runs', 'current')
        with open(os.path.join(run_dir, 'parity.json')) as handle:
            data = json.load(handle)
        verdicts = {r['id']: r['verdict'] for r in data['rows']}
        self.assertEqual(verdicts['chassis_command'], 'PARTIAL')
        self.assertEqual(verdicts['aim_solution'], 'PASS')
        self.assertEqual(verdicts['detector'], 'MISSING')
        self.assertEqual(verdicts['nav2'], 'MISSING')
        self.assertTrue(os.path.exists(os.path.join(run_dir, 'parity.md')))
        drive = self.arc('parity', '--drive', timeout=120)
        self.assertIn('Driving the Sentry', drive.stdout)
        with open(os.path.join(self.state, 'drove')) as handle:
            self.assertIn('--mode mcu --max-linear 0.2', handle.read())

    def test_refuses_to_start_beside_the_fallback_simulator(self):
        open(os.path.join(self.state, 'legacy_running'), 'w').close()
        up = self.arc('up', os.path.join(paths.SCENARIOS_DIR, 'sentry_solo.yaml'), '--headless',
                      '--detach')
        self.assertEqual(up.returncode, 1)
        self.assertIn('ultraviolet-sentry-sim', up.stdout)
        self.assertFalse(os.path.exists(os.path.join(self.state, 'args')))

    def test_ctrl_c_in_the_foreground_stops_everything(self):
        import signal
        proc = subprocess.Popen(
            [os.path.join(paths.REPO_ROOT, 'arc'), 'up',
             os.path.join(paths.SCENARIOS_DIR, 'sentry_solo.yaml'), '--headless'],
            env=self.env, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT, text=True)
        out = ''
        deadline = time.time() + 60
        while 'Press Ctrl+C' not in out and time.time() < deadline:
            out += proc.stdout.readline()
        self.assertIn('Press Ctrl+C', out)
        self.assertTrue(os.path.exists(os.path.join(self.state, 'running')))
        proc.send_signal(signal.SIGINT)
        out += proc.communicate(timeout=60)[0]
        self.assertEqual(proc.returncode, 0, out)
        self.assertIn('Stopped.', out)
        self.assertFalse(os.path.exists(os.path.join(self.state, 'running')))
        self.assertEqual(self.run_json()['state'], 'stopped')

    def test_interrupt_while_starting_stops_everything(self):
        """Ctrl+C or a closed terminal during the readiness gates must not leave
        the world running with its run recorded as 'starting'."""
        import signal
        for sig in (signal.SIGINT, signal.SIGHUP):
            with self.subTest(signal=sig.name):
                with open(os.path.join(self.state, 'hang_gate'), 'w') as handle:
                    handle.write('/robot/odometry nav_msgs')
                proc = subprocess.Popen(
                    [os.path.join(paths.REPO_ROOT, 'arc'), 'up',
                     os.path.join(paths.SCENARIOS_DIR, 'sentry_solo.yaml'), '--headless'],
                    env=self.env, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT, text=True)
                out = ''
                deadline = time.time() + 60
                while not re.search(r'topics\s+ok', out) and time.time() < deadline:
                    out += proc.stdout.readline()
                self.assertRegex(out, r'topics\s+ok')
                self.assertTrue(os.path.exists(os.path.join(self.state, 'running')))
                proc.send_signal(sig)
                out += proc.communicate(timeout=60)[0]
                self.assertIn('Stopped.', out)
                self.assertEqual(proc.returncode, 130, out)
                self.assertFalse(os.path.exists(os.path.join(self.state, 'running')))
                self.assertEqual(self.run_json()['state'], 'stopped')
                os.unlink(os.path.join(self.state, 'hang_gate'))

    def test_failed_gate_cleans_up(self):
        with open(os.path.join(self.state, 'fail_gate'), 'w') as handle:
            handle.write('/odin1/cloud_raw sensor_msgs')
        up = self.arc('up', os.path.join(paths.SCENARIOS_DIR, 'sentry_solo.yaml'), '--headless',
                      '--detach')
        self.assertEqual(up.returncode, 1)
        self.assertIn('gate lidar failed', up.stdout)
        self.assertFalse(os.path.exists(os.path.join(self.state, 'running')))
        self.assertEqual(self.run_json()['state'], 'stopped')

    def test_driver_mismatch_is_explained_before_anything_starts(self):
        with open(self.env['ARC_NVIDIA_SMI_BIN'], 'w') as handle:
            handle.write('#!/usr/bin/env bash\n'
                         'echo "Failed to initialize NVML: Driver/library version mismatch"\n'
                         'exit 18\n')
        up = self.arc('up', os.path.join(paths.SCENARIOS_DIR, 'sentry_solo.yaml'), '--headless')
        self.assertEqual(up.returncode, 1)
        self.assertIn('until you reboot', up.stdout)
        self.assertFalse(os.path.exists(os.path.join(self.state, 'docker.log')))

    def _needs_sudo(self, cached=True, background_denied=False):
        for name, on in (('needs_sudo', True), ('sudo_cached', cached),
                         ('background_denied', background_denied)):
            if on:
                open(os.path.join(self.state, name), 'w').close()

    def test_sudo_docker_verified_then_started(self):
        self._needs_sudo()
        up = self.arc('up', os.path.join(paths.SCENARIOS_DIR, 'sentry_solo.yaml'), '--headless',
                      '--detach')
        self.assertEqual(up.returncode, 0, up.stdout)
        self.assertIn('sudo login verified for background use', up.stdout)
        self.assertIn('READY', up.stdout)
        with open(os.path.join(self.state, 'sudo.log')) as handle:
            calls = handle.read()
        self.assertRegex(calls, r'sudo -n env \S*fake-docker info')    # the background probe
        for line in calls.splitlines():                      # arc never lets sudo prompt
            self.assertRegex(line, r'^sudo (-n |-v$)', line)
        self.assertEqual(self.arc('down').returncode, 0)

    def test_sudo_that_would_fail_in_the_background_starts_nothing(self):
        self._needs_sudo(background_denied=True)
        up = self.arc('up', os.path.join(paths.SCENARIOS_DIR, 'sentry_solo.yaml'), '--headless',
                      '--detach')
        self.assertEqual(up.returncode, 1)
        self.assertIn('cannot ask for a password', up.stdout)
        self.assertIn('a terminal is required', up.stdout)
        self.assertIn('same terminal', up.stdout)
        self.assertIn('Nothing was started', up.stdout)
        self.assertFalse(os.path.exists(os.path.join(self.state, 'args')))     # no simulator
        self.assertFalse(os.path.exists(os.path.join(self.tmp, 'runs', 'current')))

    def test_sudo_without_a_terminal_or_login_stops_before_anything(self):
        self._needs_sudo(cached=False)
        up = self.arc('up', os.path.join(paths.SCENARIOS_DIR, 'sentry_solo.yaml'), '--headless')
        self.assertEqual(up.returncode, 1)
        self.assertIn('not running in a terminal', up.stdout)
        self.assertFalse(os.path.exists(os.path.join(self.state, 'args')))

    def test_invalid_scenario_starts_nothing(self):
        bad = os.path.join(self.tmp, 'bad.yaml')
        with open(bad, 'w') as handle:
            handle.write('schema: arc-scenario/1\nname: x\n')
        up = self.arc('up', bad)
        self.assertEqual(up.returncode, 1)
        self.assertIn('Invalid scenario', up.stdout)
        self.assertFalse(os.path.exists(os.path.join(self.state, 'docker.log')))


if __name__ == '__main__':
    unittest.main()
