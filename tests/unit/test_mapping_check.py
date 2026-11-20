"""Mapping verification must never start navigation or stop someone else's sim."""
import argparse
import os
import unittest
from contextlib import ExitStack
from unittest import mock

from arc_sim import cli, paths, scenario
from arc_sim.backends import gazebo


class MappingCheckTest(unittest.TestCase):
    def test_fixture_launch_is_mapping_only(self):
        loaded = scenario.load(os.path.join(paths.SCENARIOS_DIR, 'check_mapping.yaml'), 'configured')
        loaded.update(mapping_only=True, autonomy_profile='practice')
        self.assertEqual(gazebo.capability_errors(loaded), [])
        args = gazebo.launch_args(loaded)
        self.assertIn('profile_mapping_only:=true', args)
        self.assertIn('world:=mapping_threshold', args)
        self.assertEqual(gazebo.services(loaded, 'mapping'), {'early': [], 'late': []})
        self.assertIn('mapping.rviz', gazebo.view_shell(loaded, 'rviz', '/tmp/rviz.log'))

    def run_check(self, *, running=False, check_code=0, headless=True):
        with ExitStack() as stack:
            def patch(name, **kwargs):
                return stack.enter_context(mock.patch(name, **kwargs))
            patch('arc_sim.cli._interrupt_on_signals')
            patch('arc_sim.cli.docker.ensure_access', return_value=True)
            patch('arc_sim.cli.docker.command', return_value=['docker'])
            patch('arc_sim.cli._running', return_value=running)
            start = patch('arc_sim.cli.start', return_value=('/tmp/mapping-test', None))
            check = patch('arc_sim.cli._run', return_value=check_code)
            save = patch('arc_sim.cli._save_map', return_value='/tmp/maps')
            stop = patch('arc_sim.cli._stop')
            view = patch('arc_sim.cli.cmd_view', return_value=0)
            stack.enter_context(mock.patch.dict(os.environ, {'DISPLAY': ':1'}))
            args = argparse.Namespace(dry_run=False, headless=headless)
            if running or check_code:
                with self.assertRaises(cli.Abort):
                    cli._check_mapping(args)
            else:
                self.assertEqual(cli._check_mapping(args), 0)
            return start, check, save, stop, view

    def test_existing_instance_is_not_stopped(self):
        start, _, save, stop, _ = self.run_check(running=True)
        start.assert_not_called()
        save.assert_not_called()
        stop.assert_not_called()

    def test_failed_projection_stops_its_instance_without_saving(self):
        _, _, save, stop, _ = self.run_check(check_code=1)
        save.assert_not_called()
        stop.assert_called_once()

    def test_headless_saves_then_stops(self):
        start, check, save, stop, view = self.run_check()
        self.assertTrue(start.call_args.args[0]['mapping_only'])
        self.assertIn('check_mapping.py', str(check.call_args))
        save.assert_called_once()
        stop.assert_called_once()
        view.assert_not_called()

    def test_visual_opens_rviz_and_retains_instance(self):
        _, _, save, stop, view = self.run_check(headless=False)
        save.assert_called_once()
        view.assert_called_once()
        stop.assert_not_called()
