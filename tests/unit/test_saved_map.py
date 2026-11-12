"""The saved Nav2 map and simulated Odin frame must remain one sealed pair."""
import os
import shutil
import tempfile
import unittest
from unittest import mock

import yaml

from arc_sim import paths, savedmap, scenario
from arc_sim.backends import gazebo


class SavedMapTest(unittest.TestCase):
    def setUp(self):
        self.root = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, self.root)
        self.runs = os.path.join(self.root, 'runs')
        os.makedirs(self.runs)
        self.patch = mock.patch.object(paths, 'RUNS_DIR', self.runs)
        self.patch.start()
        self.addCleanup(self.patch.stop)
        self.directory = savedmap.map_dir(os.path.join(self.runs, 'mapping'), 'arena')
        os.makedirs(self.directory)
        self.image = os.path.join(self.directory, 'nav2_map.pgm')
        with open(self.image, 'wb') as handle:
            handle.write(b'P5\n2 2\n255\n' + bytes([254, 205, 0, 254]))
        self.map = os.path.join(self.directory, savedmap.MAP_FILE)
        self.metadata = dict(image='nav2_map.pgm', mode='trinary', resolution=0.1,
                             origin=[-6.0, -4.0, 0.0], negate=0,
                             occupied_thresh=0.65, free_thresh=0.25)
        self._write_yaml()
        savedmap.write_simulated_odin_map(
            self.directory, {'x': -1.8, 'y': -1.5, 'yaw': 0.0})

    def _write_yaml(self):
        with open(self.map, 'w', encoding='utf-8') as handle:
            yaml.safe_dump(self.metadata, handle, sort_keys=False)

    def test_valid_pair_and_wrong_origin(self):
        self.assertEqual(savedmap.problems(self.map), [])
        self.metadata['origin'][0] += 1.0
        self._write_yaml()
        self.assertIn('origin', ' '.join(savedmap.problems(self.map)))

    def test_changed_occupancy_image_is_rejected(self):
        with open(self.image, 'ab') as handle:
            handle.write(b'changed')
        self.assertIn('image', ' '.join(savedmap.problems(self.map)))

    def test_save_command_uses_robot_thresholds_and_keeps_octomap(self):
        shell = savedmap.save_shell('/runs/R/maps/arena', 0.25, 0.65)
        self.assertIn('map_saver_cli -t /mapping/occupancy', shell)
        self.assertIn('--free 0.25 --occ 0.65', shell)
        self.assertIn('octomap_saver_node', shell)

    def test_navigation_launch_gets_the_paired_map(self):
        source = os.path.join(paths.SCENARIOS_DIR, 'jetson_autonomy.yaml')
        loaded = scenario.with_saved_map(scenario.load(source, 'nav'), self.map)
        self.assertEqual(gazebo.capability_errors(loaded), [])
        self.assertIn('saved_map:=' + savedmap.container_path(self.map),
                      ' '.join(gazebo.launch_args(loaded)))
        self.assertIn('Odin localized', [name for name, _, _ in gazebo.gates(loaded)])

    def test_mapping_mode_has_octomap_but_no_nav2_gate(self):
        source = os.path.join(paths.SCENARIOS_DIR, 'jetson_autonomy.yaml')
        loaded = scenario.load(source, 'nav')
        loaded['mapping_only'] = True
        self.assertIn('profile_mapping_only:=true', gazebo.launch_args(loaded))
        gates = [name for name, _, _ in gazebo.gates(loaded)]
        self.assertIn('autonomy map', gates)
        self.assertNotIn('Nav2 active', gates)
        self.assertIn('/mapping/occupancy', gazebo.required_topics(loaded))
        self.assertNotIn('/odin1/cloud_obstacles_host_time', gazebo.required_topics(loaded))
        self.assertEqual(gazebo.services(loaded, 'mapping'), {'early': [], 'late': []})

    def test_manual_mode_drops_a_configured_map(self):
        source = os.path.join(paths.SCENARIOS_DIR, 'jetson_autonomy.yaml')
        loaded = scenario.load(source, 'nav')
        loaded['robots'][0]['stack']['map'] = self.map
        manual = scenario.select_control_mode(loaded, 'manual')
        self.assertNotIn('map', manual['robots'][0]['stack'])


if __name__ == '__main__':
    unittest.main()
