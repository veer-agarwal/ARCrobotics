"""The Isaac contract against the live Gazebo bridge table."""
import os
import unittest

from arc_isaac import paths
from arc_isaac.ros import contract

try:
    import yaml
except ImportError:  # pragma: no cover
    yaml = None


def _norm(topic):
    return topic if topic.startswith('/') else '/' + topic


@unittest.skipIf(yaml is None, 'PyYAML is not installed')
class AgainstGazeboBridge(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with open(paths.source('gazebo_bridge'), encoding='utf-8') as handle:
            cls.bridge = {_norm(e['ros_topic_name']): e for e in yaml.safe_load(handle)}

    def test_same_set_of_topics(self):
        self.assertEqual(sorted(contract.by_name()), sorted(self.bridge))

    def test_types_and_directions_match(self):
        for topic in contract.TOPICS:
            with self.subTest(topic=topic.name):
                entry = self.bridge[topic.name]
                self.assertEqual(entry['ros_type_name'], topic.type)
                self.assertEqual(entry['direction'],
                                 contract.BRIDGE_DIRECTION[topic.direction])

    def test_cmd_vel_is_not_part_of_the_boundary(self):
        self.assertNotIn('/cmd_vel', self.bridge)
        self.assertNotIn('/cmd_vel', contract.by_name())


class Internal(unittest.TestCase):
    def test_no_duplicate_topics(self):
        names = [t.name for t in contract.TOPICS]
        self.assertEqual(len(names), len(set(names)))

    def test_status_values(self):
        for topic in contract.TOPICS:
            self.assertIn(topic.status, ('todo', 'done', 'verified'))

    def test_smoke_rates(self):
        self.assertEqual(contract.SMOKE_RATES, {
            '/odin1/cloud_raw': 15.0, '/odin1/imu': 200.0,
            '/robot/odometry': 50.0, '/joint_states': 100.0})

    def test_odin1_sample_grid(self):
        o = contract.ODIN1
        self.assertEqual(o['horizontal_samples'],
                         int(o['horizontal_fov_deg'] / o['angular_resolution_deg']))
        self.assertEqual(o['vertical_samples'],
                         int(o['vertical_fov_deg'] / o['angular_resolution_deg']))

    def test_isaac_tf_edges_are_a_subset_of_the_expected_tree(self):
        self.assertTrue(set(contract.ISAAC_TF_EDGES) <= set(contract.EXPECTED_TF_EDGES))

    def test_interfaces_document_lists_every_topic(self):
        with open(os.path.join(paths.REPO_ROOT, 'INTERFACES.md'), encoding='utf-8') as handle:
            text = handle.read()
        missing = [t.name for t in contract.TOPICS
                   if f'`{t.name}`' not in text
                   and not (t.name.startswith('/swerve/') and '/swerve/{fl,fr,rl,rr}/' in text)]
        self.assertEqual(missing, [])


if __name__ == '__main__':
    unittest.main()
