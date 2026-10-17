"""The readers for the Gazebo arena and Sentry dimensions. No simulator, no ROS."""
import math
import unittest

from arc_sim.sources import field_geometry, sentry_dims

from ._deps import needs


@needs("controls_odin1_nav")
class FieldGeometry(unittest.TestCase):
    def test_structural_box_counts(self):
        self.assertEqual(len(field_geometry.structural_boxes()), 21)
        self.assertEqual(len(field_geometry.structural_boxes(subset='red_half')), 13)

    def test_tiles_markers_and_decals_are_dropped(self):
        names = [b.name for b in field_geometry.structural_boxes()]
        self.assertFalse([n for n in names if n.startswith(field_geometry.TILE_PREFIXES)])
        # They are in the world; structural_boxes() leaves them out on purpose.
        self.assertGreater(len(field_geometry.all_boxes()), 100)

    def test_long_barrier_pose(self):
        box = {b.name: b for b in field_geometry.structural_boxes()}['long_base_m']
        self.assertEqual(box.pos, (-3.665, -0.3085, 0.223))
        self.assertEqual(box.size, (0.17, 3.025, 0.422))
        # Near face, which is where a Sentry driving +X from the Red zone stops.
        self.assertAlmostEqual(box.pos[0] - box.size[0] / 2, -3.75)

    def test_floor_top_is_the_documented_datum(self):
        floor = {b.name: b for b in field_geometry.structural_boxes()}['floor']
        self.assertAlmostEqual(floor.pos[2] + floor.size[2] / 2, 0.012)

    def test_only_ramps_are_rotated_and_only_in_pitch(self):
        rotated = [b for b in field_geometry.structural_boxes() if b.is_rotated]
        self.assertEqual(sorted(b.name for b in rotated),
                         ['ramp_inner_blue', 'ramp_inner_red',
                          'ramp_outer_blue', 'ramp_outer_red'])
        for b in rotated:
            self.assertEqual((b.rpy[0], b.rpy[2]), (0.0, 0.0))
            self.assertAlmostEqual(abs(b.rpy[1]), 0.25933)

    def test_unknown_subset_is_rejected(self):
        with self.assertRaises(ValueError):
            field_geometry.structural_boxes(subset='blue_half')


@needs("controls_odin1_nav")
class SentryDims(unittest.TestCase):
    def setUp(self):
        self.d = sentry_dims.load()
        self.e = sentry_dims.derived(self.d)

    def test_envelope(self):
        self.assertEqual((self.d['armor_len'], self.d['armor_wid']), (0.58, 0.58))
        self.assertAlmostEqual(self.d['locbr_z_top'], 0.603)

    def test_body_mass_and_centre_of_mass(self):
        self.assertAlmostEqual(self.e['body_mass'], 15.0)
        self.assertAlmostEqual(self.e['body_com_z'], 0.188)

    def test_pitch_limits_follow_the_urdf_sign_convention(self):
        # Positive pitch is nose DOWN: lower is the up-tilt, upper the down-tilt.
        self.assertAlmostEqual(self.e['pitch_lower'], -math.radians(25))
        self.assertAlmostEqual(self.e['pitch_upper'], math.radians(28))

    def test_module_positions(self):
        self.assertEqual(self.e['module_positions'],
                         {'fl': (0.18, 0.18), 'fr': (0.18, -0.18),
                          'rl': (-0.18, 0.18), 'rr': (-0.18, -0.18)})

    def test_wheels_touch_the_ground_in_the_robot_frame(self):
        # scene.add_sentry relies on this to spawn the root at floor height.
        self.assertEqual(self.d['wheel_radius'], 0.065)


if __name__ == '__main__':
    unittest.main()
