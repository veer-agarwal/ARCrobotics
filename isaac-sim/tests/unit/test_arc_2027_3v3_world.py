"""The ARC 2027 3v3 field (worlds/arc_2027_3v3.sdf) against the ARCC Season 2 Events Manual
v1.0 layout (docs/fields-2027.md), and its registration. No simulator needed.
"""
import ast
import importlib.util
import math
import os
import unittest
import xml.etree.ElementTree as ET

from arc_sim import launcher, paths, scenario
from arc_sim.backends import gazebo
from arc_sim.sources import field_geometry, sentry_dims

WORLD = 'arc_2027_3v3'
WORLDS_DIR = os.path.join(paths.SIMULATION_DIR, 'sentry_sim', 'worlds')
SDF = os.path.join(WORLDS_DIR, 'arc_2027_3v3.sdf')
GENERATOR = os.path.join(WORLDS_DIR, 'make_arc_2027_3v3.py')
SIM_LAUNCH = os.path.join(paths.SIMULATION_DIR, 'sentry_sim', 'launch', 'sim.launch.py')
FLOOR_TOP = 0.012
MM = 0.001


def boxes():
    return {b.name: b for b in field_geometry.all_boxes(SDF)}


def extent(box):
    """(xmin, xmax, ymin, ymax, bottom, top) of an unrotated box; heights above the floor top."""
    (x, y, z), (sx, sy, sz) = box.pos, box.size
    return (x - sx / 2, x + sx / 2, y - sy / 2, y + sy / 2, z - sz / 2 - FLOOR_TOP, z + sz / 2 - FLOOR_TOP)


def visual(name):
    for item in ET.parse(SDF).getroot().iter('visual'):
        if item.get('name') == name + '_v':
            return item
    raise AssertionError(f'{name} is not in the world')


def marking(name):
    item = visual(name)
    x, y, z = (float(v) for v in item.findtext('pose').split()[:3])
    sx, sy, sz = (float(v) for v in item.findtext('geometry/box/size').split())
    return (x - sx / 2, x + sx / 2, y - sy / 2, y + sy / 2, z - sz / 2 - FLOOR_TOP, z + sz / 2 - FLOOR_TOP)


def footprint_radius():
    dims = sentry_dims.load()
    return math.hypot(dims['armor_len'] / 2, dims['armor_wid'] / 2)


def distance_to_box(point, box):
    """Plan-view distance from a point to an unrotated box (0 inside it)."""
    return math.hypot(max(abs(point[0] - box.pos[0]) - box.size[0] / 2, 0.0),
                      max(abs(point[1] - box.pos[1]) - box.size[1] / 2, 0.0))


def launch_constant(name):
    with open(SIM_LAUNCH, encoding='utf-8') as handle:
        for node in ast.parse(handle.read()).body:
            if isinstance(node, ast.Assign) and any(getattr(t, 'id', None) == name for t in node.targets):
                return eval(compile(ast.Expression(node.value), SIM_LAUNCH, 'eval'),  # noqa: S307
                            {'__builtins__': {}, 'math': math})
    raise AssertionError(f'{name} is not in sim.launch.py')


class Case(unittest.TestCase):
    def assertExtent(self, got, want, delta=MM):
        for g, w in zip(got, want):
            if w is not None:
                self.assertAlmostEqual(g, w, delta=delta)


class Generated(unittest.TestCase):
    def test_the_file_is_what_the_generator_writes(self):
        spec = importlib.util.spec_from_file_location('make_arc_2027_3v3', GENERATOR)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        with open(SDF, encoding='utf-8') as handle:
            self.assertEqual(handle.read(), module.render(), 'run make_arc_2027_3v3.py')

    def test_names_are_unique_and_every_collision_is_a_box(self):
        link = ET.parse(SDF).getroot().find('.//model/link')
        for kind in ('visual', 'collision'):
            names = [e.get('name') for e in link.findall(kind)]
            self.assertEqual(len(names), len(set(names)), kind)
        for collision in link.findall('collision'):
            self.assertIsNotNone(collision.find('geometry/box/size'), collision.get('name'))
        self.assertEqual(len(ET.parse(SDF).getroot().findall('.//model')), 1)
        self.assertEqual(ET.parse(SDF).getroot().findtext('.//model/static'), 'true')


class Base(Case):
    def test_world_name_matches_the_file(self):
        self.assertEqual(ET.parse(SDF).getroot().find('world').get('name'), 'arc_2027_3v3')
        self.assertEqual(scenario.worlds()[WORLD]['gazebo_world'], 'arc_2027_3v3')

    def test_same_physics_and_systems_as_the_other_fields(self):
        def setup(path):
            world = ET.parse(path).getroot().find('world')
            return ([(p.get('filename'), p.get('name')) for p in world.findall('plugin')],
                    ET.tostring(world.find('physics')), world.findtext('gravity'))
        self.assertEqual(setup(SDF), setup(os.path.join(WORLDS_DIR, 'arc_sentry_tournament.sdf')))
        self.assertEqual(setup(SDF), setup(os.path.join(WORLDS_DIR, 'arc_arena.sdf')))

    def test_floor_top_is_where_the_other_fields_put_it(self):
        self.assertAlmostEqual(extent(boxes()['floor'])[5], 0.0, delta=MM)
        other = {b.name: b for b in field_geometry.structural_boxes()}['floor']
        self.assertEqual(boxes()['floor'].pos, other.pos)
        self.assertEqual(boxes()['floor'].size, other.size)

    def test_interior_is_twelve_by_eight(self):
        b = boxes()
        self.assertAlmostEqual(extent(b['perim_xm'])[1], -6.0, delta=MM)
        self.assertAlmostEqual(extent(b['perim_xp'])[0], 6.0, delta=MM)
        self.assertAlmostEqual(extent(b['perim_ym'])[3], -4.0, delta=MM)
        self.assertAlmostEqual(extent(b['perim_yp'])[2], 4.0, delta=MM)

    def test_walls_are_half_a_metre_tall_and_close_the_corners(self):
        b = boxes()
        for name in ('perim_xp', 'perim_xm', 'perim_yp', 'perim_ym'):
            with self.subTest(name):
                self.assertAlmostEqual(min(b[name].size[:2]), 0.1, delta=MM)
                self.assertAlmostEqual(extent(b[name])[5], 0.5, delta=MM)
                self.assertLessEqual(extent(b[name])[4], 0.0)
        self.assertGreaterEqual(b['perim_xp'].size[1] / 2, 4.0 + b['perim_yp'].size[1] - MM)
        self.assertGreaterEqual(b['perim_yp'].size[0] / 2, 6.0 - MM)

    def test_starting_zones_are_floor_markings_in_the_resupply_corners(self):
        self.assertExtent(marking('zone_red'), (-6.0, -4.5, -4.0, -2.0, 0.0, None))
        self.assertExtent(marking('zone_blue'), (4.5, 6.0, -4.0, -2.0, 0.0, None))
        self.assertLessEqual(marking('zone_red')[5], 0.005)
        self.assertNotIn('zone_red', boxes())      # visual only
        self.assertNotIn('zone_blue', boxes())

    def test_central_wall_is_a_base_with_a_tall_panel(self):
        b = boxes()
        # Figure 3-3: the 3000 dimension is the base, the 2559 dimension the panel, 1406 the top.
        self.assertExtent(extent(b['central_base']), (-0.085, 0.085, -1.6, 1.4, 0.0, 0.422))
        panel = extent(b['central_panel'])
        self.assertAlmostEqual(panel[3] - panel[2], 2.559, delta=MM)
        self.assertAlmostEqual((panel[2] + panel[3]) / 2, -0.1, delta=MM)      # centred on the base
        self.assertExtent(panel, (None, None, None, None, 0.422, 1.406))
        self.assertAlmostEqual(b['central_panel'].pos[0], 0.0)
        self.assertLess(b['central_panel'].size[0], b['central_base'].size[0])
        # 0.6 m is left between the wall and the Central High Ground's edge at y = 2.0.
        self.assertAlmostEqual(2.0 - extent(b['central_base'])[3], 0.6, delta=MM)

    def test_side_walls_run_two_metres_in_from_the_perimeter(self):
        b = boxes()
        self.assertExtent(extent(b['side_wall_red']), (-6.0, -4.0, -0.085, 0.085, 0.0, 0.422))
        self.assertExtent(extent(b['side_wall_blue']), (4.0, 6.0, -0.085, 0.085, 0.0, 0.422))


class Symmetry(unittest.TestCase):
    def test_the_field_is_mirrored_about_the_centre_line(self):
        listed = field_geometry.all_boxes(SDF)
        for box in listed:
            twins = [b for b in listed
                     if abs(b.pos[0] + box.pos[0]) < MM and abs(b.pos[1] - box.pos[1]) < MM
                     and abs(b.pos[2] - box.pos[2]) < MM
                     and all(abs(p - q) < MM for p, q in zip(b.size, box.size))
                     and abs(b.rpy[1] + box.rpy[1]) < 1e-6]
            with self.subTest(box.name):
                self.assertEqual(len(twins), 1, box.name)
                if '_red' in box.name:
                    self.assertEqual(twins[0].name, box.name.replace('_red', '_blue'))
                    self.assertLess(box.pos[0], 0.0)


class Spawns(unittest.TestCase):
    def spawns(self):
        return scenario.worlds()[WORLD]['spawns']

    def obstacles(self):
        return [b for b in field_geometry.structural_boxes(SDF) if b.name != 'floor']

    def test_every_spawn_is_clear_of_the_structure(self):
        r = footprint_radius()
        self.assertAlmostEqual(r, 0.41, delta=0.001)
        for name, pose in self.spawns().items():
            for box in self.obstacles():
                with self.subTest(spawn=name, box=box.name):
                    self.assertGreaterEqual(distance_to_box((pose['x'], pose['y']), box), r)

    def test_starts_are_the_starting_zone_centres_facing_the_field_centre(self):
        for spawn, zone in (('red_start', 'zone_red'), ('blue_start', 'zone_blue')):
            xmin, xmax, ymin, ymax, _, _ = marking(zone)
            pose = self.spawns()[spawn]
            with self.subTest(spawn):
                self.assertAlmostEqual(pose['x'], (xmin + xmax) / 2, delta=MM)
                self.assertAlmostEqual(pose['y'], (ymin + ymax) / 2, delta=MM)
                self.assertAlmostEqual(pose['yaw'], math.atan2(-pose['y'], -pose['x']), delta=1e-5)

    def test_field_poses_are_in_open_floor(self):
        for name in ('red_field', 'blue_field'):
            pose = self.spawns()[name]
            with self.subTest(name):
                self.assertGreaterEqual(min(distance_to_box((pose['x'], pose['y']), box)
                                            for box in self.obstacles()), 1.0)

    def test_the_spawns_are_mirrored(self):
        s = self.spawns()
        for red, blue in (('red_start', 'blue_start'), ('red_field', 'blue_field')):
            with self.subTest(red):
                self.assertAlmostEqual(s[red]['x'], -s[blue]['x'])
                self.assertAlmostEqual(s[red]['y'], s[blue]['y'])
                self.assertAlmostEqual(math.remainder(math.pi - s[red]['yaw'] - s[blue]['yaw'], 2 * math.pi), 0,
                                       delta=1e-5)

    def test_the_launch_starts_are_the_named_spawns(self):
        """start:=red | blue on this world spawns where worlds.yaml says red_start / blue_start are."""
        poses = launch_constant('WORLD_START_POSES')['arc_2027_3v3']
        for team in ('red', 'blue'):
            spawn = self.spawns()[team + '_start']
            with self.subTest(team):
                for got, want in zip(poses[team], (spawn['x'], spawn['y'], spawn['yaw'])):
                    self.assertAlmostEqual(got, want, delta=1e-5)
                self.assertEqual(gazebo.NAMED_STARTS[(WORLD, team + '_start')], team)

    def test_the_2026_start_would_stand_on_a_side_wall(self):
        """Why this world needs its own start poses."""
        self.assertEqual(distance_to_box(launch_constant('START_POSES')['red'][:2], boxes()['side_wall_red']), 0.0)


class Registration(unittest.TestCase):
    def test_the_other_worlds_are_untouched(self):
        self.assertEqual(launcher.scene.__defaults__, ('arc_2026_3v3',))
        self.assertEqual(scenario.worlds()['arc_2026_3v3']['gazebo_world'], 'arc_arena')
        self.assertEqual(launch_constant('START_POSES'), {'red': (-5.25, 0.0, 0.0), 'blue': (5.25, 0.0, math.pi)})
        self.assertEqual(launch_constant('WORLD_START_POSES')['arc_sentry_tournament']['red'][:2], (-2.0, 2.0))
        with open(SIM_LAUNCH, encoding='utf-8') as handle:
            self.assertIn("EnvironmentVariable('ARENA_VARIANT', default_value='arc_arena')", handle.read())

    def test_the_tactical_map_is_the_field(self):
        scene = launcher.scene(WORLD)
        for key, want in {'xmin': -6.2, 'xmax': 6.2, 'ymin': -4.2, 'ymax': 4.2}.items():
            self.assertAlmostEqual(scene['bounds'][key], want)
        kinds = {b['name']: b['kind'] for b in scene['boxes']}
        for name in ('perim_xp', 'perim_xm', 'perim_yp', 'perim_ym'):
            self.assertEqual(kinds[name], 'perimeter')
        for name in ('central_base', 'central_panel', 'side_wall_red', 'side_wall_blue'):
            self.assertEqual(kinds[name], 'obstacle')
        self.assertNotIn('floor', kinds)
        self.assertEqual([m['name'] for m in scene['markings']][:2], ['zone_red', 'zone_blue'])
        self.assertEqual({z['name'] for z in scene['zones']}, set(scenario.worlds()[WORLD]['spawns']))


if __name__ == '__main__':
    unittest.main()
