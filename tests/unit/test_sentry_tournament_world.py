"""The ARC 2027 Sentry Tournament field (worlds/arc_sentry_tournament.sdf) against the
ARCC Season 2 Events Manual v1.0 layout, and its registration. No simulator needed.
"""
import ast
import math
import os
import re
import sys
import unittest
import xml.etree.ElementTree as ET

from arc_sim import launcher, paths, scenario
from arc_sim.backends import gazebo
from arc_sim.sources import field_geometry, sentry_dims

WORLD = 'arc_2027_sentry_tournament'
SDF = os.path.join(paths.SIMULATION_DIR, 'sentry_sim', 'worlds', 'arc_sentry_tournament.sdf')
SIM_LAUNCH = os.path.join(paths.SIMULATION_DIR, 'sentry_sim', 'launch', 'sim.launch.py')
FLOOR_TOP = 0.012
MM = 0.001
BUNKER_ENDS = {
    'bunker_left': ((-1.1, -0.35), (-0.5, 0.45)),
    'bunker_right': ((0.5, -0.45), (1.1, 0.35)),
}
# The Nav2 collision monitor stops the robot when any obstacle is inside the robot's 0.41 m
# footprint grown by 0.02 m padding and a 0.10 m margin (controls_odin1_nav shanghai_sentry.yaml):
# about 0.53 m at the polygon's corners. The cover poses keep out of it.
STOP_ZONE = 0.53


def boxes():
    return {b.name: b for b in field_geometry.structural_boxes(SDF)}


def footprint_radius():
    dims = sentry_dims.load()
    return math.hypot(dims['armor_len'] / 2, dims['armor_wid'] / 2)


def distance_to_box(point, box):
    """Plan-view distance from a point to a yawed box (0 inside it)."""
    dx, dy = point[0] - box.pos[0], point[1] - box.pos[1]
    c, s = math.cos(box.rpy[2]), math.sin(box.rpy[2])
    lx, ly = c * dx + s * dy, -s * dx + c * dy
    return math.hypot(max(abs(lx) - box.size[0] / 2, 0.0), max(abs(ly) - box.size[1] / 2, 0.0))


def zone(name):
    for visual in ET.parse(SDF).getroot().iter('visual'):
        if visual.get('name') == name + '_v':
            x, y = (float(v) for v in visual.findtext('pose').split()[:2])
            sx, sy, sz = (float(v) for v in visual.findtext('geometry/box/size').split())
            return x, y, sx, sy, sz, visual
    raise AssertionError(f'{name} is not in the world')


def launch_constant(name):
    with open(SIM_LAUNCH, encoding='utf-8') as handle:
        for node in ast.parse(handle.read()).body:
            if isinstance(node, ast.Assign) and any(getattr(t, 'id', None) == name for t in node.targets):
                return eval(compile(ast.Expression(node.value), SIM_LAUNCH, 'eval'),  # noqa: S307
                            {'__builtins__': {}, 'math': math})
    raise AssertionError(f'{name} is not in sim.launch.py')


class Field(unittest.TestCase):
    def test_world_name_matches_the_file(self):
        self.assertEqual(ET.parse(SDF).getroot().find('world').get('name'), 'arc_sentry_tournament')
        self.assertEqual(scenario.worlds()[WORLD]['gazebo_world'], 'arc_sentry_tournament')

    def test_floor_top_is_where_arc_arena_puts_it(self):
        floor = boxes()['floor']
        self.assertAlmostEqual(floor.pos[2] + floor.size[2] / 2, FLOOR_TOP, delta=MM)
        three_v_three = {b.name: b for b in field_geometry.structural_boxes()}['floor']
        self.assertAlmostEqual(three_v_three.pos[2] + three_v_three.size[2] / 2, FLOOR_TOP, delta=MM)

    def test_interior_is_five_by_five(self):
        b = boxes()
        inner = {'xp': b['perim_xp'].pos[0] - b['perim_xp'].size[0] / 2,
                 'xm': b['perim_xm'].pos[0] + b['perim_xm'].size[0] / 2,
                 'yp': b['perim_yp'].pos[1] - b['perim_yp'].size[1] / 2,
                 'ym': b['perim_ym'].pos[1] + b['perim_ym'].size[1] / 2}
        self.assertAlmostEqual(inner['xp'] - inner['xm'], 5.0, delta=MM)
        self.assertAlmostEqual(inner['yp'] - inner['ym'], 5.0, delta=MM)
        for value, expected in ((inner['xp'], 2.5), (inner['xm'], -2.5), (inner['yp'], 2.5), (inner['ym'], -2.5)):
            self.assertAlmostEqual(value, expected, delta=MM)

    def test_walls_are_thin_and_half_a_metre_above_the_floor(self):
        for name in ('perim_xp', 'perim_xm', 'perim_yp', 'perim_ym'):
            wall = boxes()[name]
            with self.subTest(name):
                self.assertAlmostEqual(min(wall.size[:2]), 0.1, delta=MM)
                self.assertAlmostEqual(wall.pos[2] + wall.size[2] / 2 - FLOOR_TOP, 0.5, delta=MM)
                self.assertLessEqual(wall.pos[2] - wall.size[2] / 2, FLOOR_TOP)

    def test_walls_close_the_corners(self):
        b = boxes()
        # The x walls span the y walls' ends, so there is no gap at any corner.
        self.assertGreaterEqual(b['perim_xp'].size[1] / 2, 2.5 + b['perim_yp'].size[1] - MM)
        self.assertGreaterEqual(b['perim_yp'].size[0] / 2, 2.5 - MM)

    def test_bunkers_are_the_right_size_on_the_floor(self):
        for name in BUNKER_ENDS:
            bunker = boxes()[name]
            with self.subTest(name):
                for got, want in zip(bunker.size, (1.0, 0.17, 0.422)):
                    self.assertAlmostEqual(got, want, delta=MM)
                self.assertAlmostEqual(bunker.pos[2] - bunker.size[2] / 2, FLOOR_TOP, delta=MM)
                self.assertEqual(bunker.rpy[:2], (0.0, 0.0))

    def test_bunker_ends_are_where_the_manual_puts_them(self):
        for name, ends in BUNKER_ENDS.items():
            bunker = boxes()[name]
            half = bunker.size[0] / 2
            c, s = math.cos(bunker.rpy[2]), math.sin(bunker.rpy[2])
            got = sorted([(bunker.pos[0] - half * c, bunker.pos[1] - half * s),
                          (bunker.pos[0] + half * c, bunker.pos[1] + half * s)])
            with self.subTest(name):
                for (gx, gy), (wx, wy) in zip(got, sorted(ends)):
                    self.assertAlmostEqual(gx, wx, delta=MM)
                    self.assertAlmostEqual(gy, wy, delta=MM)
                self.assertAlmostEqual(math.degrees(bunker.rpy[2]), 53.13, delta=0.01)

    def test_nothing_else_collides(self):
        self.assertEqual(sorted(boxes()), sorted(['floor', 'perim_xp', 'perim_xm', 'perim_yp', 'perim_ym',
                                                  'bunker_left', 'bunker_right']))

    def test_the_field_is_point_symmetric(self):
        listed = list(boxes().values())
        for box in listed:
            partner = [b for b in listed
                       if abs(b.pos[0] + box.pos[0]) < MM and abs(b.pos[1] + box.pos[1]) < MM
                       and abs(b.pos[2] - box.pos[2]) < MM
                       and all(abs(p - q) < MM for p, q in zip(b.size, box.size))
                       # A box turned by pi is the same box.
                       and abs(math.remainder(b.rpy[2] - box.rpy[2], math.pi)) < 1e-4]
            with self.subTest(box.name):
                self.assertEqual(len(partner), 1, box.name)
        red, blue = zone('zone_red'), zone('zone_blue')
        self.assertEqual((red[0], red[1]), (-blue[0], -blue[1]))
        self.assertEqual(red[2:5], blue[2:5])

    def test_starting_zones_are_one_metre_floor_markings(self):
        for name, x_range, y_range in (('zone_red', (-2.5, -1.5), (1.5, 2.5)),
                                       ('zone_blue', (1.5, 2.5), (-2.5, -1.5))):
            x, y, sx, sy, sz, visual = zone(name)
            with self.subTest(name):
                self.assertAlmostEqual(x - sx / 2, x_range[0], delta=MM)
                self.assertAlmostEqual(x + sx / 2, x_range[1], delta=MM)
                self.assertAlmostEqual(y - sy / 2, y_range[0], delta=MM)
                self.assertAlmostEqual(y + sy / 2, y_range[1], delta=MM)
                self.assertLessEqual(sz, 0.005)
                bottom = float(visual.findtext('pose').split()[2]) - sz / 2
                self.assertAlmostEqual(bottom, FLOOR_TOP, delta=MM)
        self.assertNotIn('zone_red', boxes())      # visual only


class Spawns(unittest.TestCase):
    def spawns(self):
        return scenario.worlds()[WORLD]['spawns']

    def test_every_spawn_fits_inside_the_field(self):
        r = footprint_radius()
        self.assertAlmostEqual(r, 0.41, delta=0.001)
        for name, pose in self.spawns().items():
            with self.subTest(name):
                self.assertGreaterEqual(2.5 - max(abs(pose['x']), abs(pose['y'])), r)

    def test_every_spawn_is_clear_of_the_bunkers(self):
        r = footprint_radius()
        for name, pose in self.spawns().items():
            for bunker in BUNKER_ENDS:
                with self.subTest(spawn=name, bunker=bunker):
                    self.assertGreaterEqual(distance_to_box((pose['x'], pose['y']), boxes()[bunker]), r)

    def test_cover_is_behind_its_bunker_and_outside_the_stop_zone(self):
        for name, bunker, enemy in (('red_cover', 'bunker_left', 'blue_start'),
                                    ('blue_cover', 'bunker_right', 'red_start')):
            pose, them = self.spawns()[name], self.spawns()[enemy]
            with self.subTest(name):
                self.assertGreaterEqual(distance_to_box((pose['x'], pose['y']), boxes()[bunker]), STOP_ZONE)
                # The line from the other Starting Zone to the cover pose crosses the bunker.
                steps = [((them['x'] + (pose['x'] - them['x']) * t / 200),
                          (them['y'] + (pose['y'] - them['y']) * t / 200)) for t in range(201)]
                self.assertTrue(any(distance_to_box(p, boxes()[bunker]) == 0 for p in steps))

    def test_starts_are_in_their_starting_zones(self):
        for spawn, name in (('red_start', 'zone_red'), ('blue_start', 'zone_blue')):
            x, y, sx, sy, _, _ = zone(name)
            pose = self.spawns()[spawn]
            with self.subTest(spawn):
                self.assertLessEqual(abs(pose['x'] - x), sx / 2)
                self.assertLessEqual(abs(pose['y'] - y), sy / 2)

    def test_the_spawns_are_point_symmetric(self):
        s = self.spawns()
        for red, blue in (('red_start', 'blue_start'), ('red_cover', 'blue_cover')):
            with self.subTest(red):
                self.assertAlmostEqual(s[red]['x'], -s[blue]['x'])
                self.assertAlmostEqual(s[red]['y'], -s[blue]['y'])
                self.assertAlmostEqual(math.remainder(s[red]['yaw'] + math.pi - s[blue]['yaw'], 2 * math.pi), 0,
                                       delta=1e-5)

    def test_the_launch_starts_are_the_named_spawns(self):
        """start:=red | blue on this world spawns where worlds.yaml says red_start / blue_start are."""
        poses = launch_constant('WORLD_START_POSES')['arc_sentry_tournament']
        for team in ('red', 'blue'):
            spawn = self.spawns()[team + '_start']
            with self.subTest(team):
                for got, want in zip(poses[team], (spawn['x'], spawn['y'], spawn['yaw'])):
                    self.assertAlmostEqual(got, want, delta=1e-5)
                self.assertEqual(gazebo.NAMED_STARTS[(WORLD, team + '_start')], team)
        # The 3v3 starts are untouched.
        self.assertEqual(launch_constant('START_POSES')['red'], (-5.25, 0.0, 0.0))


class Registration(unittest.TestCase):
    def duel(self):
        return scenario.load(os.path.join(paths.SCENARIOS_DIR, 'sentry_tournament_duel.yaml'))

    def test_the_duel_is_valid_and_runnable(self):
        duel = self.duel()
        self.assertEqual(duel['world'], WORLD)
        self.assertEqual(duel['category'], 'practice')
        self.assertEqual(gazebo.capability_errors(duel), [])
        sentry, = [r for r in duel['robots'] if r['type'] == 'sentry']
        opponent, = [r for r in duel['robots'] if r['type'] == 'opponent_4plate']
        self.assertEqual(sentry['spawn']['name'], 'red_start')
        blue = scenario.worlds()[WORLD]['spawns']['blue_start']
        self.assertEqual((opponent['spawn']['x'], opponent['spawn']['y']), (blue['x'], blue['y']))

    def test_the_starting_zones_cannot_see_each_others_plates(self):
        """Why the duel declares target_visibility: never. The ideal detector's own gate
        (geometry.detection_gate occlusion) on every heading of the opponent at blue_start."""
        import numpy as np
        sys.path.insert(0, os.path.join(paths.SIMULATION_DIR, 'sentry_autoaim_sim'))
        from sentry_autoaim_sim import geometry
        from sentry_autoaim_sim.target_model import light_bar_keypoints
        keypoints = light_bar_keypoints(os.path.join(paths.SIMULATION_DIR, 'sentry_sim', 'models',
                                                     'armor_plate', 'model.sdf'))
        boxes = geometry.world_collision_boxes(SDF)
        start, enemy = scenario.worlds()[WORLD]['spawns']['red_start'], (2.0, -2.0)
        camera = np.array([start['x'] + 0.05 * math.cos(start['yaw']),
                           start['y'] + 0.05 * math.sin(start['yaw']), 0.554])
        visible = []
        for degrees in range(0, 360, 5):
            for k in range(4):
                a = math.radians(degrees) + k * math.pi / 2
                normal = np.array([math.cos(a), math.sin(a), 0.0])
                lateral = np.array([-math.sin(a), math.cos(a), 0.0])
                centre = np.array([enemy[0], enemy[1], 0.192]) + 0.26 * normal
                to_camera = camera - centre
                if np.dot(normal, to_camera / np.linalg.norm(to_camera)) <= math.cos(math.radians(75)):
                    continue
                points = [centre + lateral * p[0] + np.array([0, 0, p[1]]) for p in keypoints]
                if all(geometry.segment_blocker(boxes, camera, p) is None for p in points):
                    visible.append(degrees)
        self.assertEqual(visible, [])
        self.assertEqual(self.duel()['run']['target_visibility'], 'never')

    def test_the_duel_launches_on_the_new_world(self):
        package, launch_file, args = gazebo.launch(self.duel(), 'RUN')
        self.assertEqual((package, launch_file), ('sentry_autoaim_sim', 'combined_sim.launch.py'))
        for expected in ('world:=arc_sentry_tournament', 'team:=red', 'start:=red',
                         'target_offset_x:=2', 'target_offset_y:=-2'):
            self.assertIn(expected, args)

    def test_the_dashboard_lists_it_for_developers_only(self):
        listed = {s['file']: s for s in launcher.list_scenarios()}
        item = listed['sentry_tournament_duel.yaml']
        self.assertTrue(item['runnable'], item['problems'])
        with open(os.path.join(paths.REPO_ROOT, 'arc_sim', 'launcher.html'), encoding='utf-8') as handle:
            operator = re.search(r'const OPERATOR_SCENARIOS = new Set\((\[.*?\])\)', handle.read()).group(1)
        self.assertNotIn('sentry_tournament_duel', operator)

    def test_the_3v3_field_stays_the_default(self):
        self.assertEqual(launcher.scene.__defaults__, ('arc_2026_3v3',))
        self.assertEqual(launch_constant('START_POSES')['blue'], (5.25, 0.0, math.pi))
        with open(SIM_LAUNCH, encoding='utf-8') as handle:
            self.assertIn("EnvironmentVariable('ARENA_VARIANT', default_value='arc_arena')", handle.read())

    def test_the_tactical_map_is_the_field(self):
        scene = launcher.scene(WORLD)
        self.assertEqual(scene['bounds'], {'xmin': -2.7, 'xmax': 2.7, 'ymin': -2.7, 'ymax': 2.7})
        kinds = {b['name']: b['kind'] for b in scene['boxes']}
        self.assertEqual(kinds, {'perim_xp': 'perimeter', 'perim_xm': 'perimeter', 'perim_yp': 'perimeter',
                                 'perim_ym': 'perimeter', 'bunker_left': 'obstacle', 'bunker_right': 'obstacle'})
        self.assertEqual([m['name'] for m in scene['markings']], ['zone_red', 'zone_blue'])
        self.assertEqual({z['name'] for z in scene['zones']}, set(scenario.worlds()[WORLD]['spawns']))
        # The 12 x 8 m arenas keep the page's fixed frame.
        self.assertNotIn('bounds', launcher.scene())
        self.assertNotIn('bounds', launcher.scene('test_arena'))


if __name__ == '__main__':
    unittest.main()
