#!/usr/bin/env python3
"""Survivor placement rules (2026-11-28 survivor_rca fix 1): >= 0.25 m off the scoring grid lines
and the footprint disc clear of the walls. survivor_placement.py helpers + the generator hook.

    python3 -m unittest test_survivor_placement
"""
import copy
import importlib.util
import io
import os
import sys
import unittest
from contextlib import redirect_stdout

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPTS = os.path.join(HERE, '..', 'scripts')
sys.path.insert(0, SCRIPTS)
import survivor_placement as SP  # noqa: E402

spec = importlib.util.spec_from_file_location('amc', os.path.join(SCRIPTS, 'apply_mission_config.py'))
amc = importlib.util.module_from_spec(spec)
spec.loader.exec_module(amc)
CFG = yaml.safe_load(open(amc.CONFIG))['nidar']


def wall(x0, y0, x1, y1, z0=0.0, z1=2.4):
    """A vertical wall face as two triangles."""
    a, b, c, d = (x0, y0, z0), (x1, y1, z0), (x1, y1, z1), (x0, y0, z1)
    return [[a, b, c], [a, c, d]]


class GridLines(unittest.TestCase):
    def test_distance_to_nearest_line(self):
        self.assertAlmostEqual(SP.grid_line_distance(-6.0, -6.0, -7, -7, 2), 1.0)
        self.assertAlmostEqual(SP.grid_line_distance(3.727, -4.985, -7, -7, 2), 0.015, places=9)
        self.assertAlmostEqual(SP.grid_line_distance(-4.808, 2.0, -7, -7, 2), 0.192, places=9)
        self.assertAlmostEqual(SP.grid_line_distance(-5.0, 0.3, -7, -7, 2), 0.0)

    def test_cell(self):
        self.assertEqual(SP.grid_cell(3.727, -4.74, -7, -7, 2), (5, 1))
        self.assertEqual(SP.grid_cell(3.727, -4.985, -7, -7, 2), (5, 1))


class WallDistance(unittest.TestCase):
    def setUp(self):
        # two parallel walls x = 0 and x = 1 (a 1 m corridor), plus a floor slab and a ceiling
        tris = wall(0, -5, 0, 5) + wall(1, -5, 1, 5)
        tris += [[(-1, -5, 0), (2, -5, 0), (2, 5, 0)], [(-1, -5, 3), (2, -5, 3), (2, 5, 3)]]
        self.T2 = SP.wall_triangles_2d(np.array(tris, float), 0.0)

    def test_band_drops_floor_and_ceiling(self):
        self.assertEqual(len(self.T2), 4)

    def test_corridor_centre(self):
        self.assertAlmostEqual(SP.wall_distance(0.5, 0.0, self.T2), 0.5)
        self.assertAlmostEqual(SP.wall_distance(0.3, 2.0, self.T2), 0.3)

    def test_beyond_wall_end(self):
        self.assertAlmostEqual(SP.wall_distance(0.0, 6.0, self.T2), 1.0)

    def test_inside_projected_triangle_is_zero(self):
        T = SP.wall_triangles_2d(np.array([[(0, 0, 1.0), (2, 0, 1.0), (0, 2, 1.5)]]), 0.0)
        self.assertEqual(SP.wall_distance(0.5, 0.5, T), 0.0)

    def test_no_walls(self):
        self.assertEqual(SP.wall_distance(0, 0, np.zeros((0, 3, 2))), float('inf'))


class CheckPlacements(unittest.TestCase):
    def setUp(self):
        T2 = SP.wall_triangles_2d(np.array(wall(-6, -7, -6, 7) + wall(-5, -7, -5, 7), float), 0.0)
        self.dist = lambda x, y: SP.wall_distance(x, y, T2)

    def test_pass(self):
        rows, probs = SP.check_placements([{'name': 's', 'x': -5.5, 'y': -5.5}], -7, -7, 2,
                                          {'footprint_radius_m': 0.35}, self.dist)
        self.assertEqual(probs, [])
        self.assertAlmostEqual(rows[0]['grid_d'], 0.5)
        self.assertAlmostEqual(rows[0]['wall_d'], 0.5)

    def test_grid_line_fails(self):
        _, probs = SP.check_placements([{'name': 's', 'x': -5.5, 'y': -4.9}], -7, -7, 2, None, self.dist)
        self.assertEqual(len(probs), 1)
        self.assertIn('grid line', probs[0])

    def test_footprint_through_wall_fails(self):
        # 0.40 m from the wall: a 0.35 m disc leaves 0.05 m -> passes; 0.39 m -> fails
        _, ok = SP.check_placements([{'name': 's', 'x': -5.6, 'y': -5.5}], -7, -7, 2, None, self.dist)
        self.assertEqual(ok, [])
        _, bad = SP.check_placements([{'name': 's', 'x': -5.61, 'y': -5.5}], -7, -7, 2, None, self.dist)
        self.assertEqual(len(bad), 1)
        self.assertIn('footprint', bad[0])

    def test_radius_param_and_no_dist_fn(self):
        _, probs = SP.check_placements([{'name': 's', 'x': -5.5, 'y': -5.5}], -7, -7, 2,
                                       {'footprint_radius_m': 0.5}, self.dist)
        self.assertEqual(len(probs), 1)
        rows, probs = SP.check_placements([{'name': 's', 'x': -5.5, 'y': -5.5}], -7, -7, 2,
                                          {'footprint_radius_m': 0.5}, None)
        self.assertEqual(probs, [])
        self.assertIsNone(rows[0]['wall_d'])


class Maze15(unittest.TestCase):
    """The real maze15 walls (collision STL, ~0.1 s) and the configured placements."""

    @classmethod
    def setUpClass(cls):
        cls.arena = CFG['arenas']['maze15']
        cls.dist = staticmethod(SP.arena_entry_dist_fn('maze15', cls.arena))
        cls.sv = CFG['survivors']

    def check(self, placements):
        return SP.check_placements(placements, self.sv['grid_origin_x'], self.sv['grid_origin_y'],
                                   self.sv['grid_size'], self.sv.get('placement_check'), self.dist)

    def test_configured_placements_pass(self):
        rows, probs = self.check(self.arena['survivor_placements'])
        self.assertEqual(probs, [])
        self.assertEqual(len(rows), 6)
        for r in rows:
            self.assertGreaterEqual(r['grid_d'], 0.25)

    def test_footprint_radius_covers_mesh(self):
        # survivor_seated.dae at scale 0.9 reaches 0.345 m from its origin (measure_mesh.py)
        self.assertGreaterEqual(float(self.sv['placement_check']['footprint_radius_m']),
                                0.345 * float(self.sv['mesh_scale'][0]) / 0.9)

    def test_old_s3_fails(self):
        _, probs = self.check([{'name': 'survivor_3', 'x': 3.727, 'y': -4.985}])
        self.assertEqual(len(probs), 1)

    def test_wall_distance_matches_corridor(self):
        # S3's dead-end pocket: side walls ~0.46 m from the moved point
        self.assertAlmostEqual(self.dist(3.727, -4.74), 0.458, delta=0.02)


class GeneratorHook(unittest.TestCase):
    def test_configured_world_passes(self):
        arena = CFG['arenas']['maze15']
        with redirect_stdout(io.StringIO()) as out:
            amc.check_survivor_placements('maze15', arena, CFG['survivors'], arena['survivor_placements'])
        self.assertIn('[OK]', out.getvalue())

    def test_bad_placement_exits(self):
        arena = CFG['arenas']['maze15']
        bad = copy.deepcopy(arena['survivor_placements'])
        bad[2]['y'] = -4.985
        with redirect_stdout(io.StringIO()):
            with self.assertRaises(SystemExit):
                amc.check_survivor_placements('maze15', arena, CFG['survivors'], bad)

    def test_enforce_false_only_warns(self):
        arena = CFG['arenas']['maze15']
        sv = copy.deepcopy(CFG['survivors'])
        sv['placement_check']['enforce'] = False
        with redirect_stdout(io.StringIO()) as out:
            amc.check_survivor_placements('maze15', arena, sv, [{'name': 's', 'x': 3.727, 'y': -4.985}])
        self.assertIn('[WARN]', out.getvalue())


if __name__ == '__main__':
    unittest.main()
