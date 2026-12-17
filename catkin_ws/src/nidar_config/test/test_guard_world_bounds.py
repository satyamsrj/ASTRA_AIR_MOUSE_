#!/usr/bin/env python3
"""Guard world envelope from the active arena (2026-11-27 strike fix F2, apply_mission_config.py
guard_world_bounds).

    python3 -m unittest test_guard_world_bounds
"""
import copy
import importlib.util
import os
import unittest

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location(
    'amc', os.path.join(HERE, '..', 'scripts', 'apply_mission_config.py'))
amc = importlib.util.module_from_spec(spec)
spec.loader.exec_module(amc)
CFG = yaml.safe_load(open(amc.CONFIG))['nidar']


def with_arena(name):
    c = copy.deepcopy(CFG)
    c['arena']['active'] = name
    return c


class GuardWorldBounds(unittest.TestCase):
    def test_maze15_inner_faces_entry_side_kept(self):
        b = amc.guard_world_bounds(with_arena('maze15'))
        self.assertEqual(b, {'x_min': -7.2, 'x_max': 7.2, 'y_min': -10.5, 'y_max': 7.2})

    def test_maze15_fence_keeps_props_off_outer_wall(self):
        """2026-11-28 (batch 6 run 7 strike): at the fence the prop circle stays >= 0.2 m off the
        outer-wall inner face on every non-entry side."""
        c = with_arena('maze15')
        b = amc.guard_world_bounds(c)
        ib = c['arenas']['maze15']['inner_bounds']
        m = c['guard']['boundary_margin']
        prop_r = 0.2435
        for k in ('x_min', 'x_max', 'y_max'):
            fence = b[k] + m if k.endswith('_min') else b[k] - m
            self.assertGreaterEqual(abs(ib[k] - fence) - prop_r, 0.2 - 1e-9, msg=k)

    def test_pad_inside_effective_envelope(self):
        b = amc.guard_world_bounds(CFG)
        m = CFG['guard']['boundary_margin']
        pad = CFG['launch_pad']['center']
        self.assertTrue(b['x_min'] + m <= pad['x'] <= b['x_max'] - m)
        self.assertTrue(b['y_min'] + m <= pad['y'] <= b['y_max'] - m)

    def test_arenas_without_inner_bounds_unchanged(self):
        mi = CFG['guard']['mission']
        for name, arena in CFG['arenas'].items():
            if 'inner_bounds' in arena:
                continue
            self.assertEqual(amc.guard_world_bounds(with_arena(name)),
                             {k: mi[k] for k in ('x_min', 'x_max', 'y_min', 'y_max')}, msg=name)

    def test_entry_side_only_widened(self):
        c = with_arena('maze15')
        c['launch_pad']['enabled'] = False             # pure bounds logic (no pad check)
        c['guard']['mission']['y_min'] = -7.0          # hand value tighter than the arena face
        self.assertEqual(amc.guard_world_bounds(c)['y_min'], -7.2)   # inset face (2026-11-28)
        c['arenas']['maze15']['entry']['wall'] = 'north'
        b = amc.guard_world_bounds(c)
        self.assertEqual((b['y_min'], b['y_max']), (-7.2, 7.25))   # inset faces; entry side keeps the wider hand value

    def test_pad_outside_raises(self):
        c = with_arena('maze15')
        c['arenas']['maze15']['entry']['wall'] = 'north'   # south side would then be the face -7.45
        with self.assertRaises(ValueError):
            amc.guard_world_bounds(c)                       # pad at y -8.5 outside

    def test_generated_guard_yaml_matches(self):
        g = yaml.safe_load(open(amc.GUARD_YAML))['flight_envelope_guard']
        b = amc.guard_world_bounds(CFG)
        for k, v in b.items():
            self.assertEqual(g['world_' + k], v, msg=k)


if __name__ == '__main__':
    unittest.main()
