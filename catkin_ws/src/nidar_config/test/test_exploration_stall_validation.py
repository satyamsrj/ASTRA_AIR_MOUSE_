#!/usr/bin/env python3
"""29 Nov fix D: nidar.exploration_stall is present, sane, and validate() rejects values that
would shorten the 60 s hold-down or make the kino limits meaningless. Also checks the C++ policy
header keeps the defaults the yaml documents (60/120/240 s)."""
import copy
import os
import re
import sys
import unittest

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'scripts'))
import apply_mission_config as amc  # noqa: E402

CFG = yaml.safe_load(open(os.path.join(HERE, '..', 'config', 'mission_config.yaml')))['nidar']


def errs(cfg):
    return [e for e in amc.validate(cfg)[0] if 'exploration_stall' in e]


class StallConfig(unittest.TestCase):
    def test_shipped_values(self):
        es = CFG['exploration_stall']
        self.assertTrue(es['retire_escalate'])
        self.assertEqual(es['retire_cooldown_max_s'], 240.0)
        self.assertEqual((es['kino_fail_limit'], es['kino_fail_edge_limit']), (4, 2))
        self.assertEqual(errs(CFG), [])

    def test_max_below_flat_cooldown_rejected(self):
        c = copy.deepcopy(CFG)
        c['exploration_stall']['retire_cooldown_max_s'] = 30.0
        self.assertTrue(errs(c))

    def test_edge_limit_above_general_rejected(self):
        c = copy.deepcopy(CFG)
        c['exploration_stall']['kino_fail_edge_limit'] = 9
        self.assertTrue(errs(c))

    def test_zero_limit_rejected(self):
        c = copy.deepcopy(CFG)
        c['exploration_stall']['kino_fail_limit'] = 0
        self.assertTrue(errs(c))

    def test_cpp_defaults_match_yaml(self):
        src = os.path.join(HERE, '..', '..', 'fuel', 'fuel_planner', 'exploration_manager', 'src',
                           'fast_exploration_manager.cpp')
        txt = open(src).read()
        es = CFG['exploration_stall']
        self.assertIn('kino_fail_limit_ = %d;' % es['kino_fail_limit'], txt)
        self.assertIn('kino_fail_edge_limit_ = %d;' % es['kino_fail_edge_limit'], txt)
        self.assertIn('kino_edge_margin_ = %.1f;' % es['kino_edge_margin_m'], txt)
        fin = open(os.path.join(HERE, '..', '..', 'fuel', 'fuel_planner', 'active_perception', 'src',
                                'frontier_finder.cpp')).read()
        self.assertIn('double mx = %.1f, rad = %.1f;' % (es['retire_cooldown_max_s'],
                                                          es['retire_region_radius_m']), fin)


if __name__ == '__main__':
    unittest.main()
