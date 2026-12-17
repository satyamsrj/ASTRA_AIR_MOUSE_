#!/usr/bin/env python3
"""29 Nov fix 1: apply_mission_config.validate bounds return.planner.corner_hold_accept_m."""
import copy
import os
import sys
import unittest

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'scripts'))
import apply_mission_config as amc  # noqa: E402

CFG = yaml.safe_load(open(os.path.join(HERE, '..', 'config', 'mission_config.yaml')))['nidar']


def errs(cfg):
    return [e for e in amc.validate(cfg)[0] if 'corner_hold' in e or 'corner_dwell' in e
            or 'held-corner' in e]


class HeldCornerValidation(unittest.TestCase):
    def test_shipped_clean(self):
        rp = CFG['return']['planner']
        self.assertEqual(errs(CFG), [])
        self.assertEqual(rp['corner_hold_accept_m'], 0.8)
        self.assertEqual(rp['min_clear_m'], 0.45)

    def test_radius_over_1m_rejected(self):
        c = copy.deepcopy(CFG)
        c['return']['planner']['corner_hold_accept_m'] = 1.5
        self.assertTrue(errs(c))

    def test_negative_rejected_zero_ok(self):
        c = copy.deepcopy(CFG)
        c['return']['planner']['corner_hold_accept_m'] = -0.1
        self.assertTrue(errs(c))
        c['return']['planner']['corner_hold_accept_m'] = 0.0
        self.assertEqual(errs(c), [])

    def test_lowered_min_clear_rejected(self):
        c = copy.deepcopy(CFG)
        c['return']['planner']['min_clear_m'] = 0.35
        self.assertTrue(errs(c))

    def test_short_dwell_rejected(self):
        c = copy.deepcopy(CFG)
        c['return']['planner']['corner_dwell_s'] = 0.2
        self.assertTrue(errs(c))


if __name__ == '__main__':
    unittest.main()
