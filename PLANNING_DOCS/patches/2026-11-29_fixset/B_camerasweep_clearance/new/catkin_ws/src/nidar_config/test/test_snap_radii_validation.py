#!/usr/bin/env python3
"""29 Nov fix B: apply_mission_config.validate rejects camera_search snap radii the plan_home
service would clamp (repeating the failing request) and any min_clear_m below 0.45."""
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
    return [e for e in amc.validate(cfg)[0] if 'camera_search' in e or 'min_clear_m' in e]


class SnapRadii(unittest.TestCase):
    def test_shipped_is_clean(self):
        self.assertEqual(errs(CFG), [])

    def test_descending_rejected(self):
        c = copy.deepcopy(CFG)
        c['camera_search']['goal_snap_radii_m'] = [1.5, 0.9]
        self.assertTrue(any('ascending' in e for e in errs(c)))

    def test_over_service_cap_rejected(self):
        c = copy.deepcopy(CFG)
        c['return']['planner']['max_goal_tolerance_m'] = 0.6
        self.assertTrue(any('exceeds' in e for e in errs(c)))

    def test_lowered_min_clear_rejected(self):
        c = copy.deepcopy(CFG)
        c['return']['planner']['min_clear_m'] = 0.3
        self.assertTrue(any('min_clear_m' in e for e in errs(c)))


if __name__ == '__main__':
    unittest.main()
