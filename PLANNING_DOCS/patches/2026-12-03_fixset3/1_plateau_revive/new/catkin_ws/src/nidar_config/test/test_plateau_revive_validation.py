#!/usr/bin/env python3
"""3 Dec coverage90 R2+R1: apply_mission_config.validate bounds the plateau revive."""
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
    return [e for e in amc.validate(cfg)[0] if 'plateau' in e]


def with_bt(**kw):
    c = copy.deepcopy(CFG)
    c['mission_bt'].update(kw)
    return c


class PlateauReviveValidation(unittest.TestCase):
    def test_shipped_clean_and_values(self):
        self.assertEqual(errs(CFG), [])
        self.assertEqual(CFG['exploration_completion']['min_coverage_pct'], 90.0)
        bt = CFG['mission_bt']
        self.assertEqual((bt['plateau_detect_pct'], bt['plateau_revive_max'], bt['plateau_fallback_s'],
                          bt['plateau_extend_cap_s'], bt['plateau_extend_no_start_s']),
                         (85.0, 1, 90.0, 240.0, 1200.0))
        self.assertEqual((CFG['mission']['clock_limit_s'], CFG['mission']['clock_return_margin_s']),
                         (1800.0, 300.0))

    def test_detect_above_floor_rejected(self):
        self.assertTrue(errs(with_bt(plateau_detect_pct=95.0)))

    def test_revive_max_unbounded_rejected(self):
        self.assertTrue(errs(with_bt(plateau_revive_max=9)))

    def test_fallback_under_window_rejected(self):
        self.assertTrue(errs(with_bt(plateau_fallback_s=10.0)))

    def test_cap_bounds_rejected(self):
        self.assertTrue(errs(with_bt(plateau_extend_cap_s=60.0)))
        self.assertTrue(errs(with_bt(plateau_extend_cap_s=900.0)))

    def test_extension_reaching_the_return_reserve_rejected(self):
        self.assertTrue(errs(with_bt(plateau_extend_no_start_s=1300.0)))
        self.assertTrue(errs(with_bt(plateau_extend_no_start_s=0.0)))

    def test_dwell_gate_still_tied_to_the_completion_floor(self):
        c = with_bt(dwell_revive_coverage_pct=90.0)
        self.assertTrue([e for e in amc.validate(c)[0] if 'dwell_revive_coverage_pct' in e])


if __name__ == '__main__':
    unittest.main()
