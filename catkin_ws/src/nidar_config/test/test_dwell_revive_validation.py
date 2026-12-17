#!/usr/bin/env python3
"""29 Nov fix C: apply_mission_config.validate bounds the dwell revive."""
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
    return [e for e in amc.validate(cfg)[0] if 'dwell_revive' in e]


class DwellReviveValidation(unittest.TestCase):
    def test_shipped_clean(self):
        self.assertEqual(errs(CFG), [])

    def test_unbounded_max_rejected(self):
        c = copy.deepcopy(CFG)
        c['mission_bt']['dwell_revive_max'] = 50
        self.assertTrue(errs(c))

    def test_margin_past_the_return_reserve_rejected(self):
        c = copy.deepcopy(CFG)
        c['mission_bt']['dwell_revive_margin_s'] = 5000.0
        self.assertTrue(errs(c))

    def test_gate_above_completion_gate_rejected(self):
        c = copy.deepcopy(CFG)
        c['mission_bt']['dwell_revive_coverage_pct'] = 99.0
        self.assertTrue(errs(c))


if __name__ == '__main__':
    unittest.main()
