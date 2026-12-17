#!/usr/bin/env python3
"""29 Nov fix F: apply_mission_config.validate bounds the return wall-hold escape."""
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
    return [e for e in amc.validate(cfg)[0] if 'stuck_' in e]


class EscapeValidation(unittest.TestCase):
    def test_shipped_clean_and_capped(self):
        mb = CFG['mission_bt']
        self.assertEqual(errs(CFG), [])
        self.assertLessEqual(mb['stuck_escape_speed'], 0.3)
        self.assertEqual(mb['stuck_hold_s'], 8.0)

    def test_speed_over_cap_rejected(self):
        c = copy.deepcopy(CFG)
        c['mission_bt']['stuck_escape_speed'] = 0.5
        self.assertTrue(errs(c))

    def test_short_hold_rejected(self):
        c = copy.deepcopy(CFG)
        c['mission_bt']['stuck_hold_s'] = 1.0
        self.assertTrue(errs(c))

    def test_unbounded_max_rejected(self):
        c = copy.deepcopy(CFG)
        c['mission_bt']['stuck_escape_max'] = 99
        self.assertTrue(errs(c))


if __name__ == '__main__':
    unittest.main()
