#!/usr/bin/env python3
"""29 Nov fix 3: apply_mission_config.validate keeps the return-deadline policy bounded."""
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
    return [e for e in amc.validate(cfg)[0] if 'return_extend' in e]


class ReturnExtendValidation(unittest.TestCase):
    def test_shipped_values(self):
        mb = CFG['mission_bt']
        self.assertEqual(errs(CFG), [])
        self.assertEqual((mb['return_extend_s'], mb['return_extend_min_m'],
                          mb['return_extend_progress_m']), (60.0, 0.5, 1.0))
        self.assertEqual(mb['clock_limit_s'] if 'clock_limit_s' in mb else 1800.0, 1800.0)

    def test_min_m_1_is_allowed_as_a_rollback_negative_is_not(self):
        c = copy.deepcopy(CFG)
        c['mission_bt']['return_extend_min_m'] = 1.0
        self.assertEqual(errs(c), [])
        c['mission_bt']['return_extend_min_m'] = -1.0
        self.assertTrue(errs(c))

    def test_land_allow_bounded(self):
        for v in (5.0, 900.0):
            c = copy.deepcopy(CFG)
            c['mission_bt']['land_allow_s'] = v
            self.assertTrue([e for e in amc.validate(c)[0] if 'land_allow_s' in e], v)
        self.assertEqual(CFG['mission_bt']['land_allow_s'], 60.0)

    def test_bad_step_or_progress_rejected(self):
        for k, v in (('return_extend_s', -1.0), ('return_extend_progress_m', 0.0)):
            c = copy.deepcopy(CFG)
            c['mission_bt'][k] = v
            self.assertTrue(errs(c), k)


if __name__ == '__main__':
    unittest.main()
