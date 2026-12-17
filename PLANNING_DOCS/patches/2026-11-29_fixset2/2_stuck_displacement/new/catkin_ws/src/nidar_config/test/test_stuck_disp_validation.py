#!/usr/bin/env python3
"""29 Nov fix 2: apply_mission_config.validate bounds the displacement-based stuck detection."""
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
    return [e for e in amc.validate(cfg)[0] if 'stuck_disp' in e or 'stuck_avg' in e]


class StuckDispValidation(unittest.TestCase):
    def test_shipped_values(self):
        mb = CFG['mission_bt']
        self.assertEqual(errs(CFG), [])
        self.assertEqual((mb['stuck_disp_m'], mb['stuck_avg_speed'], mb['stuck_avg_s'], mb['stuck_hold_s']),
                         (0.4, 0.12, 4.0, 8.0))

    def test_out_of_range_rejected(self):
        for k, v in (('stuck_disp_m', 0.0), ('stuck_disp_m', 3.0), ('stuck_avg_speed', 0.5),
                     ('stuck_avg_s', 0.2), ('stuck_near_pad_m', 0.1)):
            c = copy.deepcopy(CFG)
            c['mission_bt'][k] = v
            self.assertTrue(errs(c), (k, v))


if __name__ == '__main__':
    unittest.main()
