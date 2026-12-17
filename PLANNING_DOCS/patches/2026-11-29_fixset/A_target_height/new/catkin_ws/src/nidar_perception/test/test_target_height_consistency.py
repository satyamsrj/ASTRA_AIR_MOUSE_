#!/usr/bin/env python3
"""target_height_m must be identical in detector.launch and mission_config.yaml (29 Nov fix A:
0.46 = sim-only compensation for the world->map z-origin offset) and the launch comment must say
it is sim-only and needs a hardware re-measure."""
import os
import re
import unittest

import yaml

SRC = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
LAUNCH = os.path.join(SRC, 'nidar_perception', 'launch', 'detector.launch')
YAML = os.path.join(SRC, 'nidar_config', 'config', 'mission_config.yaml')


class TargetHeight(unittest.TestCase):
    def _launch(self):
        with open(LAUNCH) as f:
            return f.read()

    def test_launch_value(self):
        m = re.search(r'name="target_height_m"\s+value="([0-9.]+)"', self._launch())
        self.assertIsNotNone(m)
        self.assertAlmostEqual(float(m.group(1)), 0.46)

    def test_yaml_value_matches_launch(self):
        with open(YAML) as f:
            cfg = yaml.safe_load(f)
        v = cfg['nidar']['detection']['target_height_m']
        m = re.search(r'name="target_height_m"\s+value="([0-9.]+)"', self._launch())
        self.assertAlmostEqual(float(v), float(m.group(1)))

    def test_comment_flags_sim_only(self):
        txt = self._launch()
        i = txt.index('name="target_height_m"')
        c = txt[max(0, i - 900):i].lower()
        self.assertIn('sim-only', c)
        self.assertIn('hardware', c)
        self.assertIn('z-origin', c)


if __name__ == '__main__':
    unittest.main()
