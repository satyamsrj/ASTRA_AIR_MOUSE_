#!/usr/bin/env python3
"""4 Dec 2026, batch 23 (maze15, airmouse2_mid360).

Run 6 (20261204_143741, landed 0.44 m off the pad): the pad target (PadGuide.setpoint) sat 0.2 m
past the guard fence. DESCEND clamped it and aligned the vehicle on the pad; LAND was not clamped,
so the vehicle followed the unclamped target 0.4 m away on the way down. A LAND onto the pad is now
fence-clamped like DESCEND; a failsafe land-in-place still comes straight down unclamped.

Runs 1 and 10 (20261204_123949 / _160532): FUEL kept returning to a dead-end strip (5 / 3 dwells,
~420 s at 57 % coverage in run 1). A second dwell in one place now marks a trap for FUEL
(/mission/trap_region) when dwell_trap is on."""
import os
import sys
import unittest

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src'))
sys.path.insert(0, HERE)

from nidar_mission_bt import params                                         # noqa: E402
from nidar_mission_bt.behaviours import ExecuteFailsafe, LandAndConfirm     # noqa: E402
from test_dwell_revive import Still                                         # noqa: E402
import test_wallfix                                                         # noqa: E402

CFG = os.path.join(HERE, '..', '..', 'nidar_config', 'config')
FENCE = (-5.0, 0.10, -5.0, 5.0)         # x max 0.10: the pad target (~0.24) lies past it


class _Pad(test_wallfix.TestPadDescent):
    """Reuse TestPadDescent's landing harness without re-running its tests."""
    __test__ = False

    def runTest(self):
        pass


class TestPadLandFenceClamp(unittest.TestCase):
    def setUp(self):
        self.h = _Pad()
        self.h.setUp()

    def sim(self):
        s = self.h.landing_sim()
        s.p.guard_fence_ci = FENCE
        s.p.fence_clamp_inset_m = 0.02
        return s

    def test_run6_pad_landing_is_clamped(self):
        s = self.sim()
        leaf = self.h.start(s)
        self.assertFalse(leaf.legacy)
        self.assertTrue(s.ctx.pad_landing)
        n = len(s.out.cmds)
        self.h.drive(s, leaf, 8.0, (0.09, 0.0))
        land = [c for _, c in s.out.cmds[n:]]
        self.assertTrue(land)
        xmax = FENCE[1] - 0.02
        self.assertTrue(all(c['x'] <= xmax + 1e-9 for c in land), max(c['x'] for c in land))
        self.assertGreater(s.ctx.fence_clamps.get('LAND', 0), 0)
        self.assertTrue([n for _, n in s.ctx.notes if 'LAND setpoint' in n])

    def test_land_in_place_stays_unclamped(self):
        s = self.sim()
        s.ctx.pad_landing = True                         # left over from an earlier pad landing
        s.c.on_pose(s.t, 0.30, 0.0, 1.2, 0.0)            # past the fence's x max
        s.c.now = s.t
        leaf = ExecuteFailsafe('f', s.ctx)
        leaf.initialise()
        self.assertFalse(s.ctx.pad_landing)
        n = len(s.out.cmds)
        for _ in range(40):
            s.t += s.ctx.dt
            s.c.now = s.t
            s.c.on_pose(s.t, 0.30, 0.0, 1.2, 0.0)
            leaf.update()
        sent = [c for _, c in s.out.cmds[n:]]
        self.assertTrue(sent)
        self.assertTrue(all(abs(c['x'] - 0.30) < 1e-9 for c in sent), 'straight down, not slid')
        self.assertNotIn('LAND', s.ctx.fence_clamps)


class TestDwellTrap(unittest.TestCase):
    def test_second_dwell_marks_a_trap(self):
        d = Still(dwell_trap=True)
        s = d.s
        d.first_dwell_then_back()
        self.assertEqual(s.out.would.count('mark_trap'), 0, 'the first dwell is not a trap')
        d.second_dwell()
        self.assertEqual(s.out.would.count('mark_trap'), 1)
        self.assertEqual(len(s.ctx.traps), 1)
        tx, ty = s.ctx.traps[0]
        self.assertLess(abs(tx - d.here[0]) + abs(ty - d.here[1]), s.p.dwell_radius_m * 2)
        self.assertTrue([n for _, n in s.ctx.notes if n.startswith('trap 1 marked')])
        self.assertEqual(s.ctx.dwell_revives, 1, 'the revive still runs (FUEL resamples)')

    def test_trap_also_when_the_dwell_ends_the_exploration(self):
        d = Still(pct=90.0, dwell_trap=True)
        d.first_dwell_then_back()
        d.second_dwell()
        self.assertIn('dwell', d.s.ctx.return_reason)
        self.assertEqual(d.s.out.would.count('mark_trap'), 1)

    def test_off_means_no_trap(self):
        d = Still(dwell_trap=False)
        d.first_dwell_then_back()
        d.second_dwell()
        self.assertEqual(d.s.out.would.count('mark_trap'), 0)
        self.assertEqual(d.s.ctx.traps, [])

    def test_default_off_config_on(self):
        self.assertFalse(params.MissionParams().dwell_trap)
        y = yaml.safe_load(open(os.path.join(CFG, 'mission_config.yaml')))['nidar']
        self.assertTrue(y['mission_bt']['dwell_trap'])
        self.assertAlmostEqual(y['exploration_stall']['trap_radius_m'], 1.2)

        def get(key, default):
            node = {'nidar': y}
            for part in key.strip('/').split('/'):
                if not isinstance(node, dict) or part not in node:
                    return default
                node = node[part]
            return node
        self.assertTrue(params.load(get).dwell_trap)


if __name__ == '__main__':
    unittest.main()
