#!/usr/bin/env python3
"""29 Nov fix C: a second DWELL in the same place no longer ends the exploration while coverage is
under the gate and FUEL reports retired clusters: it asks FUEL to revive them (bounded by
dwell_revive_max, never past the return reserve) and abandons the target."""
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
sys.path.insert(0, os.path.dirname(__file__))

from nidar_mission_bt import params                                         # noqa: E402
from nidar_mission_bt.behaviours import NullOutputs                         # noqa: E402
from test_active import Sim                                                 # noqa: E402
from test_wallfix import _Fly                                               # noqa: E402


class Still(object):
    """Drive the vehicle standing still while FUEL reports `retired` clusters every second
    (None = an old FUEL that never publishes /exploration/retired_count)."""

    def __init__(self, pct=50.0, retired=4, **p):
        self.h = _Fly()
        self.s = s = Sim()
        for k, v in p.items():
            setattr(s.p, k, v)
        self.retired = retired
        self.h.explore(s, pct=pct)
        self.h.trail(s, 20.0)
        self.here = s.pose

    def wait(self, seconds):
        for _ in range(int(seconds)):
            if self.retired is not None:
                self.s.c.on_retired_count(self.s.t, self.retired)
            self.h.fly_with_flow(self.s, 1.0, (0.0, 0.0), (0.0, 0.0))

    def first_dwell_then_back(self):
        s = self.s
        self.wait(62)                                  # first dwell: back off
        self.h.settle_back_off(s)
        s.pose = (self.here[0] + 0.3, self.here[1], self.here[2])

    def second_dwell(self):
        self.wait(64)


class TestDwellRevive(unittest.TestCase):
    def test_second_dwell_revives_instead_of_ending(self):
        d = Still()
        s = d.s
        d.first_dwell_then_back()
        self.assertEqual(s.ctx.dwell_trips, 1)
        d.second_dwell()
        self.assertEqual(s.ctx.dwell_trips, 2)
        self.assertIsNone(s.ctx.return_reason, 'revived, not ended')
        self.assertEqual(s.ctx.dwell_revives, 1)
        self.assertEqual(s.out.would.count('revive_retired'), 1)
        self.assertTrue(s.ctx.relocalising, 'the target is abandoned with the back-off as well')
        ev = [t for _, k, t in s.ctx.events if k == 'dwell' and 'reviving' in t]
        self.assertEqual(len(ev), 1)
        self.assertIn('4 retired cluster(s)', ev[0])
        self.assertIn('1/2', ev[0])

    def test_coverage_at_or_above_gate_still_ends(self):
        d = Still(pct=90.0)
        d.first_dwell_then_back()
        d.second_dwell()
        self.assertIn('dwell', d.s.ctx.return_reason)
        self.assertEqual(d.s.ctx.dwell_revives, 0)
        self.assertEqual(d.s.out.would.count('revive_retired'), 0)
        self.assertTrue([n for _, n in d.s.ctx.notes if 'revive not used' in n and 'coverage' in n])

    def test_no_retired_clusters_still_ends(self):
        d = Still(retired=0)
        d.first_dwell_then_back()
        d.second_dwell()
        self.assertIn('dwell', d.s.ctx.return_reason)
        self.assertEqual(d.s.out.would.count('revive_retired'), 0)

    def test_old_fuel_without_count_still_ends(self):
        d = Still(retired=None)
        d.first_dwell_then_back()
        d.second_dwell()
        self.assertIn('dwell', d.s.ctx.return_reason)
        self.assertTrue([n for _, n in d.s.ctx.notes if 'no fresh retired-cluster count' in n])

    def test_stale_count_still_ends(self):
        d = Still(retired=4)
        d.first_dwell_then_back()
        d.retired = None                               # FUEL's count stops after the first dwell
        d.second_dwell()
        self.assertIn('dwell', d.s.ctx.return_reason)

    def test_max_zero_is_the_old_behaviour(self):
        d = Still(dwell_revive_max=0)
        d.first_dwell_then_back()
        d.second_dwell()
        self.assertIn('dwell', d.s.ctx.return_reason)
        self.assertEqual(d.s.out.would.count('revive_retired'), 0)

    def test_bounded_by_max_then_ends(self):
        d = Still(dwell_revive_max=2)
        s = d.s
        for _ in range(12):
            if s.ctx.return_reason is not None:
                break
            d.wait(62)
            d.h.settle_back_off(s)
            s.pose = (d.here[0] + 0.3, d.here[1], d.here[2])
        self.assertEqual(s.out.would.count('revive_retired'), 2)
        self.assertEqual(s.ctx.dwell_revives, 2)
        self.assertIn('dwell', s.ctx.return_reason, 'the third second-dwell ends it')
        self.assertEqual(s.ctx.dwell_trips, 6)         # (back-off, revive) x 2, back-off, end

    def test_never_past_the_return_reserve(self):
        d = Still()
        s = d.s
        d.first_dwell_then_back()
        lim = s.p.clock_limit_s - s.p.clock_return_margin_s - s.p.dwell_revive_margin_s
        s.c.armed_since = s.t - (lim - 30.0)           # the second dwell lands past the window
        d.second_dwell()
        self.assertEqual(s.ctx.dwell_revives, 0)
        self.assertEqual(s.out.would.count('revive_retired'), 0)
        self.assertIsNotNone(s.ctx.return_reason)

    def test_mission_cap_unchanged(self):
        p = params.load(lambda k, d: d)
        self.assertEqual(p.clock_limit_s - p.clock_return_margin_s, 1500.0)
        self.assertLess(p.dwell_revive_max, 6)


class TestPlumbing(unittest.TestCase):
    def test_null_outputs_records_revive(self):
        o = NullOutputs()
        o.revive_retired(0.0)
        self.assertEqual(o.would, ['revive_retired'])

    def test_cache_count_and_age(self):
        from nidar_mission_bt.cache import StateCache
        c = StateCache(params.load(lambda k, d: d))
        self.assertIsNone(c.retired_count)
        self.assertIsNone(c.retired_count_age())
        c.now = 5.0
        c.on_retired_count(3.0, 7)
        self.assertEqual(c.retired_count, 7)
        self.assertAlmostEqual(c.retired_count_age(), 2.0)
        c.on_retired_count(4.0, 'junk')
        self.assertEqual(c.retired_count, 7)

    def test_shipped_yaml(self):
        import yaml
        here = os.path.dirname(os.path.abspath(__file__))
        y = os.path.join(here, '..', '..', 'nidar_config', 'config', 'mission_config.yaml')
        cfg = yaml.safe_load(open(y))['nidar']
        mb = cfg['mission_bt']
        self.assertEqual(mb['dwell_revive_max'], 2)
        self.assertEqual(mb['dwell_revive_coverage_pct'], mb['complete_min_coverage_pct'])
        self.assertEqual(cfg['mission']['clock_limit_s'] - cfg['mission']['clock_return_margin_s'], 1500.0)


if __name__ == '__main__':
    unittest.main()
