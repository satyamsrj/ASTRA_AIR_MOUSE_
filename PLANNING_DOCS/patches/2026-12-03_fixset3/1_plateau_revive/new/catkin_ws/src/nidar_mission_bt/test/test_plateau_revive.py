#!/usr/bin/env python3
"""3 Dec coverage90 R2+R1: a coverage plateau under exploration_completion.min_coverage_pct (90)
revives FUEL's retired clusters once instead of returning; the old return follows when the plateau
persists plateau_fallback_s after the revive, when nothing is retired, at the extension cap, or at
the clock reserve (which is evaluated first and is unchanged)."""
import csv
import os
import sys
import unittest

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src'))
sys.path.insert(0, HERE)

from nidar_mission_bt import params                                         # noqa: E402
from nidar_mission_bt.behaviours import MissionContext, ReturnRequired      # noqa: E402
from nidar_mission_bt.cache import StateCache                               # noqa: E402

YAML = yaml.safe_load(open(os.path.join(HERE, '..', '..', 'nidar_config', 'config',
                                        'mission_config.yaml')))['nidar']


def get(key, default):
    node = {'nidar': YAML}
    for part in key.strip('/').split('/'):
        if not isinstance(node, dict) or part not in node:
            return default
        node = node[part]
    return node


class H(object):
    """The plateau path of MonitorExploration.update + ReturnRequired, fed one coverage sample
    per call (mission clock = t - armed)."""

    def __init__(self, armed=0.0, retired=3, **p):
        self.p = params.load(get)
        for k, v in p.items():
            setattr(self.p, k, v)
        self.c = StateCache(self.p)
        self.c.armed_since = armed
        self.ctx = MissionContext(self.p, self.c)
        self.ctx.exploring = True
        self.ctx.phase = 'EXPLORATION'
        self.rr = ReturnRequired('ReturnRequired', self.ctx)
        self.retired = retired
        self.free = 100.0

    def feed(self, t, free, pct):
        c, ctx = self.c, self.ctx
        c.now = t
        c.on_coverage(t, [0, 0, 0, free, 0, 0, 0, pct, 0, 0, 1.0])
        if self.retired is not None:
            c.on_retired_count(t, self.retired)
        ctx.plateau_would = ctx.plateau_gate(ctx.update_plateau()) or \
            getattr(ctx, 'plateau_would', False)
        self.rr.update()
        return ctx.return_reason

    def flat(self, t0, t1, pct, free=100.0, step=2.0):
        """Flat coverage from t0 to t1; the first reason set (if any) and its time."""
        t = t0
        while t <= t1:
            r = self.feed(t, free, pct)
            if r is not None:
                return t, r
            t += step
        return None, None

    @property
    def revives(self):
        return self.ctx.out.would.count('revive_retired')


class TestShipped(unittest.TestCase):
    def test_shipped_values(self):
        p = params.load(get)
        self.assertEqual(p.min_coverage_pct, 90.0)
        self.assertEqual(p.plateau_detect_pct, 85.0)
        self.assertEqual((p.plateau_revive_max, p.plateau_fallback_s, p.plateau_extend_cap_s,
                          p.plateau_extend_no_start_s), (1, 90.0, 240.0, 1200.0))
        self.assertEqual((p.clock_limit_s, p.clock_return_margin_s), (1800.0, 300.0))
        self.assertTrue(p.plateau_force)
        self.assertEqual(p.dwell_revive_coverage_pct, 85.0)


class TestPlateauRevive(unittest.TestCase):
    def test_plateau_88_with_retired_revives_and_does_not_return(self):
        h = H(retired=4)
        t, r = h.flat(0.0, 60.0, 88.0)
        self.assertIsNone(r, 'revived, not returned')
        self.assertEqual(h.revives, 1)
        self.assertEqual(h.ctx.plateau_revives, 1)
        ev = [x for _, k, x in h.ctx.events if k == 'plateau']
        self.assertEqual(len(ev), 1)
        self.assertIn('4 retired cluster(s)', ev[0])
        self.assertFalse(getattr(h.ctx, 'plateau_would', False))

    def test_window_resets_after_the_revive(self):
        h = H()
        t, _ = h.flat(0.0, 31.0, 88.0)
        self.assertEqual(h.revives, 1)
        first = h.ctx.plateau_first_revive_t
        h.flat(32.0, first + 29.0, 88.0)
        self.assertEqual(h.revives, 1, 'a fresh window is needed before the next plateau')

    def test_plateau_persisting_90s_after_revive_returns(self):
        h = H()
        h.flat(0.0, 40.0, 88.0)
        t0 = h.ctx.plateau_last_revive_t
        self.assertIsNotNone(t0)
        t, r = h.flat(t0 + 2.0, t0 + 200.0, 88.0)
        self.assertEqual(r, 'coverage plateau')
        self.assertGreaterEqual(t - t0, h.p.plateau_fallback_s)
        self.assertLess(t - t0, h.p.plateau_fallback_s + 4.0)
        self.assertEqual(h.revives, 1, 'only one revive')
        self.assertTrue(h.ctx.handover_needed)

    def test_growth_after_revive_keeps_exploring_until_90(self):
        h = H()
        h.flat(0.0, 40.0, 88.0)
        t0 = h.ctx.plateau_last_revive_t
        free, t = 100.0, t0
        for i in range(1, 60):                 # 2 m2 per 2 s: never a plateau
            t, free = t + 2.0, free + 2.0
            self.assertIsNone(h.feed(t, free, 88.0 + i * 0.02))
        self.assertEqual(h.revives, 1)

    def test_extension_cap_is_respected(self):
        # Coverage keeps creeping (never a plateau for the monitor) under the floor: the cap ends it.
        h = H()
        h.flat(0.0, 40.0, 88.0)
        t0 = h.ctx.plateau_first_revive_t
        free, t, reason = 100.0, t0, None
        while reason is None and t < t0 + 400.0:
            t, free = t + 2.0, free + 1.0
            reason = h.feed(t, free, 88.5)
        self.assertEqual(reason, 'coverage plateau')
        self.assertGreaterEqual(t - t0, h.p.plateau_extend_cap_s)
        self.assertLess(t - t0, h.p.plateau_extend_cap_s + 3.0)
        self.assertTrue([n for _, n in h.ctx.notes if 'extension cap reached' in n])

    def test_cap_with_two_revives_is_total(self):
        h = H(plateau_revive_max=2, plateau_fallback_s=60.0, plateau_extend_cap_s=100.0)
        h.flat(0.0, 40.0, 88.0)
        t0 = h.ctx.plateau_first_revive_t
        t, r = h.flat(t0 + 2.0, t0 + 300.0, 88.0)
        self.assertEqual(h.revives, 2, 'second plateau inside the fallback window revives again')
        self.assertIsNotNone(r)
        self.assertLess(t - t0, 100.0 + 3.0, 'the cap is on the total, not per revive')

    def test_no_extension_starts_after_1200_s(self):
        h = H(armed=0.0)
        t, r = h.flat(1180.0, 1260.0, 88.0)
        # the plateau window fills at t=1210 (>= 1200): no revive, returns at once
        self.assertEqual(r, 'coverage plateau')
        self.assertEqual(h.revives, 0)
        self.assertAlmostEqual(t, 1210.0, delta=2.1)
        self.assertTrue([n for _, n in h.ctx.notes if 'no extension starts' in n])

    def test_extension_started_before_1200_is_still_capped_by_cap(self):
        h = H()
        h.flat(1100.0, 1135.0, 88.0)        # plateau at 1130: starts (< 1200)
        self.assertEqual(h.revives, 1)

    def test_clock_reserve_returns_at_any_coverage(self):
        for pct in (50.0, 88.0, 95.0):
            h = H()
            h.flat(0.0, 40.0, 88.0)          # a revive is in progress
            self.assertIsNone(h.ctx.return_reason)
            h.feed(1500.0, 100.0 + pct, pct)
            self.assertEqual(h.ctx.return_reason, 'mission clock reserve', pct)

    def test_clock_reserve_wins_over_revive(self):
        h = H(plateau_extend_no_start_s=2000.0)     # even with a (mis)configured no-start
        t, r = h.flat(1470.0, 1520.0, 88.0)
        self.assertEqual(r, 'mission clock reserve')
        self.assertLessEqual(t, 1502.0)

    def test_plateau_88_without_retired_returns_immediately(self):
        for retired in (0, None):
            h = H(retired=retired)
            t, r = h.flat(0.0, 60.0, 88.0)
            self.assertEqual(r, 'coverage plateau')
            self.assertAlmostEqual(t, 30.0, delta=2.1)
            self.assertEqual(h.revives, 0)

    def test_stale_retired_count_returns(self):
        h = H(retired=None)
        h.c.on_retired_count(0.0, 5)           # once, then silent: older than dwell_revive_info_s
        t, r = h.flat(0.0, 60.0, 88.0)
        self.assertEqual(r, 'coverage plateau')
        self.assertEqual(h.revives, 0)

    def test_plateau_at_or_above_floor_returns_as_before(self):
        for pct in (90.0, 95.0):
            h = H(retired=5)
            t, r = h.flat(0.0, 60.0, pct)
            self.assertEqual(r, 'coverage plateau')
            self.assertAlmostEqual(t, 30.0, delta=2.1)
            self.assertEqual(h.revives, 0)

    def test_below_detect_floor_never_plateaus(self):
        h = H(retired=5)
        t, r = h.flat(0.0, 300.0, 80.0)
        self.assertIsNone(r)
        self.assertEqual(h.revives, 0)

    def test_revive_max_zero_is_the_old_behaviour(self):
        h = H(retired=5, plateau_revive_max=0)
        t, r = h.flat(0.0, 60.0, 88.0)
        self.assertEqual(r, 'coverage plateau')
        self.assertEqual(h.revives, 0)

    def test_force_disabled_never_revives(self):
        h = H(retired=5, plateau_force=False)
        h.flat(0.0, 60.0, 88.0)
        self.assertEqual(h.revives, 0)
        self.assertIsNone(h.ctx.return_reason)       # shadow: the plateau only logs


class TestRun4Replay(unittest.TestCase):
    """Batch 12 run 4 (20261129_105941): the plateau ended the exploration at 88.2 % (log t 748.7,
    mission 713.3 s) with 7 retired clusters and 786 s of budget left."""

    @staticmethod
    def rows():
        path = os.path.join(HERE, 'data', 'run4_20261129_105941_coverage.csv')
        with open(path) as f:
            return [(float(a), float(b), float(c)) for a, b, c in
                    csv.reader(l for l in f if not l.startswith(('#', 't,')))]

    def replay(self, **p):
        h = H(armed=35.364, retired=7, **p)
        first = None
        for t, free, pct in self.rows():
            if t < 87.212:                  # exploration starts at t0
                continue
            h.feed(t, free, pct)
            if first is None and (h.ctx.return_reason or h.ctx.plateau_revives):
                first = (t, pct, h.ctx.return_reason, h.ctx.plateau_revives)
        return h, first

    def test_old_rule_returns_at_748_7(self):
        h, first = self.replay(plateau_revive_max=0, min_coverage_pct=85.0)
        t, pct, reason, revives = first
        self.assertEqual(reason, 'coverage plateau')
        self.assertAlmostEqual(t, 748.7, delta=2.1)
        self.assertAlmostEqual(pct, 88.16, delta=0.05)

    def test_new_rule_revives_at_748_7_instead_of_returning(self):
        h, first = self.replay()
        t, pct, reason, revives = first
        self.assertIsNone(reason, 'no return at the plateau')
        self.assertEqual(revives, 1)
        self.assertAlmostEqual(t, 748.7, delta=2.1)
        self.assertAlmostEqual(pct, 88.16, delta=0.05)
        self.assertEqual(h.revives, 1)
        # mission time at the revive: 713 s, well before the no-start limit and the reserve
        self.assertAlmostEqual(h.ctx.plateau_first_revive_t - 35.364, 713.3, delta=2.1)


if __name__ == '__main__':
    unittest.main()
