#!/usr/bin/env python3
"""3 Dec fixset4 fix 2: FUEL reports "completed" below finish_revive_coverage_pct while it holds
retired clusters (stall-clock retire cascade, batch 13 run 10: FINISH at 76 %). The mission tree
revives them once (finish_revive_max for the whole mission, one counter shared with the re-arm
path of fix 3) and re-arms FUEL instead of returning -- only with time budget left; otherwise the
old return is unchanged. No retired clusters: FUEL's completion stands immediately."""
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
    """ReturnRequired fed a FUEL "completed" at mission time `ms` and coverage `pct`."""

    def __init__(self, retired=5, **p):
        self.p = params.load(get)
        for k, v in p.items():
            setattr(self.p, k, v)
        self.c = StateCache(self.p)
        self.c.armed_since = 0.0
        self.ctx = MissionContext(self.p, self.c)
        self.ctx.active = True
        self.ctx.exploring = True
        self.ctx.phase = 'EXPLORATION'
        self.rr = ReturnRequired('ReturnRequired', self.ctx)
        self.retired = retired

    def completed(self, ms, pct, free=100.0):
        c = self.c
        c.now = ms
        c.on_coverage(ms, [0, 0, 0, free, 0, 0, 0, pct, 0, 0, 1.0])
        if self.retired is not None:
            c.on_retired_count(ms, self.retired)
        c.exploration_completed = True
        self.rr.update()
        return self.ctx.return_reason

    @property
    def revives(self):
        return self.ctx.out.would.count('revive_retired')

    @property
    def rearms(self):
        return self.ctx.out.would.count('rearm_trigger')


class TestShipped(unittest.TestCase):
    def test_shipped_values(self):
        p = params.load(get)
        self.assertEqual((p.finish_revive_max, p.finish_revive_coverage_pct), (2, 90.0))
        self.assertEqual((p.clock_limit_s - p.clock_return_margin_s), 1500.0)


class TestFinishRevive(unittest.TestCase):
    def test_finish_at_76_with_retired_revives_and_rearms(self):
        h = H(retired=5)
        self.assertIsNone(h.completed(927.0, 76.0))
        self.assertEqual(h.revives, 1)
        self.assertEqual(h.rearms, 1)
        self.assertEqual(h.ctx.finish_revives, 1)
        self.assertFalse(h.c.exploration_completed)

    def test_revive_comes_before_the_rearm(self):
        h = H(retired=5)
        h.completed(927.0, 76.0)
        w = h.ctx.out.would
        self.assertLess(w.index('revive_retired'), w.index('rearm_trigger'))

    def test_revive_also_between_85_and_90(self):
        # the old re-arm floor (85) would have returned here
        h = H(retired=2)
        self.assertIsNone(h.completed(800.0, 87.0))
        self.assertEqual(h.revives, 1)

    def test_no_retired_clusters_finishes_immediately(self):
        h = H(retired=0)
        self.assertEqual(h.completed(800.0, 88.0), 'FUEL completed')
        self.assertEqual(h.revives, 0)

    def test_coverage_at_floor_finishes(self):
        h = H(retired=5)
        self.assertEqual(h.completed(800.0, 90.5), 'FUEL completed')
        self.assertEqual(h.revives, 0)

    def test_unknown_retired_count_no_revive(self):
        h = H(retired=None)
        self.assertEqual(h.completed(800.0, 88.0), 'FUEL completed')
        self.assertEqual(h.revives, 0)

    def test_stale_retired_count_no_revive(self):
        h = H(retired=5)
        h.c.on_retired_count(0.0, 5)
        c = h.c
        c.now = 800.0
        c.on_coverage(800.0, [0, 0, 0, 100.0, 0, 0, 0, 88.0, 0, 0, 1.0])
        c.exploration_completed = True
        h.rr.update()
        self.assertEqual(h.ctx.return_reason, 'FUEL completed')
        self.assertEqual(h.revives, 0)

    def test_short_budget_no_revive_return_guaranteed(self):
        # limit = 1800 - 300 - max(120, 90) = 1380 s
        h = H(retired=5)
        self.assertEqual(h.completed(1400.0, 88.0), 'FUEL completed')
        self.assertEqual(h.revives, 0)
        self.assertEqual(h.rearms, 0)

    def test_budget_edge(self):
        h = H(retired=5)
        self.assertIsNone(h.completed(1379.0, 88.0))
        self.assertEqual(h.revives, 1)
        h2 = H(retired=5)
        self.assertEqual(h2.completed(1380.0, 88.0), 'FUEL completed')

    def test_clock_reserve_still_wins_after_revive(self):
        h = H(retired=5)
        self.assertIsNone(h.completed(1300.0, 80.0))
        h.c.now = 1500.0
        h.c.exploration_completed = False
        h.rr.update()
        self.assertEqual(h.ctx.return_reason, 'mission clock reserve')

    def test_limit_two_then_return(self):
        h = H(retired=5)
        self.assertIsNone(h.completed(600.0, 80.0))
        self.assertIsNone(h.completed(700.0, 82.0))
        self.assertEqual(h.revives, 2)
        # third completion: revive budget spent; coverage < 85 would normally re-arm
        # (complete_rearm_max) -- exhaust that too so the return is what remains
        h.ctx.complete_rearms = h.p.complete_rearm_max
        self.assertEqual(h.completed(800.0, 82.0), 'FUEL completed')
        self.assertEqual(h.revives, 2)

    def test_off_switch(self):
        h = H(retired=5, finish_revive_max=0)
        self.assertEqual(h.completed(800.0, 88.0), 'FUEL completed')
        self.assertEqual(h.revives, 0)

    def test_shadow_mode_no_revive(self):
        h = H(retired=5)
        h.ctx.active = False
        self.assertEqual(h.completed(800.0, 88.0), 'FUEL completed')
        self.assertEqual(h.revives, 0)


if __name__ == '__main__':
    unittest.main()
