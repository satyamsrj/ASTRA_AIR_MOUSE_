#!/usr/bin/env python3
"""3 Dec fixset4 fix 3 (on top of fix 2): the re-arm of FUEL after its "completed" (a) revives the
retired clusters first, through the SAME counter/budget gate as the finish revive (fix 2) so one
finish never revives twice and the mission never revives more than finish_revive_max times, and
(b) is rate limited: at most one re-arm per rearm_min_interval_s (batch 14: 8 re-arms in 0.5 s)."""
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from test_finish_revive import H, get                                       # noqa: E402
from nidar_mission_bt import params                                         # noqa: E402


class TestRearmRevive(unittest.TestCase):
    def test_shipped(self):
        self.assertEqual(params.load(get).rearm_min_interval_s, 5.0)

    def test_completed_76_revives_once_then_rearms_once(self):
        h = H(retired=5)
        self.assertIsNone(h.completed(927.0, 76.0))
        self.assertEqual((h.revives, h.rearms), (1, 1))
        w = h.ctx.out.would
        self.assertLess(w.index('revive_retired'), w.index('rearm_trigger'))

    def test_burst_of_completed_in_half_a_second_rearms_once(self):
        h = H(retired=5)
        for i in range(8):
            h.completed(927.0 + 0.06 * i, 76.0)
        self.assertEqual((h.revives, h.rearms), (1, 1))
        self.assertEqual(h.ctx.finish_revives, 1)
        self.assertEqual(h.ctx.complete_rearms, 0)    # served by the finish branch, not the re-arm one

    def test_rate_limit_helper(self):
        h = H(retired=5)
        ctx = h.ctx
        h.c.now = 100.0
        self.assertTrue(ctx.rearm_ready())
        ctx.rearm_exploration()
        self.assertFalse(ctx.rearm_ready())
        h.c.now = 104.9
        self.assertFalse(ctx.rearm_ready())
        h.c.now = 105.0
        self.assertTrue(ctx.rearm_ready())
        self.assertEqual(ctx.out.would.count('rearm_trigger'), 1)

    def test_rearm_branch_does_not_revive_twice_with_finish_branch(self):
        # finish_revive_max 1: first finish revives (fix 2 branch); the second finish, 40 s later,
        # finds the shared counter spent -> plain re-arm (complete_rearm_max), no second revive
        h = H(retired=5, finish_revive_max=1)
        self.assertIsNone(h.completed(600.0, 76.0))
        self.assertIsNone(h.completed(640.0, 76.0))
        self.assertEqual(h.revives, 1)
        self.assertEqual(h.rearms, 2)
        self.assertEqual(h.ctx.complete_rearms, 1)
        self.assertEqual(h.ctx.finish_revives, 1)

    def test_revive_limit_across_both_paths(self):
        h = H(retired=5)
        for i in range(6):
            h.completed(600.0 + 40.0 * i, 76.0)
        self.assertEqual(h.revives, 2)                # finish_revive_max, never more
        self.assertEqual(h.ctx.finish_revives, 2)
        self.assertEqual(h.ctx.return_reason, 'FUEL completed')    # then the old return

    def test_short_budget_rearms_without_revive_and_return_is_guaranteed(self):
        h = H(retired=5)
        self.assertIsNone(h.completed(1400.0, 76.0))  # old re-arm path, no revive
        self.assertEqual((h.revives, h.rearms), (0, 1))
        h.c.now = 1500.0
        h.c.exploration_completed = False
        h.rr.update()
        self.assertEqual(h.ctx.return_reason, 'mission clock reserve')

    def test_no_retired_clusters_finishes_immediately(self):
        h = H(retired=0)
        self.assertEqual(h.completed(700.0, 88.0), 'FUEL completed')
        self.assertEqual((h.revives, h.rearms), (0, 0))

    def test_low_coverage_no_retired_old_rearm_unchanged(self):
        h = H(retired=0)
        self.assertIsNone(h.completed(700.0, 76.0))
        self.assertEqual((h.revives, h.rearms), (0, 1))
        self.assertIsNone(h.completed(740.0, 76.0))
        self.assertEqual(h.completed(780.0, 76.0), 'FUEL completed')
        self.assertEqual(h.rearms, 2)


if __name__ == '__main__':
    unittest.main()
