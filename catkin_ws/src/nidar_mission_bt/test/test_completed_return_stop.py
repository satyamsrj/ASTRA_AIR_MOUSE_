#!/usr/bin/env python3
"""fixset5 (3 Dec 2026): the 'FUEL completed' return also sends stop_exploration.

A FINISH re-arm now un-latches traj_server (it publishes /exploration_completed=false), so the
return after a real completion must lock FUEL with a stop: otherwise a stray trigger during the
return could hand /planning/pos_cmd back to FUEL under the return leg (run 20261203_185227).
"""
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from test_finish_revive import H  # noqa: E402


class TestCompletedReturnStops(unittest.TestCase):
    def test_completed_return_sends_stop(self):
        h = H(retired=0)
        self.assertEqual(h.completed(800.0, 92.0), 'FUEL completed')
        self.assertIn('stop_exploration', h.ctx.out.would)
        self.assertFalse(h.ctx.handover_needed)

    def test_revive_path_does_not_stop(self):
        h = H(retired=4)
        self.assertIsNone(h.completed(800.0, 76.0))       # revive + re-arm, keep exploring
        self.assertNotIn('stop_exploration', h.ctx.out.would)
        self.assertEqual(h.revives, 1)

    def test_budget_short_return_sends_stop(self):
        h = H(retired=4)
        self.assertEqual(h.completed(1400.0, 88.0), "FUEL completed")
        self.assertIn('stop_exploration', h.ctx.out.would)


if __name__ == '__main__':
    unittest.main()
