#!/usr/bin/env python3
"""29 Nov fix B: CameraSweep goals are clearance-aware. A goal with no known-free cell meeting
plan_home's min_clear within goal_tol_m is asked again with a wider snap radius
(goal_snap_radii_m), and skipped with a logged reason when none helps; min_clear is never lowered
(the BT only widens the SEARCH tolerance) and a skip is not a plan failure."""
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
sys.path.insert(0, os.path.dirname(__file__))

from py_trees.common import Status                                          # noqa: E402

import test_planhome as th                                                  # noqa: E402
from test_camerasweep import SweepSim, goal                                 # noqa: E402


def clear_within(sim, radius_needed):
    """A plan_home stand-in: the goal has a clear cell `radius_needed` m away. A request with a
    tolerance below that gets the service's empty answer, otherwise a straight plan that ends
    within the requested tolerance."""
    def reply():
        a, b, tol = sim.fake.calls[-1][0], sim.fake.calls[-1][1], sim.fake.calls[-1][5]
        if tol + 1e-9 < radius_needed:
            return th.Req(None, error='empty plan')
        return th.Req(th.line(a, (b[0] - radius_needed, b[1]), 0.5))
    return reply


class TestClearanceAware(unittest.TestCase):
    RADII = [0.9, 1.5]

    def sim(self, need, goals=None, **cfg):
        holder = {}
        s = SweepSim(goals or [goal(9.0, 0.0)], goal_snap_radii_m=list(self.RADII),
                     replies=[lambda: holder['reply']()], **cfg)
        holder['reply'] = clear_within(s, need)
        return s

    def test_goal_with_a_clear_cell_in_tolerance_is_asked_once(self):
        s = self.sim(0.3)
        self.assertEqual(s.run(120), Status.SUCCESS)
        self.assertEqual([c[5] for c in s.fake.calls], [s.s.p.camera_search['goal_tol_m']])
        self.assertEqual(s.s.ctx.sweep_goals, 1)
        self.assertFalse(s.notes('asking again'))

    def test_widens_until_a_clear_cell_exists(self):
        s = self.sim(1.2)                       # nothing within 0.4 / 0.9, a clear cell at 1.2 m
        self.assertEqual(s.run(200), Status.SUCCESS)
        self.assertEqual([c[5] for c in s.fake.calls], [0.4, 0.9, 1.5])
        self.assertEqual(len({c[1] for c in s.fake.calls}), 1, 'the SAME goal each time')
        self.assertEqual(s.s.ctx.sweep_goals, 1)
        self.assertEqual(len(s.notes('asking again')), 2)
        self.assertEqual(s.leaf.fails, 0)

    def test_plan_end_is_checked_against_the_widened_tolerance(self):
        s = self.sim(1.2)
        s.run(200)
        self.assertFalse(s.notes('plan ends'), 'a 1.2 m snap is legal at tol 1.5, not a miss')

    def test_skipped_with_reason_and_next_goal_flown(self):
        holder = {}

        def reply():
            g = s.fake.calls[-1][1]
            return holder['bad']() if g == (9.0, 0.0) else holder['good']()
        s = SweepSim([goal(9.0, 0.0, gain=20.0), goal(9.0, 3.0, gain=5.0)],
                     goal_snap_radii_m=list(self.RADII), replies=[reply])
        holder['bad'] = clear_within(s, 9.9)    # never clear
        holder['good'] = clear_within(s, 0.0)
        self.assertEqual(s.run(300), Status.SUCCESS)
        skip = s.notes('skipped')
        self.assertEqual(len(skip), 1)
        self.assertIn('(9.00, 0.00)', skip[0])
        self.assertIn('min_clear not lowered', skip[0])
        self.assertEqual(s.s.ctx.sweep_goals, 1, 'the second goal was flown')
        self.assertEqual(s.leaf.fails, 0, 'a clearance skip is not a plan failure')
        self.assertEqual(s.s.ctx.sweep_end_reason, 'no goal left')
        tols = [c[5] for c in s.fake.calls if c[1] == (9.0, 0.0)]
        self.assertEqual(tols, [0.4, 0.9, 1.5])

    def test_all_goals_skipped_ends_with_no_goal_left_not_plan_failures(self):
        s = self.sim(9.9, goals=[goal(9.0, 0.0), goal(9.0, 3.0), goal(9.0, -3.0), goal(7.0, 5.0)])
        self.assertEqual(s.run(300), Status.SUCCESS)
        self.assertEqual(s.s.ctx.sweep_end_reason, 'no goal left')
        self.assertEqual(len(s.notes('skipped')), 4)

    def test_empty_radii_is_the_old_behaviour(self):
        h = {}
        s = SweepSim([goal(9.0, 0.0)], goal_snap_radii_m=[], max_plan_failures=3,
                     replies=[lambda: h['r']()])
        h['r'] = clear_within(s, 9.9)
        s.run(60)
        self.assertEqual([c[5] for c in s.fake.calls], [0.4])
        self.assertTrue(s.notes('failed (empty plan)'))
        self.assertEqual(s.leaf.fails, 1)

    def test_timeout_is_still_a_counted_failure_not_a_widen(self):
        s = SweepSim([goal(9.0, 0.0)], goal_snap_radii_m=list(self.RADII),
                     replies=[th.Req(None, done=False)], plan_timeout_s=1.0)
        s.run(10)
        self.assertEqual(len(s.fake.calls), 1)
        self.assertGreaterEqual(s.leaf.fails, 1)
        self.assertFalse(s.notes('asking again'))


class TestShippedConfig(unittest.TestCase):
    def test_shipped_yaml_radii_valid(self):
        import yaml
        here = os.path.dirname(os.path.abspath(__file__))
        y = os.path.join(here, '..', '..', 'nidar_config', 'config', 'mission_config.yaml')
        cfg = yaml.safe_load(open(y))['nidar']
        cs, rp = cfg['camera_search'], cfg['return']['planner']
        self.assertEqual(cs['goal_snap_radii_m'], sorted(cs['goal_snap_radii_m']))
        self.assertLessEqual(max(cs['goal_snap_radii_m']), rp['max_goal_tolerance_m'])
        self.assertLessEqual(max(cs['goal_snap_radii_m']), cs['goal_snap_max_m'])
        self.assertGreaterEqual(rp['min_clear_m'], 0.45)


if __name__ == '__main__':
    unittest.main()
