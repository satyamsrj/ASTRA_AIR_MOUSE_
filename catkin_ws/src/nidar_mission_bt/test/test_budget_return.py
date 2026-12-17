#!/usr/bin/env python3
"""4 Dec 2026 mission budget RETURN (batch 21 run 3, 20261204_075149: the plateau RETURN came at
1239 s flown with a 38.5 m route home and landed 1.84 m off the pad past the 25 min cap).

While exploring, ReturnRequired requires RETURN ("mission budget") once elapsed + the estimated
return reaches camera_search.max_mission_s. The crumb-trail estimate is only the cheap first test;
FUEL's map route home (plan_home) decides once it fires; with no usable map route for map_wait_s
the crumb estimate decides. The planner is never asked while the crumb estimate fits."""
import math
import os
import sys
import unittest

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src'))
sys.path.insert(0, HERE)

from nidar_mission_bt import logic, params                                  # noqa: E402
from nidar_mission_bt.behaviours import (MissionContext, NullOutputs,       # noqa: E402
                                         ReturnRequired, trail_return_s)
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


class Req(object):
    def __init__(self, result=None, done=True, error=None):
        self.result, self.done, self.error = result, done, error


class Out(NullOutputs):
    """NullOutputs with a scripted plan_home; records every request."""

    def __init__(self, reply):
        super(Out, self).__init__()
        self.reply = reply              # Req, None (no planner) or callable(start, goal) -> Req
        self.calls = []

    def plan_home(self, start, goal, service, wait_s, z=None, tolerance=0.0):
        self.calls.append((start, goal))
        r = self.reply
        return r(start, goal) if callable(r) else r


def route(start, goal, length):
    """A route from start to goal of exactly `length` m: a detour sideways, then to the goal."""
    d = math.hypot(goal[0] - start[0], goal[1] - start[1])
    assert length >= d
    # isosceles detour: start -> apex -> goal with two equal legs of length/2
    h = math.sqrt(max((length / 2.0) ** 2 - (d / 2.0) ** 2, 0.0))
    mx, my = (start[0] + goal[0]) / 2.0, (start[1] + goal[1]) / 2.0
    nx, ny = (-(goal[1] - start[1]) / d, (goal[0] - start[0]) / d) if d > 0 else (0.0, 1.0)
    return [start, (mx + h * nx, my + h * ny), goal]


class H(object):
    def __init__(self, reply=None, trail_m=80.0, pose=(12.0, 6.0), enabled=True, planner=True):
        self.p = params.load(get)
        self.p.budget_return['enabled'] = enabled
        self.p.return_planner['enabled'] = planner
        self.c = StateCache(self.p)
        self.c.armed_since = 0.0
        self.c.now = 0.0
        self.c.pose = (pose[0], pose[1], 1.2)
        self.out = Out(reply)
        self.ctx = MissionContext(self.p, self.c, outputs=self.out)
        self.ctx.exploring = True
        self.ctx.phase = 'EXPLORATION'
        self.rr = ReturnRequired('ReturnRequired', self.ctx)
        # a crumb trail of trail_m ending at the pose (12, 6): (0,0) -> (A,0) -> (A,6) -> (12,6),
        # 6 m apart on the way back, so nothing is loop-cut
        assert pose == (12.0, 6.0)
        a = (trail_m + 6.0) / 2.0
        assert a > 12.5
        cr = self.ctx.crumbs
        for seg in (((0.0, 0.0), (a, 0.0)), ((a, 0.0), (a, 6.0)), ((a, 6.0), (12.0, 6.0))):
            n = int(round(math.hypot(seg[1][0] - seg[0][0], seg[1][1] - seg[0][1]) / 0.5))
            for k in range(n + 1):
                cr.record(seg[0][0] + (seg[1][0] - seg[0][0]) * k / n,
                          seg[0][1] + (seg[1][1] - seg[0][1]) * k / n)
        dcx, dcy = self.p.door_wp_camera
        self.goal = (dcx + self.p.return_planner['goal_inside_m'], dcy)

    def at(self, t):
        self.c.now = t
        self.rr.update()
        return self.ctx.return_reason

    def map_s(self, length_m):
        b, cs = self.p.budget_return, self.p.camera_search
        dcx, dcy = self.p.door_wp_camera
        tail = logic.path_length([self.goal, (dcx + 0.5, dcy), (dcx, dcy), (dcx - 1.0, dcy),
                                  (0.0, 0.0)])
        return (length_m + tail) / b['route_speed_mps'] + cs['return_margin_s'] + \
            cs['land_allow_s']

    def notes(self, word):
        return [n for _, n in self.ctx.notes if word in n]


class TestBudgetReturn(unittest.TestCase):
    def test_shipped_config_enables_it(self):
        p = params.load(get)
        self.assertTrue(p.budget_return['enabled'])
        self.assertAlmostEqual(p.budget_return['route_speed_mps'], 0.14)
        self.assertEqual(p.camera_search['max_mission_s'], 1500.0)

    def test_default_is_off(self):
        self.assertFalse(params.MissionParams().budget_return['enabled'])

    def test_disabled_never_asks_nor_returns(self):
        h = H(reply=lambda s, g: Req(route(s, g, 60.0)), enabled=False)
        for t in range(1000, 1490, 5):
            self.assertIsNone(h.at(float(t)))
        self.assertEqual(h.out.calls, [])

    def test_crumb_estimate_fits_no_planner_call(self):
        h = H(reply=lambda s, g: Req(route(s, g, 60.0)), trail_m=30.0)
        est = trail_return_s(h.ctx, 12.0, 6.0)
        self.assertLess(200.0 + est, 1500.0)
        for t in range(200, 400, 1):
            self.assertIsNone(h.at(float(t)))
        self.assertEqual(h.out.calls, [])
        self.assertEqual(h.notes('BUDGET'), [])

    def test_short_map_route_keeps_exploring_and_rechecks_each_period(self):
        h = H(reply=lambda s, g: Req(route(s, g, 15.0)), trail_m=80.0)
        est = trail_return_s(h.ctx, 12.0, 6.0)
        t0 = 1500.0 - est + 1.0             # the crumb test fires here
        self.assertIsNone(h.at(t0))
        self.assertEqual(len(h.out.calls), 1)
        self.assertEqual(h.out.calls[0][1], h.goal)
        self.assertIsNone(h.at(t0 + 0.1))   # answer polled: map route fits
        self.assertEqual(len(h.notes('BUDGET: map route')), 1)
        self.assertAlmostEqual(h.ctx.budget['map_s'], h.map_s(15.0), places=6)
        for k in range(1, 30):             # under a period: no new request
            self.assertIsNone(h.at(t0 + 0.1 + k * 0.5))
        self.assertEqual(len(h.out.calls), 1)
        self.assertIsNone(h.at(t0 + h.p.budget_return['check_period_s'] + 0.2))
        self.assertEqual(len(h.out.calls), 2)

    def test_long_map_route_returns_one_period_ahead(self):
        L = 40.0
        h = H(reply=lambda s, g: Req(route(s, g, L)), trail_m=120.0)
        need = h.map_s(L)
        per = h.p.budget_return['check_period_s']
        trip = 1500.0 - need - per           # the map test says "go" from here on
        est = trail_return_s(h.ctx, 12.0, 6.0)
        self.assertLess(1500.0 - est, trip - 3 * per)   # the crumb test fired well before
        t, r = 1500.0 - est + 1.0, None
        while r is None and t < 1499.0:
            r = h.at(t)
            t += 0.5
        self.assertEqual(r, 'mission budget')
        self.assertTrue(h.ctx.handover_needed)
        self.assertGreaterEqual(t - 0.5, trip - 1e-6)
        self.assertLessEqual(t - 0.5, trip + per + 1.0)    # within one check period of the trip
        self.assertEqual(len(h.notes('ending the exploration')), 1)
        self.assertTrue(h.notes('RETURN required: mission budget'))

    def test_planner_unavailable_falls_back_after_map_wait(self):
        h = H(reply=None, trail_m=80.0)
        est = trail_return_s(h.ctx, 12.0, 6.0)
        t0 = 1500.0 - est + 1.0
        wait = h.p.budget_return['map_wait_s']
        t, r = t0, None
        while r is None and t < 1499.0:
            r = h.at(t)
            t += 0.5
        self.assertEqual(r, 'mission budget')
        self.assertAlmostEqual(t - 0.5 - t0, wait, delta=0.6)
        self.assertTrue(h.notes('no usable map route for'))

    def test_failed_plan_falls_back_after_map_wait(self):
        h = H(reply=Req(None, error='no route'), trail_m=80.0)
        est = trail_return_s(h.ctx, 12.0, 6.0)
        t0 = 1500.0 - est + 1.0
        t, r = t0, None
        while r is None and t < 1499.0:
            r = h.at(t)
            t += 0.5
        self.assertEqual(r, 'mission budget')
        self.assertAlmostEqual(t - 0.5 - t0, h.p.budget_return['map_wait_s'], delta=0.6)
        self.assertTrue(h.notes('no usable map route (no route)'))

    def test_plan_missing_the_goal_is_not_used(self):
        h = H(reply=lambda s, g: Req(route(s, (g[0] + 2.0, g[1]), 15.0)), trail_m=80.0)
        est = trail_return_s(h.ctx, 12.0, 6.0)
        t0 = 1500.0 - est + 1.0
        h.at(t0)
        h.at(t0 + 0.1)
        self.assertTrue(h.notes('plan misses the goal'))
        self.assertIsNone(h.ctx.budget['map_t'])

    def test_drift_shift_never_asks_and_crumbs_decide(self):
        h = H(reply=lambda s, g: Req(route(s, g, 15.0)), trail_m=80.0)
        h.c.drift_shift = lambda: (0.3, 0.0)
        est = trail_return_s(h.ctx, 12.0, 6.0)
        t0 = 1500.0 - est + 1.0
        t, r = t0, None
        while r is None and t < 1499.0:
            r = h.at(t)
            t += 0.5
        self.assertEqual(r, 'mission budget')
        self.assertEqual(h.out.calls, [])

    def test_shift_after_a_map_answer_makes_it_stale(self):
        shift = [(0.0, 0.0)]
        h = H(reply=lambda s, g: Req(route(s, g, 15.0)), trail_m=80.0)
        h.c.drift_shift = lambda: shift[0]
        est = trail_return_s(h.ctx, 12.0, 6.0)
        t0 = 1500.0 - est + 1.0
        h.at(t0)
        h.at(t0 + 0.1)
        self.assertIsNotNone(h.ctx.budget['map_t'])
        shift[0] = (0.3, 0.0)
        # the crumb test fired more than map_wait_s ago once we are past it: crumbs decide
        r = h.at(t0 + h.p.budget_return['map_wait_s'] + 1.0)
        self.assertEqual(r, 'mission budget')

    def test_only_while_exploring(self):
        for phase in ('ENTRY_SEARCH', 'ENTRY_CONFIRMATION', 'RETURN', 'DESCEND'):
            h = H(reply=lambda s, g: Req(route(s, g, 60.0)), trail_m=200.0)
            h.ctx.phase = phase
            for t in range(1000, 1300, 5):
                h.at(float(t))
            self.assertNotEqual(h.ctx.return_reason, 'mission budget', phase)
            self.assertEqual(h.out.calls, [], phase)

    def test_clock_reserve_still_wins_at_its_time(self):
        h = H(reply=lambda s, g: Req(route(s, g, 15.0)), trail_m=30.0)
        self.assertIsNone(h.at(1499.0))     # the crumb test fires here: a request goes out
        self.assertEqual(h.at(1500.0), 'mission clock reserve')

    def test_crumb_estimate_fitting_again_resets(self):
        h = H(reply=None, trail_m=80.0)
        est = trail_return_s(h.ctx, 12.0, 6.0)
        t0 = 1500.0 - est + 1.0
        h.at(t0)
        self.assertIsNotNone(h.ctx.budget['due_t'])
        h.ctx.budget['trail_s'], h.ctx.budget['trail_t'] = 10.0, t0 + 1.0   # e.g. came back closer
        h.at(t0 + 1.5)
        self.assertIsNone(h.ctx.budget['due_t'])

    def test_failed_answers_after_a_good_one_keep_it_for_map_wait(self):
        """Review finding 1: one good answer, then failures. The good estimate (fits) keeps the
        exploration going until map_wait_s after it arrived; only then the crumbs decide."""
        replies = [Req(None, error='empty plan')]
        good = [True]

        def reply(s, g):
            if good[0]:
                good[0] = False
                return Req(route(s, g, 15.0))
            return replies[0]
        h = H(reply=reply, trail_m=80.0)
        est = trail_return_s(h.ctx, 12.0, 6.0)
        t0 = 1500.0 - est + 1.0
        wait = h.p.budget_return['map_wait_s']
        t, r = t0, None
        while r is None and t < 1499.0:
            r = h.at(t)
            t += 0.5
        self.assertEqual(r, 'mission budget')
        t_cut = t - 0.5
        self.assertGreaterEqual(t_cut, t0 + 0.5 + wait - 1e-6)    # not before the good one expired
        self.assertLessEqual(t_cut, t0 + 0.5 + wait + 1.0)
        self.assertGreaterEqual(len(h.out.calls), 3)               # retried every period meanwhile
        self.assertTrue(h.notes('no usable map route for'))

    def test_unanswered_request_is_dropped_and_asked_again(self):
        h = H(reply=Req(None, done=False), trail_m=80.0)
        est = trail_return_s(h.ctx, 12.0, 6.0)
        t0 = 1500.0 - est + 1.0
        per = h.p.budget_return['check_period_s']
        h.at(t0)
        self.assertEqual(len(h.out.calls), 1)
        h.at(t0 + per - 0.5)
        self.assertEqual(len(h.out.calls), 1)
        h.at(t0 + per + 0.5)                 # dropped (no answer in a period) and sent again
        self.assertEqual(len(h.out.calls), 2)
        self.assertTrue(h.notes('no plan_home answer'))

    def test_distance_flown_since_the_answer_counts(self):
        L = 15.0
        h = H(reply=lambda s, g: Req(route(s, g, L)), trail_m=80.0)
        est = trail_return_s(h.ctx, 12.0, 6.0)
        t0 = 1500.0 - est + 1.0
        h.at(t0)
        self.assertIsNone(h.at(t0 + 0.1))
        b = h.p.budget_return
        slack = 1500.0 - (t0 + 0.2) - h.map_s(L) - b['check_period_s']
        self.assertGreater(slack, 0.0)
        far = slack * b['route_speed_mps'] + 1.0           # this far from the planned start
        h.c.pose = (12.0, 6.0 + far, 1.2)
        h.ctx.budget['trail_t'] = None
        h.ctx.crumbs.record(12.0, 6.0 + far)
        self.assertEqual(h.at(t0 + 0.2), 'mission budget')
        self.assertTrue(h.notes('flown since'))

    def test_fuel_gone_stops_fuel_itself(self):
        h = H(reply=None, trail_m=80.0)
        h.ctx.fuel_recovering = True
        est = trail_return_s(h.ctx, 12.0, 6.0)
        t, r = 1500.0 - est + 1.0, None
        while r is None and t < 1499.0:
            r = h.at(t)
            t += 0.5
        self.assertEqual(r, 'mission budget')
        self.assertFalse(h.ctx.handover_needed)
        self.assertIn('stop_exploration', h.out.would)

    def test_budget_beats_a_plateau_on_the_same_tick(self):
        h = H(reply=None, trail_m=80.0)
        h.p.plateau_force = True
        est = trail_return_s(h.ctx, 12.0, 6.0)
        t0 = 1500.0 - est + 1.0
        h.at(t0)
        h.ctx.plateau_would = True
        self.assertEqual(h.at(t0 + h.p.budget_return['map_wait_s'] + 0.5), 'mission budget')

    def test_param_guards(self):
        y = dict(YAML)
        y['mission_bt'] = dict(YAML['mission_bt'])
        y['mission_bt']['budget_return'] = True            # scalar: defaults (off), no crash

        def g(key, default):
            node = {'nidar': y}
            for part in key.strip('/').split('/'):
                if not isinstance(node, dict) or part not in node:
                    return default
                node = node[part]
            return node
        p = params.load(g)
        self.assertFalse(p.budget_return['enabled'])
        y['mission_bt']['budget_return'] = {'enabled': 'true', 'check_period_s': 10.0,
                                            'map_wait_s': 5.0, 'trail_period_s': 0.0}
        p = params.load(g)
        self.assertTrue(p.budget_return['enabled'])
        self.assertGreaterEqual(p.budget_return['map_wait_s'], 21.0)
        self.assertGreaterEqual(p.budget_return['trail_period_s'], 0.1)

    def test_run3_numbers(self):
        """Run 3: the crumb estimate at the plateau was 432 s for a 38.5 m map route. With that
        route the map test ends the exploration near 1500 - (38.5 + tail) / 0.14 - 120 - 15 s,
        about 1060 s, not at 1239 s."""
        h = H(reply=lambda s, g: Req(route(s, g, 38.5)), trail_m=56.0)
        need = h.map_s(38.5)
        self.assertGreater(need, 380.0)
        self.assertLess(1500.0 - need - h.p.budget_return['check_period_s'], 1239.0 - 100.0)


if __name__ == '__main__':
    unittest.main()
