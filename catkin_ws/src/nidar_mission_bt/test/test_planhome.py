#!/usr/bin/env python3
"""2026-11-27: RETURN route from /planning/plan_home (FUEL's map A*), the crumb-graph fallback,
the trail fallback, replanning, and return_planner.enabled = false = the old trail exactly."""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
sys.path.insert(0, os.path.dirname(__file__))

from py_trees.common import Status                                          # noqa: E402

from nidar_mission_bt import logic                                          # noqa: E402
from nidar_mission_bt.behaviours import FollowBreadcrumbs                   # noqa: E402
from test_padreturn import return_sim, fly_return                           # noqa: E402

DOOR = (2.0, 0.0)


class Req(object):
    def __init__(self, result=None, done=True, error=None):
        self.result, self.done, self.error = result, done, error


class FakePlanner(object):
    """Stands in for ActiveOutputs.plan_home; records every request."""

    def __init__(self, *replies):
        self.replies = list(replies)
        self.calls = []

    def __call__(self, start, goal, service, wait_s, z=None, tolerance=0.0):
        self.calls.append((start, goal, service, wait_s, z, tolerance))
        r = self.replies.pop(0) if len(self.replies) > 1 else self.replies[0]
        return r() if callable(r) else r


def lay(cr, pts):
    for x, y in pts:
        cr.record(x, y)


def line(a, b, step=0.5):
    n = max(1, int(round(math.hypot(b[0] - a[0], b[1] - a[1]) / step)))
    return [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(n + 1)]


def dead_end_trail():
    """Out along y=0, up a 4 m dead-end branch and back down 0.45 m beside it (not loop-cut at
    0.3 m, but joined in the crumb graph at 0.6 m), then on to x=12."""
    return (line((2.5, 0.0), (8.0, 0.0)) + line((8.0, 0.5), (8.0, 4.0))
            + line((8.45, 4.0), (8.45, 0.45)) + line((9.0, 0.45), (12.0, 0.45)))


def planner_sim(trail=None, enabled=True):
    s = return_sim([], door=DOOR)
    s.ctx.crumbs = logic.Breadcrumbs(s.p.crumb_spacing, s.p.crumb_loop_radius)
    lay(s.ctx.crumbs, trail if trail is not None else dead_end_trail())
    s.p.return_planner['enabled'] = enabled
    return s


def start_leaf(s, pos):
    leaf = FollowBreadcrumbs('r', s.ctx)
    s.c.now = s.t
    s.c.on_pose(s.t, pos[0], pos[1], 1.2, 0.0)
    leaf.initialise()
    return leaf


def tick(s, leaf, pos, n=1):
    r = None
    for _ in range(n):
        s.t += s.ctx.dt
        s.c.now = s.t
        s.c.on_odom(s.t)
        s.c.on_pose(s.t, pos[0], pos[1], 1.2, 0.0)
        r = leaf.update()
    return r


def notes(s, text):
    return [n[1] for n in s.ctx.notes if text in n[1]]


class TestLogic(unittest.TestCase):
    def test_resample_keeps_corners_and_spacing(self):
        pts = [(0.0, 0.0), (2.0, 0.0), (2.0, 0.3), (2.0, 3.0)]
        out = logic.resample(pts, 0.6)
        for p in pts:
            self.assertTrue(any(math.hypot(p[0] - q[0], p[1] - q[1]) < 1e-9 for q in out), p)
        gaps = [math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(out, out[1:])]
        self.assertLessEqual(max(gaps), 0.6 + 1e-9)
        self.assertGreater(min(gaps), 0.0)
        self.assertAlmostEqual(logic.path_length(out), logic.path_length(pts), places=9)
        self.assertEqual(logic.resample([], 0.6), [])
        self.assertEqual(logic.resample([(1.0, 2.0)], 0.6), [(1.0, 2.0)])

    def test_history_is_append_only_while_the_trail_is_loop_cut(self):
        cr = logic.Breadcrumbs(0.5, 0.3)
        loop = line((0, 0), (3, 0)) + line((3, 0.5), (3, 2)) + line((2.5, 2), (0, 2)) + \
            line((0, 1.5), (0, 0.0))
        lay(cr, loop)
        self.assertLess(len(cr.crumbs), len(cr.history))      # the loop was cut
        self.assertEqual(len(cr.history), len(cr.history_tags))
        self.assertEqual(cr.history[0], (0.0, 0.0))

    def test_crumb_graph_skips_the_dead_end(self):
        cr = logic.Breadcrumbs(0.5, 0.3)
        lay(cr, dead_end_trail())
        trail = list(reversed(cr.crumbs))
        pts, tags = logic.crumb_graph_route(cr.history, cr.history_tags, (2.6, 0.0), 0.6)
        self.assertEqual(pts[0], cr.history[-1])
        self.assertEqual(pts[-1], (2.5, 0.0))
        self.assertEqual(len(tags), len(pts))
        self.assertLess(logic.path_length(pts), logic.path_length(trail) - 5.0)
        # every hop is a flown edge or a link shorter than 0.6 m
        for a, b in zip(pts, pts[1:]):
            self.assertLessEqual(math.hypot(b[0] - a[0], b[1] - a[1]), 0.6 + 1e-9)
        self.assertIsNone(logic.crumb_graph_route([(1.0, 1.0)], [(0, 0)], (0, 0), 0.6))

    def test_crumb_graph_never_links_across_a_drift_shift(self):
        """Reviewer case (cg.py): a 50 mm wall along y=0. Pass 1 east at true y=+0.5 (tag 0),
        round the wall end, pass 2 west at true y=-0.5 after a (0, +0.5) shift was applied, so
        LIO reads y=0.0 there (tag (0, 0.5)). In raw LIO the passes are 0.5 m apart and the old
        graph linked them straight through the wall."""
        pts, tags = [], []
        for k in range(19):
            pts.append((3 + 0.5 * k, 0.5))
            tags.append((0.0, 0.0))
        for k in range(1, 4):
            pts.append((12.5, 0.5 - 0.5 * k))
            tags.append((0.0, 0.0))
        for k in range(18):
            pts.append((12 - 0.5 * k, 0.0))
            tags.append((0.0, 0.5))
        P, T = logic.crumb_graph_route(pts, tags, (2.6, 0.5), 0.5)
        true = [(p[0] - t[0], p[1] - t[1]) for p, t in zip(P, T)]
        for a, b in zip(true, true[1:]):
            if a[0] < 12.25 and b[0] < 12.25:              # the wall spans x 3..12
                self.assertEqual(a[1] > 0, b[1] > 0, 'crosses the wall: %s -> %s' % (a, b))
        self.assertAlmostEqual(true[-1][0], 3.0)           # went round the wall end
        self.assertGreater(len(P), 30)
        # same-tag crumbs still link
        same = logic.crumb_graph_route(pts, [(0.0, 0.0)] * len(pts), (2.6, 0.5), 0.6)
        self.assertLess(len(same[0]), 10)


class TestPlannedReturn(unittest.TestCase):
    def test_disabled_is_the_old_trail_exactly(self):
        s = planner_sim(enabled=False)
        fake = s.out.plan_home = FakePlanner(Req([(12.0, 0.45), (2.6, 0.0)]))
        leaf = start_leaf(s, (12.0, 0.45))
        old = s.ctx.crumbs.home_waypoints(*DOOR)
        old[-1] = s.ctx.pad_xy
        self.assertEqual(leaf.path.wps, old)
        self.assertEqual(leaf.tags, s.ctx.crumbs.home_tags())
        self.assertEqual(fake.calls, [])
        self.assertEqual(notes(s, 'RETURN')[-1],
                         'RETURN: %d waypoints (%d crumbs)' % (len(old), len(s.ctx.crumbs.crumbs)))

    def test_planned_path_is_used(self):
        s = planner_sim()
        plan = [(12.0, 0.45), (9.0, 0.45), (2.6, 0.0)]
        fake = s.out.plan_home = FakePlanner(Req(plan))
        leaf = start_leaf(s, (12.0, 0.45))
        self.assertEqual(len(fake.calls), 1)
        start, goal, service, _, z, tol = fake.calls[0]
        self.assertEqual(start, (12.0, 0.45))
        self.assertAlmostEqual(goal[0], DOOR[0] + 0.6)     # inside the door (+x)
        self.assertAlmostEqual(goal[1], DOOR[1])
        self.assertEqual(service, '/planning/plan_home')
        self.assertEqual(z, s.p.cruise_z_camera_init)
        self.assertEqual(tol, 0.15)
        tick(s, leaf, (12.0, 0.45))
        self.assertEqual(leaf.source, 'map')
        tail = [(2.5, 0.0), (2.0, 0.0), (1.0, 0.0), s.ctx.pad_xy]
        self.assertEqual(leaf.base[-4:], tail)
        self.assertEqual(leaf.base[:-4], logic.resample(plan, 0.3))
        self.assertTrue(all(t == (0.0, 0.0) for t in leaf.tags))
        n = len(leaf.base) - 4
        # (9, 0.45) turns by ~4 deg: not a corner; the last planned point is one
        self.assertEqual(leaf.path.accepts, [s.p.return_accept] * (n - 1) + [0.15]
                         + [s.p.return_accept] * 4)
        self.assertEqual(leaf.corners, {n - 1, n, n + 1, n + 2, n + 3})
        self.assertTrue(notes(s, 'RETURN: planned %d waypoints' % len(leaf.base)))
        self.assertIn('trail would be %d crumbs' % len(s.ctx.crumbs.crumbs),
                      notes(s, 'RETURN: planned')[0])

    def test_planned_route_flies_home_faster_than_the_trail(self):
        times = {}
        for enabled in (False, True):
            s = planner_sim(enabled=enabled)
            s.out.plan_home = FakePlanner(Req([(12.0, 0.45), (2.6, 0.0)]))
            s.p.max_return_duration = 200.0
            r, t, leaf, pos = fly_return(s, (12.0, 0.45), 200.0)
            self.assertEqual(r, Status.SUCCESS)
            self.assertLess(math.hypot(pos[0] - s.ctx.pad_xy[0], pos[1] - s.ctx.pad_xy[1]), 0.4)
            times[enabled] = t
        self.assertLess(times[True], 0.7 * times[False])

    def test_applied_shift_skips_the_map_route(self):
        """The map is laid in the drifted LIO frame and is untagged: with a shift applied the
        tree does not ask for a map route; the tag-compensated crumb graph flies instead."""
        s = planner_sim()
        s.c.drift_shift = lambda: (0.2, -0.1)
        fake = s.out.plan_home = FakePlanner(Req([(12.0, 0.45), (2.6, 0.0)]))
        leaf = start_leaf(s, (12.0, 0.45))
        self.assertEqual(fake.calls, [])
        self.assertEqual(leaf.source, 'crumb-graph')
        self.assertIn('drift shift is applied', notes(s, 'RETURN: crumb-graph')[0])

    def test_shift_during_a_map_route_switches_to_the_crumb_graph(self):
        s = planner_sim()
        shift = [(0.0, 0.0)]
        s.c.drift_shift = lambda: shift[0]
        fake = s.out.plan_home = FakePlanner(Req([(12.0, 0.45), (2.6, 0.0)]))
        leaf = start_leaf(s, (12.0, 0.45))
        tick(s, leaf, (12.0, 0.45))
        self.assertEqual(leaf.source, 'map')
        deadline = leaf.path.deadline
        shift[0] = (0.0, 0.3)
        tick(s, leaf, (11.0, 0.45))
        self.assertEqual(leaf.source, 'crumb-graph')
        self.assertEqual(len(fake.calls), 1)               # switched, not replanned
        self.assertEqual(leaf.path.deadline, deadline)
        self.assertTrue(notes(s, 'applied during the map route'))

    def test_plan_ending_away_from_the_goal_is_not_used(self):
        s = planner_sim()
        s.out.plan_home = FakePlanner(Req([(12.0, 0.45), (3.0, 0.3)]))
        leaf = start_leaf(s, (12.0, 0.45))
        tick(s, leaf, (12.0, 0.45))
        self.assertEqual(leaf.source, 'crumb-graph')
        self.assertIn('plan ends 0.50 m from the goal', notes(s, 'RETURN: crumb-graph')[0])

    def test_planned_corners_are_not_cut(self):
        """Follower vs an L corner (reviewer cut.py): 0.3 m resample + 0.15 m interior accept
        keeps the vehicle within 0.12 m of the planned polyline; 0.6 m / 0.35 m did not."""
        def dseg(p, a, b):
            dx, dy = b[0] - a[0], b[1] - a[1]
            t = max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / (dx * dx + dy * dy)))
            return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)

        def worst(resample_m, accept):
            s = planner_sim()
            s.p.return_planner['resample_m'] = resample_m
            s.p.return_planner['interior_accept_m'] = accept
            plan = [(7.0, 4.0), (7.0, 0.0), (2.6, 0.0)]
            s.out.plan_home = FakePlanner(Req(plan))
            pos = [7.0, 4.0]
            leaf = start_leaf(s, pos)
            w = 0.0
            for _ in range(int(60.0 / s.ctx.dt)):
                n = len(s.out.cmds)
                if tick(s, leaf, pos) == Status.SUCCESS or leaf.path.i >= len(leaf.path.wps) - 4:
                    break
                if len(s.out.cmds) > n:
                    c = s.out.cmds[-1][1]
                    vx, vy = 1.2 * (c['x'] - pos[0]), 1.2 * (c['y'] - pos[1])
                    v = math.hypot(vx, vy)
                    if v > 0.6:
                        vx, vy = vx * 0.6 / v, vy * 0.6 / v
                    pos[0] += vx * s.ctx.dt
                    pos[1] += vy * s.ctx.dt
                w = max(w, min(dseg(pos, plan[0], plan[1]), dseg(pos, plan[1], plan[2])))
            self.assertEqual(leaf.source, 'map')
            return w
        new, old = worst(0.3, 0.15), worst(0.6, 0.35)
        self.assertLess(new, 0.12)
        self.assertLess(new, old)


class TestFallbacks(unittest.TestCase):
    def test_no_service_falls_back_to_the_crumb_graph(self):
        s = planner_sim()                       # Recorder: NullOutputs.plan_home -> None
        leaf = start_leaf(s, (12.0, 0.45))
        self.assertEqual(leaf.source, 'crumb-graph')
        self.assertIsNone(leaf.pending)
        trail = list(reversed(s.ctx.crumbs.crumbs))
        self.assertLess(logic.path_length(leaf.base[:-4]), logic.path_length(trail) - 5.0)
        self.assertEqual(leaf.base[-4:], [(2.5, 0.0), (2.0, 0.0), (1.0, 0.0), s.ctx.pad_xy])
        self.assertIn('planner service unavailable', notes(s, 'RETURN: crumb-graph')[0])

    def test_empty_plan_falls_back_to_the_crumb_graph(self):
        s = planner_sim()
        s.out.plan_home = FakePlanner(Req(None, error='empty plan'))
        leaf = start_leaf(s, (12.0, 0.45))
        tick(s, leaf, (12.0, 0.45))
        self.assertEqual(leaf.source, 'crumb-graph')
        self.assertIn('empty plan', notes(s, 'RETURN: crumb-graph')[0])

    def test_no_answer_holds_then_falls_back_after_the_timeout(self):
        s = planner_sim()
        s.out.plan_home = FakePlanner(Req(None, done=False))
        leaf = start_leaf(s, (12.0, 0.45))
        n0 = len(s.out.cmds)
        tick(s, leaf, (12.0, 0.45), int(1.5 / s.ctx.dt))
        self.assertEqual(leaf.source, 'trail')
        self.assertIsNotNone(leaf.pending)
        self.assertGreater(len(s.out.cmds), n0)            # holding, not silent
        c = s.out.cmds[-1][1]
        self.assertAlmostEqual(c['x'], 12.0, delta=0.05)
        tick(s, leaf, (12.0, 0.45), int(1.0 / s.ctx.dt))
        self.assertIsNone(leaf.pending)
        self.assertEqual(leaf.source, 'crumb-graph')
        self.assertIn('no answer in 2.0 s', notes(s, 'RETURN: crumb-graph')[0])

    def test_no_crumb_route_falls_back_to_the_trail(self):
        s = return_sim([(2.5 + 0.5 * k, 0.0) for k in range(10)], door=DOOR)
        s.p.return_planner['enabled'] = True    # history is empty: no crumb graph
        leaf = start_leaf(s, (7.0, 0.0))
        old = s.ctx.crumbs.home_waypoints(*DOOR)
        old[-1] = s.ctx.pad_xy
        self.assertEqual(leaf.source, 'trail')
        self.assertEqual(leaf.path.wps, old)
        self.assertEqual(leaf.tags, s.ctx.crumbs.home_tags())
        self.assertTrue(notes(s, 'crumb graph has no route'))


class TestReplan(unittest.TestCase):
    def planned(self):
        s = planner_sim()
        fake = s.out.plan_home = FakePlanner(Req([(12.0, 0.45), (9.0, 0.45), (2.6, 0.0)]))
        leaf = start_leaf(s, (12.0, 0.45))
        tick(s, leaf, (12.0, 0.45))
        self.assertEqual(leaf.source, 'map')
        return s, fake, leaf

    def test_two_stuck_backoffs_replan_from_the_current_pose(self):
        s, fake, leaf = self.planned()
        leaf.plan_backoffs = 1
        tick(s, leaf, (11.0, 0.45))
        self.assertEqual(len(fake.calls), 1)               # one back-off: no replan yet
        leaf.plan_backoffs = 2
        fake.replies = [Req([(11.0, 0.45), (2.6, 0.0)])]
        tick(s, leaf, (11.0, 0.45))                         # request out, holding
        self.assertIsNotNone(leaf.pending)
        tick(s, leaf, (11.0, 0.45))                         # reply taken
        self.assertEqual(len(fake.calls), 2)
        self.assertEqual(fake.calls[1][0], (11.0, 0.45))
        self.assertEqual(leaf.replans, 1)
        self.assertEqual(leaf.base[:-4], logic.resample([(11.0, 0.45), (2.6, 0.0)], 0.3))
        self.assertGreaterEqual(leaf.path.i, 1)            # first point reached at once
        self.assertTrue(notes(s, 'RETURN replan 1/3: 2 stuck back-offs'))
        self.assertTrue(notes(s, 'RETURN replan 1/3: planned'))

    def test_replans_are_capped(self):
        s, fake, leaf = self.planned()
        deadline = leaf.path.deadline
        fake.replies = [Req([(11.0, 0.45), (2.6, 0.0)])]
        for k in range(5):
            leaf.plan_backoffs = 2
            tick(s, leaf, (11.0, 0.45), 2)
        self.assertEqual(leaf.replans, 3)
        self.assertEqual(len(fake.calls), 4)
        self.assertEqual(leaf.path.deadline, deadline)     # the deadline is not reset

    def test_stuck_timer_reset_on_a_new_route(self):
        s, fake, leaf = self.planned()
        leaf.stuck_since = s.c.now - 1.0
        leaf.plan_backoffs = 2
        fake.replies = [Req([(11.0, 0.45), (2.6, 0.0)])]
        tick(s, leaf, (11.0, 0.45))
        self.assertIsNone(leaf.stuck_since)

    def test_failed_replan_keeps_the_route(self):
        s, fake, leaf = self.planned()
        base = list(leaf.base)
        fake.replies = [Req(None, error='empty plan')]
        leaf.plan_backoffs = 2
        tick(s, leaf, (11.0, 0.45), 2)
        self.assertEqual(leaf.base, base)
        self.assertEqual(leaf.source, 'map')
        self.assertTrue(notes(s, 'RETURN replan 1/3 failed (empty plan)'))

    def test_backoffs_on_the_planned_route_are_counted(self):
        s, fake, leaf = self.planned()
        s.p.stuck_s = 0.5
        s.c.ground_speed = lambda: 0.0
        s.c.wall_push = lambda x, y, r: None
        tick(s, leaf, (11.0, 0.45), int(1.0 / s.ctx.dt))
        self.assertGreaterEqual(leaf.plan_backoffs, 1)


if __name__ == '__main__':
    unittest.main()
