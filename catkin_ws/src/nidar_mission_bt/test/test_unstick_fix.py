#!/usr/bin/env python3
"""2026-11-28 un-stick fix (wall strike 20261128_191917): (a) the back-off keeps the current yaw,
(b) a stuck flag FUEL only holds for hysteresis (/exploration/stuck_clear) starts no back-off and
a fresh stuck report restarts the clock, (c) the target is chosen by PATH length backwards along
the flown trail."""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
sys.path.insert(0, os.path.dirname(__file__))

from nidar_mission_bt import logic                                          # noqa: E402
import test_active as ta                                                    # noqa: E402


def line(a, b, step=0.5):
    n = max(1, int(round(math.hypot(b[0] - a[0], b[1] - a[1]) / step)))
    return [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(n + 1)]


def trail(pts):
    cr = logic.Breadcrumbs(0.4, 0.05)
    for x, y in pts:
        cr.record(x, y)
    return cr


class TestBackoffRoute(unittest.TestCase):
    def test_path_length_back_along_a_straight_trail(self):
        cr = trail(line((0, 0), (5, 0)))
        route = cr.backoff_route(5.0, 0.0, 1.2)
        self.assertTrue(route)
        self.assertGreaterEqual(logic.path_length([(5.0, 0.0)] + route), 1.2)
        self.assertLess(logic.path_length([(5.0, 0.0)] + route), 1.2 + 0.5 + 1e-9)
        self.assertTrue(all(x <= 5.0 for x, _ in route))
        self.assertLess(route[-1][0], 4.0)

    def test_u_turn_picks_the_flown_path_not_a_straight_line_crumb(self):
        # out along y=0 to x=2, up 0.4, back along y=0.4: the crumb (1.0, 0) is only 0.6 m
        # (straight) from the vehicle at (1.5, 0.4) but 1.9 m back along the flown path.
        cr = trail(line((0, 0), (2, 0)) + line((2, 0.4), (1.5, 0.4)))
        route = cr.backoff_route(1.5, 0.4, 1.2)
        self.assertTrue(route)
        self.assertIn((2.0, 0.4), route, 'the corner of the flown path is flown through')
        self.assertEqual(route[-1], (1.5, 0.0))
        self.assertLess(route.index((2.0, 0.4)), route.index((2.0, 0.0)))
        self.assertGreaterEqual(logic.path_length([(1.5, 0.4)] + route), 1.2)

    def test_never_ends_ahead_of_the_vehicle(self):
        cr = trail(line((0, 0), (2, 0)) + line((2, 0.4), (1.5, 0.4)))
        # 1.9 m of path ends at (1.0, 0), 0.5 m ahead (west) of the vehicle moving west: rejected,
        # and so is every crumb further on (all ahead): no route rather than a route into the wall.
        self.assertIsNone(cr.backoff_route(1.5, 0.4, 1.9))

    def test_too_little_trail_and_foreign_tags(self):
        self.assertIsNone(trail(line((0, 0), (0.6, 0))).backoff_route(0.6, 0.0, 1.2))
        self.assertIsNone(logic.Breadcrumbs(0.4, 0.05).backoff_route(0.0, 0.0, 1.2))
        cr = logic.Breadcrumbs(0.4, 0.05)
        for x, y in line((0, 0), (3, 0)):
            cr.record(x, y, tag=(0.5, 0.0))      # laid under another drift shift
        self.assertIsNone(cr.backoff_route(3.0, 0.0, 1.2, tag=(0.0, 0.0)))
        self.assertTrue(cr.backoff_route(3.0, 0.0, 1.2, tag=(0.5, 0.0)))


class TestUnstickFix(unittest.TestCase):
    def setUp(self):
        self.h = ta.TestActive('test_active_mode_and_rate')

    def test_held_flag_never_starts_a_backoff(self):
        s = ta.Sim()
        self.h.lay_trail(s)
        s.c.on_fuel_stuck(s.t, True)
        s.c.on_fuel_stuck_clear(s.t, True)           # FUEL: route found, flag only held
        self.assertEqual(s.c.fuel_stuck_for(), 0.0)
        self.h.track(s, s.p.unstick_after_s + 10.0)
        self.assertEqual(s.ctx.unsticks, 0)
        self.assertFalse(s.ctx.unsticking)

    def test_fresh_stuck_evidence_restarts_the_clock(self):
        s = ta.Sim()
        self.h.lay_trail(s)
        s.c.on_fuel_stuck(s.t, True)
        self.h.track(s, s.p.unstick_after_s - 1.0)
        s.c.on_fuel_stuck_clear(s.t, True)           # held ...
        self.h.track(s, 5.0)
        s.c.on_fuel_stuck_clear(s.t, False)          # ... then stuck again (fresh reason)
        self.assertAlmostEqual(s.c.fuel_stuck_for(), 0.0, places=6)
        self.h.track(s, s.p.unstick_after_s - 0.5)
        self.assertEqual(s.ctx.unsticks, 0, 'a full unstick_after_s of fresh evidence is needed')
        self.h.track(s, 1.0)
        self.assertEqual(s.ctx.unsticks, 1)

    def test_without_stuck_clear_topic_the_flag_alone_counts(self):
        s = ta.Sim()
        self.assertIsNone(s.c.fuel_stuck_clear)
        self.h.lay_trail(s)
        s.c.on_fuel_stuck(s.t, True)
        self.h.track(s, s.p.unstick_after_s + 1.0)
        self.assertEqual(s.ctx.unsticks, 1)

    def test_backoff_keeps_the_current_yaw(self):
        s = ta.Sim()
        self.h.lay_trail(s)
        s.motion.entry_yaw = math.radians(108.0)     # the old code turned to this
        s.c.on_pose(s.t, s.pose[0], s.pose[1], s.pose[2], 0.0)
        s.c.on_fuel_stuck(s.t, True)
        n0 = len(s.out.cmds)
        self.h.track(s, s.p.unstick_after_s + 0.5)
        self.assertTrue(s.ctx.unsticking)
        self.h.until_handed_back(s)
        yaws = [c['yaw'] for _, c in s.out.cmds[n0:]]
        self.assertTrue(yaws)
        self.assertTrue(all(abs(y) < 1e-9 for y in yaws), 'no yaw command but the held 0 deg: %s'
                        % sorted(set(round(y, 3) for y in yaws)))
        self.assertTrue(any('yaw held 0 deg' in t for _, t in s.ctx.notes))

    def test_backoff_flies_the_crumb_path_and_ends_behind(self):
        s = ta.Sim()
        self.h.lay_trail(s)
        x0 = s.pose[0]
        s.c.on_fuel_stuck(s.t, True)
        self.h.track(s, s.p.unstick_after_s + 0.5)
        self.h.until_handed_back(s)
        self.assertLess(s.pose[0], x0 - s.p.unstick_backoff_m + 0.2)
        self.assertTrue(any('crumbs, path' in t for _, t in s.ctx.notes))


class TestFuelHeldCache(unittest.TestCase):
    def test_clear_event_semantics(self):
        from nidar_mission_bt.cache import StateCache
        from nidar_mission_bt import params
        c = StateCache(params.load(ta.get))
        c.now = 10.0
        c.on_fuel_stuck(10.0, True)
        c.now = 20.0
        self.assertAlmostEqual(c.fuel_stuck_for(), 10.0)
        c.on_fuel_stuck_clear(20.0, True)
        c.now = 25.0
        self.assertEqual(c.fuel_stuck_for(), 0.0)
        c.on_fuel_stuck_clear(25.0, False)
        c.now = 27.0
        self.assertAlmostEqual(c.fuel_stuck_for(), 2.0)
        c.on_fuel_stuck(27.0, False)
        self.assertEqual(c.fuel_stuck_for(), 0.0)


if __name__ == '__main__':
    unittest.main()
