#!/usr/bin/env python3
"""29 Nov fix 1 (slow_return_rca): a planned corner the flight envelope guard holds the vehicle
0.4-0.8 m off (the corner sits ~0.2 m from the true wall, interior_accept_m 0.15 is never met) is
accepted after corner_dwell_s when not closing in, ONLY if the straight segment to the next waypoint
keeps min_clear_m from the map. Every acceptance is logged."""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
sys.path.insert(0, os.path.dirname(__file__))

from nidar_mission_bt import logic                                          # noqa: E402
from test_planhome import (FakePlanner, Req, planner_sim, start_leaf, tick,  # noqa: E402
                           notes, line)

CORNER = (3.0, 0.0)             # planned corner: the route turns from -y to -x here
HELD = (3.0, 0.58)              # run 2: the vehicle sat 0.58 m from the corner


def corner_sim(corner=CORNER, far=3.0, wall_y=-0.46, map_on=True, **rp):
    """Map route (3.0, far) -> corner -> goal_inside (2.6, 0); the true wall is 0.2 m below the
    corner, the MAP wall (LIO offset 0.26 m further out) at wall_y."""
    s = planner_sim(trail=line((2.5, 0.0), (8.0, 0.0)), enabled=True)
    s.p.stuck_check = False
    s.p.stuck_escape = False
    s.p.return_planner['corner_hold_map_age_s'] = 1e9   # the 200 s holds below publish one map
    s.p.return_planner.update(rp)
    s.c.ground_speed = lambda: 0.0
    pts = line((corner[0], corner[1] + far), corner, step=0.3) + [(2.6, 0.0)]
    s.out.plan_home = FakePlanner(Req(pts))
    if map_on:
        s.c.on_map(s.t, [(0.5 + 0.05 * k, wall_y) for k in range(0, 100)])
    leaf = start_leaf(s, (corner[0], corner[1] + far))
    tick(s, leaf, (corner[0], corner[1] + far), 3)          # the plan is answered
    leaf.path.i = corner_index(leaf, corner)                # flown up to the corner
    return s, leaf


def corner_index(leaf, corner=CORNER):
    for k, w in enumerate(leaf.path.wps):
        if k in leaf.corners and math.hypot(w[0] - corner[0], w[1] - corner[1]) < 1e-6:
            return k
    raise AssertionError('corner not in route %r' % (leaf.path.wps,))


class TestHeldCorner(unittest.TestCase):
    def test_route_has_the_corner(self):
        s, leaf = corner_sim()
        self.assertEqual(leaf.source, 'map')
        k = leaf.path.i
        self.assertEqual(leaf.path.accepts[k], s.p.return_planner['interior_accept_m'])

    def test_held_0p58_m_for_200_s_advances(self):
        """run 2: held 0.58 m off the corner. Before: never; now: after corner_dwell_s."""
        s, leaf = corner_sim()
        k = corner_index(leaf)
        tick(s, leaf, HELD, int(200 / s.ctx.dt))
        self.assertGreater(leaf.path.i, k, 'still stuck on the corner')
        n = notes(s, 'held-corner accept')
        self.assertEqual(len(n), 1)
        self.assertIn('corner %d/' % k, n[0])
        self.assertEqual(leaf.held_accepts, 1)

    def test_not_before_corner_dwell_s(self):
        s, leaf = corner_sim()
        k = corner_index(leaf)
        tick(s, leaf, HELD, int(1.5 / s.ctx.dt))
        self.assertLessEqual(leaf.path.i, k)
        self.assertFalse(notes(s, 'held-corner accept'))

    def test_baseline_would_not_advance(self):
        s, leaf = corner_sim(corner_hold_accept_m=0.0)
        k = corner_index(leaf)
        tick(s, leaf, HELD, int(60 / s.ctx.dt))
        self.assertLessEqual(leaf.path.i, k)
        self.assertFalse(notes(s, 'held-corner'))

    def test_outside_the_hold_radius_never_advances(self):
        s, leaf = corner_sim()
        k = corner_index(leaf)
        tick(s, leaf, (3.0, 0.9), int(60 / s.ctx.dt))
        self.assertLessEqual(leaf.path.i, k)

    def test_segment_too_close_to_the_map_wall_is_refused_and_logged_once(self):
        s, leaf = corner_sim(wall_y=-0.30)          # next waypoint only 0.30 m from the map wall
        k = corner_index(leaf)
        tick(s, leaf, HELD, int(100 / s.ctx.dt))
        self.assertLessEqual(leaf.path.i, k)
        self.assertEqual(leaf.held_accepts, 0)
        n = notes(s, 'held-corner NOT accepted')
        self.assertEqual(len(n), 1, n)
        self.assertIn('m from a mapped wall', n[0])

    def test_closing_in_is_not_held(self):
        s, leaf = corner_sim()
        k = corner_index(leaf)
        y = 0.78
        for _ in range(int(8.0 / s.ctx.dt)):            # 0.78 -> 0.38 in 8 s: 0.05 m/s
            y -= 0.05 * s.ctx.dt
            tick(s, leaf, (3.0, y))
            self.assertEqual(leaf.held_accepts, 0)
        self.assertLessEqual(leaf.path.i, k)

    def test_no_map_next_waypoint_within_1m_advances(self):
        s, leaf = corner_sim(map_on=False)
        k = corner_index(leaf)
        tick(s, leaf, HELD, int(10 / s.ctx.dt))
        self.assertGreater(leaf.path.i, k)
        self.assertIn('no map', notes(s, 'held-corner accept')[0])

    def test_no_map_next_waypoint_beyond_1m_refused(self):
        s = planner_sim(trail=line((2.5, 0.0), (8.0, 0.0)), enabled=True)
        s.p.stuck_check = s.p.stuck_escape = False
        s.c.ground_speed = lambda: 0.0
        s.p.return_planner['resample_m'] = 5.0
        s.out.plan_home = FakePlanner(Req([(6.0, 3.0), (6.0, 0.0), (2.6, 0.0)]))
        leaf = start_leaf(s, (6.0, 3.0))
        tick(s, leaf, (6.0, 3.0), 3)
        k = leaf.path.i = corner_index(leaf, (6.0, 0.0))
        tick(s, leaf, (6.0, 0.58), int(30 / s.ctx.dt))
        self.assertLessEqual(leaf.path.i, k)
        self.assertIn('no map', notes(s, 'held-corner NOT accepted')[0])

    def test_inner_radius_behaviour_unchanged(self):
        s, leaf = corner_sim(wall_y=-0.30)          # even with a close wall: within return_accept
        k = corner_index(leaf)
        tick(s, leaf, (3.0, 0.30), int(5 / s.ctx.dt))
        self.assertGreater(leaf.path.i, k)
        self.assertFalse(notes(s, 'held-corner'))

    def test_the_clearance_threshold_is_the_planner_min_clear(self):
        for wall, ok in ((-0.44, False), (-0.46, True)):
            s, leaf = corner_sim(wall_y=wall)
            k = corner_index(leaf)
            tick(s, leaf, HELD, int(10 / s.ctx.dt))
            self.assertEqual(leaf.path.i > k, ok, wall)

    def test_stale_map_refuses(self):
        s, leaf = corner_sim(corner_hold_map_age_s=1.0)
        k = corner_index(leaf)
        tick(s, leaf, HELD, int(30 / s.ctx.dt))                 # the map is older than 1 s by the dwell
        self.assertLessEqual(leaf.path.i, k)
        self.assertIn('map stale', notes(s, 'held-corner NOT accepted')[0])
        s.c.on_map(s.t, [(0.5 + 0.05 * j, -0.46) for j in range(0, 100)])    # fresh map
        tick(s, leaf, HELD, int(3 / s.ctx.dt))
        self.assertGreater(leaf.path.i, k)

    def test_never_accepts_the_last_waypoint(self):
        s, leaf = corner_sim()
        leaf.path.i = len(leaf.path.wps) - 1
        pad = leaf.path.wps[-1]
        tick(s, leaf, (pad[0], pad[1] + 0.6), int(20 / s.ctx.dt))
        self.assertEqual(leaf.held_accepts, 0)


if __name__ == '__main__':
    unittest.main()
