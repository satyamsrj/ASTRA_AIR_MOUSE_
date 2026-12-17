#!/usr/bin/env python3
"""29 Nov fix F: the return wall-hold escape. Held under stuck_speed for stuck_hold_s at ANY
distance to the waypoint: a replan from the current pose first, then a slow back-off away from the
nearest wall (never toward one, setpoint lead <= 0.3 m), alternating, at most stuck_escape_max
per return, every escape logged."""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
sys.path.insert(0, os.path.dirname(__file__))

from nidar_mission_bt import logic, params as params_mod                   # noqa: E402
from test_planhome import (FakePlanner, Req, planner_sim, start_leaf, tick,  # noqa: E402
                           notes, line)

POS = (6.0, 0.0)


def held_sim(wall=True, enabled=True, **p):
    """Return leg on a straight trail, the vehicle at POS pressed on a wall 0.3 m ahead (+x),
    ground speed 0. stuck_check off: the old check is tested elsewhere and keeps its own rules."""
    s = planner_sim(trail=line((2.5, 0.0), (8.0, 0.0)), enabled=enabled)
    s.p.stuck_check = False
    for k, v in p.items():
        setattr(s.p, k, v)
    s.c.ground_speed = lambda: 0.0
    fake = s.out.plan_home = FakePlanner(Req(line(POS, (2.6, 0.0))))
    if wall:
        s.c.on_map(s.t, [(POS[0] + 0.3, POS[1] + 0.05 * k) for k in range(-6, 7)])
    leaf = start_leaf(s, POS)
    return s, fake, leaf


def run(s, leaf, seconds, pos=POS):
    return tick(s, leaf, pos, int(round(seconds / s.ctx.dt)))


class TestEscape(unittest.TestCase):
    def test_nothing_before_stuck_hold_s(self):
        s, fake, leaf = held_sim()
        run(s, leaf, 7.0)
        self.assertEqual(len(fake.calls), 1, 'only the initial plan')
        self.assertFalse(notes(s, 'ESCAPE'))

    def test_first_escape_is_a_replan_from_the_current_pose(self):
        s, fake, leaf = held_sim()
        run(s, leaf, 9.0)
        self.assertEqual(len(fake.calls), 2)
        self.assertEqual(fake.calls[-1][0], POS, 'planned from where the vehicle is')
        n = notes(s, 'ESCAPE 1/4')
        self.assertEqual(len(n), 1)
        self.assertIn('replanning', n[0])
        self.assertEqual(leaf.escapes, 1)
        self.assertIsNone(leaf.escape)

    def test_second_escape_is_a_slow_backoff_away_from_the_wall(self):
        s, fake, leaf = held_sim()
        run(s, leaf, 9.0)
        run(s, leaf, 9.0)
        n = notes(s, 'ESCAPE 2/4')
        self.assertEqual(len(n), 1)
        self.assertIn('backing off', n[0])
        self.assertIn('away from the nearest wall', n[0])
        self.assertEqual(len(fake.calls), 2, 'the back-off is not another replan')
        cmds = [c for _, c in s.out.cmds[-10:]]            # the last 0.5 s: the back-off
        self.assertTrue(cmds)
        last = cmds[-1]
        self.assertLess(last['x'], POS[0] - 0.05, 'away from the wall at +x')
        for c in cmds:
            self.assertLessEqual(math.hypot(c['x'] - POS[0], c['y'] - POS[1]), 0.3 + 1e-6,
                                 'setpoint lead capped at 0.3 m')
        self.assertTrue(all(abs(c['y'] - POS[1]) < 0.05 for c in cmds))

    def test_alternates_replan_backoff_and_stops_at_the_max(self):
        s, fake, leaf = held_sim(stuck_escape_max=4)
        run(s, leaf, 80.0)
        self.assertEqual(leaf.escapes, 4)
        kinds = [('replanning' in n) for n in
                 [x for x in (n[1] for n in s.ctx.notes) if 'ESCAPE' in x and '/4:' in x]]
        self.assertEqual(kinds, [True, False, True, False])
        self.assertEqual(len(notes(s, 'ESCAPE budget spent')), 1, 'said once')
        self.assertEqual(len(fake.calls), 3, 'initial + 2 escape replans')

    def test_works_at_any_distance_to_the_waypoint(self):
        # the old check ignores the last stuck_min_dist metres to a waypoint; this one does not
        s, fake, leaf = held_sim(stuck_min_dist=1e6)           # old check would never fire
        run(s, leaf, 9.0)
        self.assertEqual(leaf.escapes, 1)

    def test_moving_vehicle_never_escapes(self):
        s, fake, leaf = held_sim()
        s.c.ground_speed = lambda: 0.3
        for k in range(int(30.0 / s.ctx.dt)):               # 29 Nov: really moving, 0.3 m/s along -x
            tick(s, leaf, (POS[0] - 0.3 * k * s.ctx.dt, POS[1]))
        self.assertEqual(leaf.escapes, 0)
        self.assertFalse(notes(s, 'ESCAPE'))

    def test_a_slow_patch_shorter_than_the_hold_resets_the_timer(self):
        s, fake, leaf = held_sim()
        for k in range(3):                  # 29 Nov: 6 s held, then 1.5 m away (> stuck_disp_m), 6 s held ...
            run(s, leaf, 6.0, pos=(POS[0] - 1.5 * (k % 2), POS[1]))
            s.c.ground_speed = lambda: 1.0
            for j in range(int(1.5 / s.ctx.dt)):
                f = (j + 1) / (1.5 / s.ctx.dt)
                x0, x1 = POS[0] - 1.5 * (k % 2), POS[0] - 1.5 * ((k + 1) % 2)
                tick(s, leaf, (x0 + (x1 - x0) * f, POS[1]))
            s.c.ground_speed = lambda: 0.0
        self.assertEqual(leaf.escapes, 0)

    def test_off_switches(self):
        for kw in ({'stuck_escape': False}, {'stuck_escape_max': 0}):
            s, fake, leaf = held_sim(**kw)
            run(s, leaf, 40.0)
            self.assertEqual(leaf.escapes, 0, kw)
            self.assertEqual(len(fake.calls), 1, kw)

    def test_without_the_planner_the_first_escape_backs_off(self):
        s, fake, leaf = held_sim(enabled=False)
        run(s, leaf, 9.0)
        n = notes(s, 'ESCAPE 1/4')
        self.assertEqual(len(n), 2)
        self.assertIn('no planner', n[0])
        self.assertIn('backing off', n[1])
        self.assertIsNotNone(leaf.escape)
        self.assertEqual(len(fake.calls), 0)

    def test_no_wall_mapped_backs_off_along_the_flown_trail(self):
        s, fake, leaf = held_sim(wall=False, enabled=False)
        s.ctx.crumbs.history = line((2.5, 0.0), (6.0, 0.0), 0.2)   # flown trail
        s.ctx.crumbs.history_tags = [(0.0, 0.0)] * len(s.ctx.crumbs.history)
        run(s, leaf, 9.0)
        n = notes(s, 'ESCAPE 1/4')
        self.assertTrue(n and 'back along the flown trail' in n[-1], n)
        self.assertLess(leaf.escape[0], POS[0] - 0.3)

    def test_backoff_aborts_when_it_closes_on_a_wall(self):
        s, fake, leaf = held_sim(enabled=False)
        run(s, leaf, 9.0)
        self.assertIsNotNone(leaf.escape)
        # the vehicle drifted 0.2 m toward the wall (nearest wall 0.1 m now, was 0.3 m)
        run(s, leaf, 0.2, pos=(POS[0] + 0.2, POS[1]))
        self.assertIsNone(leaf.escape)
        self.assertTrue(notes(s, 'back-off aborted'))

    def test_backoff_times_out(self):
        s, fake, leaf = held_sim(enabled=False, stuck_escape_timeout_s=2.0)
        s.c.on_map(s.t, [])                       # nothing near: crumbs route used
        s.ctx.crumbs.history = line((2.5, 0.0), (6.0, 0.0), 0.2)
        s.ctx.crumbs.history_tags = [(0.0, 0.0)] * len(s.ctx.crumbs.history)
        run(s, leaf, 9.0)
        self.assertIsNotNone(leaf.escape)
        run(s, leaf, 3.0)
        self.assertIsNone(leaf.escape)
        self.assertTrue(notes(s, 'timed out'))

    def test_pilot_blocks_it(self):
        s, fake, leaf = held_sim()
        s.c.pilot_latched = True
        run(s, leaf, 30.0)
        self.assertEqual(leaf.escapes, 0)

    def test_no_wall_and_no_trail_stays_put_and_says_so(self):
        s, fake, leaf = held_sim(wall=False, enabled=False)
        s.ctx.crumbs.history, s.ctx.crumbs.history_tags = [], []
        run(s, leaf, 9.0)
        self.assertTrue(notes(s, 'back-off impossible'))
        self.assertIsNone(leaf.escape)


class TestSafeBackoff(unittest.TestCase):
    def test_wall_ahead_backs_off_the_other_way(self):
        wall = [(0.3, 0.05 * k) for k in range(-6, 7)]
        t = logic.safe_backoff(0.0, 0.0, wall, (-1.0, 0.0), 0.6, 1.2)
        self.assertIsNotNone(t)
        self.assertAlmostEqual(t[0], -0.6, places=6)

    def test_never_toward_a_wall_behind(self):
        # walls 0.3 m ahead AND 0.25 m behind: any step back closes on the rear wall
        walls = [(0.3, 0.05 * k) for k in range(-6, 7)] + [(-0.25, 0.05 * k) for k in range(-6, 7)]
        self.assertIsNone(logic.safe_backoff(0.0, 0.0, walls, (-1.0, 0.0), 0.6, 1.2))

    def test_stops_before_a_wall_that_is_further_than_the_start(self):
        walls = [(0.3, 0.05 * k) for k in range(-6, 7)] + [(-0.55, 0.05 * k) for k in range(-6, 7)]
        t = logic.safe_backoff(0.0, 0.0, walls, (-1.0, 0.0), 0.6, 1.2)
        # start nearest = 0.3; the rear wall is 0.55 behind: allowed while >= 0.28 from it
        self.assertIsNotNone(t)
        self.assertGreaterEqual(math.hypot(t[0] + 0.55, t[1]), 0.28 - 1e-9)

    def test_too_short_to_matter_is_none(self):
        walls = [(0.3, 0.0), (-0.40, 0.0)]
        self.assertIsNone(logic.safe_backoff(0.0, 0.0, walls, (-1.0, 0.0), 0.6, 1.2, min_m=0.3))

    def test_nearest_obstacle(self):
        self.assertIsNone(logic.nearest_obstacle([], 0, 0, 1.0))
        self.assertAlmostEqual(logic.nearest_obstacle([(0.3, 0.0), (2.0, 0.0)], 0, 0, 1.0), 0.3)
        self.assertIsNone(logic.nearest_obstacle([(2.0, 0.0)], 0, 0, 1.0))


class TestParams(unittest.TestCase):
    def load(self, **bt):
        return params_mod.load(lambda k, d: dict(bt) if k == '/nidar/mission_bt' else d)

    def test_defaults(self):
        p = self.load()
        self.assertTrue(p.stuck_escape)
        self.assertEqual((p.stuck_hold_s, p.stuck_escape_max), (8.0, 4))
        self.assertLessEqual(p.stuck_escape_speed, 0.3)

    def test_speed_is_capped_at_0_3(self):
        self.assertEqual(self.load(stuck_escape_speed=0.9).stuck_escape_speed, 0.3)
        self.assertEqual(self.load(stuck_escape_speed=0.0).stuck_escape_speed, 0.05)

    def test_hold_has_a_floor(self):
        self.assertEqual(self.load(stuck_hold_s=0.5).stuck_hold_s, 3.0)

    def test_shipped_yaml_matches(self):
        import yaml
        here = os.path.dirname(os.path.abspath(__file__))
        y = os.path.join(here, '..', '..', 'nidar_config', 'config', 'mission_config.yaml')
        mb = yaml.safe_load(open(y))['nidar']['mission_bt']
        p = self.load(**mb)
        self.assertTrue(p.stuck_escape)
        self.assertEqual(p.stuck_hold_s, mb['stuck_hold_s'])
        self.assertEqual(p.stuck_escape_max, mb['stuck_escape_max'])


if __name__ == '__main__':
    unittest.main()
