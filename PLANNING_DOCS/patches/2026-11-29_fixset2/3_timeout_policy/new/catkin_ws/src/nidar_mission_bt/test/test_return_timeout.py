#!/usr/bin/env python3
"""29 Nov fix 3 (slow_return_rca): the RETURN deadline extends in return_extend_s steps while the return
progresses (path index advanced, or >= 1.0 m closer to the pad), up to the mission hard cap; a stalled
step replans from the current pose first; never a hand-over to DESCEND (descending in place) farther than
0.5 m from the pad before the hard cap, which still ends the return so the landing happens."""
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
sys.path.insert(0, os.path.dirname(__file__))

from py_trees.common import Status                                          # noqa: E402

from nidar_mission_bt import params as params_mod                           # noqa: E402
from test_planhome import (FakePlanner, Req, planner_sim, start_leaf, tick,  # noqa: E402
                           notes, line)

PAD_D = 3.8                      # run 2 style: 3.8 m from the pad (pad = (0, 0))


def timeout_sim(enabled=True, cap=1800.0, deadline=20.0, x0=PAD_D + 2.5, y0=0.0, ms0=0.0, land_allow_s=0.0, **p):
    s = planner_sim(trail=line((2.5, 0.0), (8.0, 0.0)), enabled=enabled)
    s.p.stuck_check = False
    s.p.stuck_escape = False                    # isolate the deadline policy
    s.p.max_return_duration = deadline
    s.p.clock_limit_s = cap
    s.p.land_allow_s = land_allow_s
    for k, v in p.items():
        setattr(s.p, k, v)
    s.c.armed_since = s.t - ms0
    s.c.ground_speed = lambda: 0.3
    fake = s.out.plan_home = FakePlanner(Req(line((PAD_D, 0.0), (2.6, 0.0))))
    leaf = start_leaf(s, (x0, y0))
    return s, fake, leaf


def walk(s, leaf, x0, x1, seconds):
    n = int(seconds / s.ctx.dt)
    r = None
    for k in range(n):
        r = tick(s, leaf, (x0 + (x1 - x0) * (k + 1) / n, 0.0))
        if r != Status.RUNNING:
            break
    return r


class TestTimeoutPolicy(unittest.TestCase):
    def test_progress_extends_again_and_again(self):
        s, fake, leaf = timeout_sim()
        x = PAD_D + 2.5
        for step in range(3):
            r = walk(s, leaf, x, x - 1.5, 20.0 if step == 0 else 60.0)
            x -= 1.5
            self.assertEqual(r, Status.RUNNING, step)
        self.assertGreaterEqual(leaf.extensions, 2)
        self.assertFalse(notes(s, 'RETURN timeout'))

    def test_run2_geometry_3p8_m_from_the_pad_with_progress_extends_not_descends(self):
        s, fake, leaf = timeout_sim(deadline=20.0)
        r = walk(s, leaf, PAD_D + 2.5, PAD_D, 21.0)       # 2.5 m closer in the first 20 s
        self.assertEqual(r, Status.RUNNING)
        self.assertEqual(leaf.extensions, 1)
        self.assertTrue(leaf.extended)
        self.assertAlmostEqual(leaf.path.deadline - s.t, 60.0, delta=1.5)
        self.assertTrue(notes(s, 'extension 1, progress'))
        self.assertFalse(notes(s, 'RETURN timeout'))

    def test_stalled_step_replans_from_the_current_pose_and_continues(self):
        s, fake, leaf = timeout_sim(deadline=20.0, x0=PAD_D, y0=0.6)
        tick(s, leaf, (PAD_D, 0.6), 3)                    # the initial plan is answered
        n0 = len(fake.calls)
        r = tick(s, leaf, (PAD_D, 0.6), int(21.0 / s.ctx.dt))      # held 0.6 m beside the route
        self.assertEqual(r, Status.RUNNING)
        self.assertEqual(leaf.extensions, 1)
        self.assertEqual(len(fake.calls), n0 + 1, 'one replan at the stalled deadline')
        self.assertEqual(fake.calls[-1][0], (PAD_D, 0.6), 'from where the vehicle is')
        self.assertTrue(notes(s, 'stalled'))
        self.assertTrue(notes(s, 'replanning from the current pose'))

    def test_stalled_without_a_planner_backs_off_the_wall(self):
        s, fake, leaf = timeout_sim(enabled=False, deadline=20.0, x0=PAD_D, y0=0.6)
        s.c.on_map(s.t, [(PAD_D + 0.3, 0.6 + 0.05 * k) for k in range(-6, 7)])
        tick(s, leaf, (PAD_D, 0.6), int(21.0 / s.ctx.dt))
        self.assertEqual(leaf.extensions, 1)
        self.assertIsNotNone(leaf.escape, 'back-off started')
        self.assertTrue(notes(s, 'RETURN stalled at the deadline'))

    def test_never_hands_over_before_the_hard_cap_when_stalled(self):
        s, fake, leaf = timeout_sim(deadline=20.0, cap=600.0, x0=PAD_D, y0=0.6)
        r = tick(s, leaf, (PAD_D, 0.6), int(560.0 / s.ctx.dt))      # held 3.8 m from the pad
        self.assertEqual(r, Status.RUNNING)
        self.assertFalse(notes(s, 'RETURN timeout'))

    def test_hard_cap_still_ends_the_return(self):
        s, fake, leaf = timeout_sim(deadline=20.0, cap=300.0, x0=PAD_D, y0=0.6)
        r = None
        t0 = s.t
        for _ in range(int(400.0 / s.ctx.dt)):
            r = tick(s, leaf, (PAD_D, 0.6))
            if r != Status.RUNNING:
                break
        self.assertEqual(r, Status.SUCCESS, 'handed to DESCEND (and the latch lands it)')
        self.assertLessEqual(s.t - t0, 301.0)
        self.assertGreaterEqual(s.t - t0, 299.0)
        self.assertTrue(notes(s, 'mission cap'))
        self.assertTrue(notes(s, 'RETURN timeout'))

    def test_extension_is_clipped_to_the_cap(self):
        s, fake, leaf = timeout_sim(deadline=20.0, cap=50.0)
        walk(s, leaf, PAD_D + 2.5, PAD_D, 21.0)
        self.assertAlmostEqual(leaf.path.deadline - s.t, 29.0, delta=1.5)    # 50 - 21, not 60
        self.assertLessEqual(leaf.path.deadline - s.c.armed_since, 50.0 + 1e-6)

    def test_within_0p5_m_hands_over_as_before(self):
        s, fake, leaf = timeout_sim(deadline=5.0)
        r = tick(s, leaf, (0.4, 0.0), int(6.0 / s.ctx.dt))
        self.assertEqual(r, Status.SUCCESS)
        self.assertEqual(leaf.extensions, 0)

    def test_just_over_0p5_m_extends(self):
        s, fake, leaf = timeout_sim(deadline=5.0)
        r = tick(s, leaf, (0.6, 0.0), int(6.0 / s.ctx.dt))
        self.assertEqual(r, Status.RUNNING)
        self.assertEqual(leaf.extensions, 1)

    def test_off_switch(self):
        s, fake, leaf = timeout_sim(deadline=5.0, return_extend_s=0.0)
        r = tick(s, leaf, (PAD_D, 0.0), int(6.0 / s.ctx.dt))
        self.assertEqual(r, Status.SUCCESS)

    def test_no_clock_is_bounded(self):
        s, fake, leaf = timeout_sim(deadline=5.0, x0=PAD_D, y0=0.6)
        s.c.armed_since = None                           # mission_s() None: 10 steps at most
        r = None
        for _ in range(int(800.0 / s.ctx.dt)):
            r = tick(s, leaf, (PAD_D, 0.6))
            if r != Status.RUNNING:
                break
        self.assertEqual(r, Status.SUCCESS)
        self.assertEqual(leaf.extensions, 10)

    def test_cap_leaves_land_allow_s_before_the_1500_s_sweep_limit(self):
        """Return started at mission 1000 s, held 3.8 m out: extensions stop at 1500 - 60 = 1440 s so
        DESCEND/LAND still have time (hard limit 1800)."""
        s, fake, leaf = timeout_sim(deadline=240.0, ms0=1000.0, land_allow_s=60.0, x0=PAD_D, y0=0.6)
        r = None
        for _ in range(int(500.0 / s.ctx.dt)):
            r = tick(s, leaf, (PAD_D, 0.6))
            if r != Status.RUNNING:
                break
        self.assertEqual(r, Status.SUCCESS)
        self.assertAlmostEqual(s.c.mission_s(), 1440.0, delta=1.0)
        self.assertTrue(notes(s, 'mission cap 1440 s'))

    def test_cap_follows_a_late_return_deadline(self):
        """A return that only started at 1450 s: the cap is start + 240 + 60 (1750), less 60 = 1690."""
        s, fake, leaf = timeout_sim(deadline=240.0, ms0=1450.0, land_allow_s=60.0, x0=PAD_D, y0=0.6)
        for _ in range(int(400.0 / s.ctx.dt)):
            r = tick(s, leaf, (PAD_D, 0.6))
            if r != Status.RUNNING:
                break
        self.assertEqual(r, Status.SUCCESS)
        self.assertAlmostEqual(s.c.mission_s(), 1690.0, delta=1.0)

    def test_min_m_stays_configurable_1m_is_the_old_rollback(self):
        s, fake, leaf = timeout_sim(deadline=5.0, return_extend_min_m=1.0)
        r = tick(s, leaf, (0.8, 0.0), int(6.0 / s.ctx.dt))
        self.assertEqual(r, Status.SUCCESS)

    def test_params(self):
        p = params_mod.MissionParams()
        self.assertEqual((p.return_extend_s, p.return_extend_min_m, p.return_extend_progress_m,
                          p.land_allow_s), (60.0, 0.5, 1.0, 60.0))


if __name__ == '__main__':
    unittest.main()
