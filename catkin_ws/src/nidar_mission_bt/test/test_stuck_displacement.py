#!/usr/bin/env python3
"""29 Nov fix 2 (slow_return_rca): "held" is decided by DISPLACEMENT. The flight envelope guard wobbles
the vehicle at 0.10-0.17 m/s (above stuck_speed 0.08) for 200 s next to a corner it never reaches, so
the continuous-speed test never ran 8 s. Now: pose spread (max distance from the window centroid)
< stuck_disp_m over stuck_hold_s, OR the stuck_avg_s mean speed < stuck_avg_speed (held stuck_hold_s)
while not near the pad. The escape actions (replan, then back-off) and their caps are unchanged."""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
sys.path.insert(0, os.path.dirname(__file__))

from nidar_mission_bt import params as params_mod                            # noqa: E402
from test_planhome import notes, tick                                        # noqa: E402
from test_return_escape import held_sim, POS                                 # noqa: E402


def wobble(s, leaf, seconds, box=0.75, speed=0.15, centre=POS, gs=None):
    """The guard's push-and-release: the vehicle shuffles to and fro across a `box` m wide strip
    (a triangle wave at `speed` m/s, +-0.04 m sideways), reported ground speed `speed` (always
    above stuck_speed 0.08)."""
    dt = s.ctx.dt
    per = 2.0 * box
    d = 0.0
    for k in range(int(round(seconds / dt))):
        d = (d + speed * dt) % per
        f = d if d < box else per - d
        s.c.ground_speed = (lambda g=speed if gs is None else gs: g)
        tick(s, leaf, (centre[0] + f - box / 2, centre[1] + 0.04 * math.sin(0.7 * k * dt)))
        yield s.t


class TestDisplacementHold(unittest.TestCase):
    def first_escape(self, s, leaf, gen):
        t0 = s.t
        for t in gen:
            if leaf.escapes:
                return t - t0
        return None

    def test_wobble_in_a_0p75_box_at_0p1_to_0p17_ms_escapes_within_8_to_12_s(self):
        """run 2: the old test (continuous < 0.08 m/s for 8 s) never fired in 200 s."""
        for speed in (0.10, 0.13, 0.17):
            s, fake, leaf = held_sim()
            t = self.first_escape(s, leaf, wobble(s, leaf, 30.0, speed=speed))
            self.assertIsNotNone(t, speed)
            self.assertGreaterEqual(t, 7.5, speed)
            self.assertLessEqual(t, 12.0, speed)
            self.assertIn('pose spread', notes(s, 'ESCAPE 1/4')[0])

    def test_old_speed_test_would_not_have_fired(self):
        self.assertGreater(0.10, params_mod.MissionParams().stuck_speed)

    def test_escape_actions_and_caps_unchanged(self):
        s, fake, leaf = held_sim()
        for _ in wobble(s, leaf, 100.0, speed=0.15):
            pass
        self.assertEqual(leaf.escapes, 4)                           # stuck_escape_max
        self.assertTrue(notes(s, 'ESCAPE 1/4')[0].count('replanning'))
        self.assertTrue(notes(s, 'ESCAPE 2/4'))                     # second: the back-off
        self.assertTrue(notes(s, 'budget spent'))

    def test_a_vehicle_that_travels_does_not_trip(self):
        s, fake, leaf = held_sim()
        for k in range(int(40.0 / s.ctx.dt)):                       # 0.15 m/s straight: 1.2 m in 8 s
            s.c.ground_speed = lambda: 0.15
            tick(s, leaf, (POS[0] - 0.15 * k * s.ctx.dt, POS[1]))
        self.assertEqual(leaf.escapes, 0)

    def test_window_must_span_stuck_hold_s(self):
        s, fake, leaf = held_sim()
        for _ in wobble(s, leaf, 7.0):
            pass
        self.assertEqual(leaf.escapes, 0)

    def test_avg_speed_branch_fires_when_the_spread_is_large(self):
        """A slow drift over 0.8 m in 8 s (spread 0.4+) at a mean 0.10 m/s: the speed branch."""
        s, fake, leaf = held_sim()
        t0 = s.t
        for k in range(int(20.0 / s.ctx.dt)):
            s.c.ground_speed = lambda: 0.10
            x = POS[0] + 0.5 * math.sin(2 * math.pi * k * s.ctx.dt / 8.0)      # +-0.5 m: spread 0.35..0.5
            tick(s, leaf, (x, POS[1] + 0.8))      # beside the route: no waypoint is reached
            if leaf.escapes:
                break
        self.assertEqual(leaf.escapes, 1)
        self.assertIn('mean speed', notes(s, 'ESCAPE 1/4')[0])
        self.assertGreaterEqual(s.t - t0, 7.5)
        self.assertLessEqual(s.t - t0, 12.0)

    def test_avg_speed_branch_is_off_near_the_pad(self):
        s, fake, leaf = held_sim()
        pad = leaf.path.wps[-1]
        s.p.stuck_disp_m = 0.1                                      # spread branch cannot fire
        for k in range(int(30.0 / s.ctx.dt)):
            s.c.ground_speed = lambda: 0.10     # under the mean-speed limit, over stuck_speed
            tick(s, leaf, (pad[0] + 0.5 + 0.3 * math.sin(k * s.ctx.dt), pad[1]))
        self.assertEqual(leaf.escapes, 0)

    def test_stuck_backoff_uses_the_same_test(self):
        s, fake, leaf = held_sim(stuck_escape=False, stuck_check=True)
        s.c.wall_push = lambda x, y, r: (-1.0, 0.0)
        s.c.ground_speed = lambda: 0.10         # over stuck_speed: only the new test applies
        tick(s, leaf, POS, int(14.0 / s.ctx.dt))
        self.assertEqual(s.ctx.stuck_backoffs, 1)

    def test_old_instant_speed_test_is_kept_and_as_fast_as_before(self):
        """Pressed on a wall (ground speed 0): the stuck back-off fires ~stuck_s (3 s) after the vehicle
        is held, not stuck_hold_s + stuck_s."""
        s, fake, leaf = held_sim(stuck_escape=False, stuck_check=True)
        s.c.wall_push = lambda x, y, r: (-1.0, 0.0)
        tick(s, leaf, POS, int(3.5 / s.ctx.dt))
        self.assertEqual(s.ctx.stuck_backoffs, 1)

    def test_window_is_dropped_when_a_waypoint_is_reached(self):
        s, fake, leaf = held_sim()
        s.c.ground_speed = lambda: 0.3
        tick(s, leaf, (POS[0], POS[1] + 0.8), int(6.0 / s.ctx.dt))
        self.assertGreater(len(leaf.win), 100)
        leaf.path.i += 1
        tick(s, leaf, (POS[0], POS[1] + 0.8))
        self.assertEqual(len(leaf.win), 1)

    def test_params_and_defaults(self):
        p = params_mod.MissionParams()
        self.assertEqual((p.stuck_disp_m, p.stuck_hold_s, p.stuck_avg_speed, p.stuck_avg_s),
                         (0.4, 8.0, 0.12, 4.0))
        q = params_mod.load(lambda k, d=None: {'/nidar/mission_bt/stuck_disp_m': 9.0}.get(k, d))
        self.assertLessEqual(q.stuck_disp_m, 1.0)


if __name__ == '__main__':
    unittest.main()
