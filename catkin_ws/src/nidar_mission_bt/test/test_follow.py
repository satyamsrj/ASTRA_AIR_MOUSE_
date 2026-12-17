#!/usr/bin/env python3
"""2026-11-27 RETURN speed fix 2 (return_speed_ff: moving reference + velocity feed-forward on
the map route) and the periodic replan of a crumb-graph / trail route (replan_period_s)."""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
sys.path.insert(0, os.path.dirname(__file__))

from py_trees.common import Status                                          # noqa: E402

from nidar_mission_bt import logic                                          # noqa: E402
from nidar_mission_bt.follow import RouteFollower, trim_to_pose             # noqa: E402
from nidar_mission_bt.params import MissionParams                           # noqa: E402
from nidar_mission_bt import params as params_mod                           # noqa: E402
from test_planhome import (FakePlanner, Req, planner_sim, start_leaf, tick,  # noqa: E402
                           notes, line)

KP, VMAX, STEP = 0.6, 0.6, 0.5      # PX4 MPC_XY_P, a speed cap, the guard's setpoint step cap


def vehicle_step(pos, cmd, dt, step=STEP):
    """PX4-like: velocity = feed-forward + KP * position error, the setpoint first step-limited
    to `step` m from the vehicle (flight_envelope_guard: 0.5 m, less where its clearance clamp
    trims the target near walls), speed capped at VMAX."""
    ex, ey = cmd['x'] - pos[0], cmd['y'] - pos[1]
    d = math.hypot(ex, ey)
    if d > step:
        ex, ey = ex * step / d, ey * step / d
    vx, vy = cmd.get('vx', 0.0) + KP * ex, cmd.get('vy', 0.0) + KP * ey
    v = math.hypot(vx, vy)
    if v > VMAX:
        vx, vy = vx * VMAX / v, vy * VMAX / v
    pos[0] += vx * dt
    pos[1] += vy * dt
    return v


def follow(fol, pos, dt, seconds, corners=(), hold=False):
    """Drive a RouteFollower with the vehicle model; returns the per-tick samples."""
    out = []
    for _ in range(int(round(seconds / dt))):
        q, v = fol.step((pos[0], pos[1]), dt, corners)
        cmd = {'x': q[0], 'y': q[1], 'vx': v[0], 'vy': v[1]}
        speed = 0.0 if hold else vehicle_step(pos, cmd, dt)
        out.append((fol.s_ref, fol.s_veh, fol.v_ref, math.hypot(*v), speed, tuple(pos)))
    return out


class TestRouteFollower(unittest.TestCase):
    dt = 0.05

    def make(self, speed=0.30):
        return RouteFollower(speed, 0.30, 0.10, 0.35)

    def test_straight_line_reaches_the_commanded_speed(self):
        fol = self.make()
        fol.build([(0.0, 0.0), (10.0, 0.0)])
        pos = [0.0, 0.0]
        smp = follow(fol, pos, self.dt, 20.0)
        mid = [s[4] for s in smp if 3.0 < s[5][0] < 7.0]
        self.assertTrue(mid)
        self.assertAlmostEqual(sum(mid) / len(mid), 0.30, delta=0.03)
        self.assertLessEqual(max(s[3] for s in smp), 0.30 + 1e-9)       # feed-forward <= speed
        self.assertLessEqual(max(s[0] - s[1] for s in smp), 0.35 + 1e-9)  # lead <= max_lead
        self.assertTrue(all(abs(s[5][1]) < 1e-9 for s in smp))           # on the line

    def test_speed_is_capped_at_fuel_max_vel(self):
        self.assertEqual(RouteFollower(0.9, 0.3, 0.1, 0.35).speed, 0.5)

    def test_slows_to_corner_speed_at_a_corner(self):
        fol = self.make()
        s_of = fol.build([(0.0, 0.0), (5.0, 0.0), (5.0, 5.0)])
        corner = s_of[1]
        pos = [0.0, 0.0]
        smp = follow(fol, pos, self.dt, 40.0, corners=[corner])
        at = [s[2] for s in smp if s[0] >= corner - 1e-9][0]   # the step that crosses it
        self.assertLessEqual(at, 0.10 + 0.02)
        before = [s[2] for s in smp if 1.0 < s[0] < 2.5]
        self.assertGreater(min(before), 0.25)               # full speed well before it
        after = [s[2] for s in smp if 7.0 < s[0] < 8.5]
        self.assertGreater(min(after), 0.25)                # and again after it
        # the vehicle stays close to the corner (feed-forward does not fling it wide)
        worst = max(min(abs(p[1]) if p[0] <= 5.0 else 9.0, abs(p[0] - 5.0) if p[1] >= 0 else 9.0)
                    for *_, p in smp)
        self.assertLess(worst, 0.08)

    def test_stops_at_the_end(self):
        fol = self.make()
        fol.build([(0.0, 0.0), (3.0, 0.0)])
        pos = [0.0, 0.0]
        smp = follow(fol, pos, self.dt, 30.0)
        self.assertAlmostEqual(fol.s_ref, 3.0, places=6)
        self.assertEqual(smp[-1][3], 0.0)
        self.assertLess(math.hypot(pos[0] - 3.0, pos[1]), 0.02)
        self.assertLessEqual(max(s[5][0] for s in smp), 3.0 + 0.02)      # no overshoot

    def test_held_vehicle_gets_no_feed_forward(self):
        fol = self.make()
        fol.build([(0.0, 0.0), (10.0, 0.0)])
        pos = [0.0, 0.0]
        follow(fol, pos, self.dt, 3.0)                       # under way
        v0 = fol.v_ref
        smp = follow(fol, pos, self.dt, 3.0, hold=True)      # the guard holds it
        self.assertLessEqual(fol.s_ref - fol.s_veh, 0.35 + 1e-9)
        self.assertEqual(smp[-1][3], 0.0)                    # no feed-forward pushing it
        self.assertLessEqual(max(s[2] for s in smp), v0 + 1e-9)   # no wind-up above v_ref
        self.assertGreaterEqual(fol.v_ref, 0.10 - 1e-9)      # not reset to 0
        # released: at least the P-only speed at once, full feed-forward back within 5 s
        smp = follow(fol, pos, self.dt, 5.0)
        self.assertGreater(min(x[4] for x in smp), 0.2)
        self.assertLess(max(x[4] for x in smp), 0.5)         # FUEL max_vel
        self.assertGreater(smp[-1][3], 0.29)

    def test_feed_forward_is_zero_at_the_stop_radius(self):
        fol = self.make()
        fol.build([(0.0, 0.0), (5.0, 0.0)])
        pos = [0.0, 0.0]
        for _ in range(int(40.0 / self.dt)):
            q, v = fol.step((pos[0], pos[1]), self.dt, (), None, 0.35)
            if 5.0 - pos[0] <= 0.35 + 0.05:
                self.assertLess(math.hypot(*v), 1e-9)
            vehicle_step(pos, {'x': q[0], 'y': q[1], 'vx': v[0], 'vy': v[1]}, self.dt)
        self.assertAlmostEqual(fol.s_ref, 5.0, places=6)     # the reference still reaches the end
        self.assertLess(5.0 - pos[0], 0.05)

    def test_trim_to_pose(self):
        pts = [(5.0, 4.0), (2.6, 4.0), (2.6, 0.0)]
        self.assertEqual(trim_to_pose(pts, (4.0, 4.1)), [(4.0, 4.0), (2.6, 4.0), (2.6, 0.0)])
        self.assertEqual(trim_to_pose(pts, (5.3, 4.0)), pts)           # behind the start
        # never further than max_s along the plan
        self.assertEqual(trim_to_pose(pts, (2.6, 3.0), 1.5)[0], (3.5, 4.0))

    def test_projection_never_jumps_to_the_other_leg_of_a_hairpin(self):
        fol = self.make()
        fol.build([(0.0, 0.0), (4.0, 0.0), (4.0, 0.5), (0.0, 0.5)])
        for x in (0.5, 1.0, 1.5, 2.0):
            fol.step((x, 0.35), self.dt)                     # nearer the return leg (y=0.5)
            self.assertLess(fol.s_veh, 4.0)                  # still on the first leg
            self.assertAlmostEqual(fol.s_veh, x, delta=0.06)

    def test_no_advance_without_dt(self):
        fol = self.make()
        fol.build([(0.0, 0.0), (10.0, 0.0)])
        q, v = fol.step((0.0, 0.0), 0.0)
        self.assertEqual(q, (0.0, 0.0))
        self.assertEqual(v, (0.0, 0.0))


def l_route_sim(enabled, sources=('map',)):
    s = planner_sim()
    s.p.return_speed_ff = dict(MissionParams().return_speed_ff)
    s.p.return_speed_ff['enabled'] = enabled
    s.p.return_speed_ff['sources'] = list(sources)
    plan = [(7.0, 4.0), (7.0, 0.0), (2.6, 0.0)]
    s.out.plan_home = FakePlanner(Req(plan))
    return s, plan


def fly(s, seconds, pos, step=STEP):
    leaf = start_leaf(s, pos)
    cmds = []
    for _ in range(int(seconds / s.ctx.dt)):
        n = len(s.out.cmds)
        if tick(s, leaf, pos) == Status.SUCCESS:
            return leaf, cmds, True
        if len(s.out.cmds) > n:
            c = s.out.cmds[-1][1]
            cmds.append(dict(c))
            vehicle_step(pos, c, s.ctx.dt, step)
    return leaf, cmds, False


class TestReturnIntegration(unittest.TestCase):
    def test_default_params_are_off(self):
        sf = MissionParams().return_speed_ff
        self.assertFalse(sf['enabled'])
        p = params_mod.load(lambda k, d=None: {'/nidar/return/speed_ff/enabled': 'true',
                                               '/nidar/return/speed_ff/sources': 'map',
                                               '/nidar/return/speed_ff/speed_mps': 0.8}.get(k, d))
        self.assertTrue(p.return_speed_ff['enabled'])
        self.assertEqual(p.return_speed_ff['sources'], ['map'])
        self.assertEqual(p.return_speed_ff['speed_mps'], 0.5)
        self.assertEqual(p.return_planner['replan_period_s'], 0.0)     # absent = off

    def test_disabled_sends_position_only_and_equals_a_source_not_listed(self):
        a, _ = l_route_sim(False)
        la, ca, _ = fly(a, 60.0, [7.0, 4.0])
        b, _ = l_route_sim(True, sources=('crumb-graph',))
        lb, cb, _ = fly(b, 60.0, [7.0, 4.0])
        self.assertEqual(la.source, 'map')
        self.assertTrue(ca)
        self.assertTrue(all(c['vx'] == 0.0 and c['vy'] == 0.0 for c in ca))
        self.assertEqual(ca, cb)

    def test_same_top_speed_without_trimming(self):
        """Untrimmed 0.5 m step: the old 1.0 m carrot also tops out at KP * 0.5 = 0.30 m/s, so
        with speed_mps 0.30 the times are close (the gain is where the lead is trimmed)."""
        a, _ = l_route_sim(False)
        la, ca, done_a = fly(a, 200.0, [7.0, 4.0])
        b, _ = l_route_sim(True)
        lb, cb, done_b = fly(b, 200.0, [7.0, 4.0])
        self.assertTrue(done_a and done_b)
        self.assertLessEqual(len(cb), len(ca))

    def test_enabled_map_route_is_faster_where_the_guard_trims_the_lead(self):
        """Guard trimming the setpoint to 0.25 m from the vehicle (near walls): position-only
        tops out at KP * 0.25 = 0.15 m/s (the measured 0.13-0.17 m/s); the feed-forward is not
        trimmed and keeps ~0.30 m/s."""
        a, plan = l_route_sim(False)
        la, ca, done_a = fly(a, 200.0, [7.0, 4.0], step=0.25)
        b, _ = l_route_sim(True)
        pos = [7.0, 4.0]
        lb, cb, done_b = fly(b, 200.0, pos, step=0.25)
        self.assertTrue(done_a and done_b)
        self.assertLess(len(cb), 0.65 * len(ca))
        self.assertTrue(any(math.hypot(c['vx'], c['vy']) > 0.25 for c in cb))
        self.assertTrue(all(math.hypot(c['vx'], c['vy']) <= 0.30 + 1e-9 for c in cb))
        self.assertTrue(all(c['traj'] == 3 for c in cb))
        self.assertEqual(lb.path.i, len(lb.path.wps))       # every waypoint accepted in order

    def test_corner_is_not_cut_with_feed_forward(self):
        def dseg(p, a, b):
            dx, dy = b[0] - a[0], b[1] - a[1]
            t = max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / (dx * dx + dy * dy)))
            return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)
        s, plan = l_route_sim(True)
        pos = [7.0, 4.0]
        leaf = start_leaf(s, pos)
        w = 0.0
        for _ in range(int(60.0 / s.ctx.dt)):
            n = len(s.out.cmds)
            if tick(s, leaf, pos) == Status.SUCCESS or leaf.path.i >= len(leaf.path.wps) - 4:
                break
            if len(s.out.cmds) > n:
                vehicle_step(pos, s.out.cmds[-1][1], s.ctx.dt)
            w = max(w, min(dseg(pos, plan[0], plan[1]), dseg(pos, plan[1], plan[2])))
        self.assertLess(w, 0.12)

    def test_hand_off_carries_no_feed_forward(self):
        s, _ = l_route_sim(True)
        leaf, cmds, done = fly(s, 200.0, [7.0, 4.0])
        self.assertTrue(done)
        self.assertLess(math.hypot(cmds[-1]['vx'], cmds[-1]['vy']), 0.05)

    def test_backoff_sends_no_feed_forward(self):
        s, _ = l_route_sim(True)
        pos = [7.0, 4.0]
        leaf = start_leaf(s, pos)
        for _ in range(40):
            tick(s, leaf, pos)
            vehicle_step(pos, s.out.cmds[-1][1], s.ctx.dt)
        self.assertGreater(math.hypot(s.out.cmds[-1][1]['vx'], s.out.cmds[-1][1]['vy']), 0.0)
        leaf.backoff = (pos[0] + 0.5, pos[1], s.c.now)
        tick(s, leaf, pos)
        c = s.out.cmds[-1][1]
        self.assertEqual((c['vx'], c['vy']), (0.0, 0.0))
        self.assertIsNone(leaf._ff)

    def test_shifted_waypoints_rebuild_the_follower(self):
        s, _ = l_route_sim(True)
        pos = [7.0, 4.0]
        leaf = start_leaf(s, pos)
        for _ in range(20):
            tick(s, leaf, pos)
            vehicle_step(pos, s.out.cmds[-1][1], s.ctx.dt)
        f0 = leaf._ff
        i = leaf.path.i
        leaf.nudge[i + 1] = (0.2, 0.0)                     # what _check_stuck does
        tick(s, leaf, pos)
        self.assertIsNot(leaf._ff, f0)
        self.assertAlmostEqual(leaf._ff['wps'][1][0], leaf.base[i + 1][0] + 0.2, places=9)


class TestPeriodicReplan(unittest.TestCase):
    def crumb_route(self, period=10.0):
        """Out along y=0, up to y=4 and back west to x=4: the crumb graph has to go back round
        (~14 m), the map route from (4, 4) is ~4.3 m."""
        s = planner_sim(trail=line((2.5, 0.0), (8.0, 0.0)) + line((8.0, 0.5), (8.0, 4.0))
                        + line((7.5, 4.0), (4.0, 4.0)))
        s.p.return_planner['replan_period_s'] = period
        s.c.ground_speed = lambda: 0.3                      # hovering in place, not stuck
        s.p.stuck_escape = s.p.stuck_check = False          # 29 Nov: a static pose IS a hold now
        fake = s.out.plan_home = FakePlanner(Req(None, error='empty plan'))
        pos = (4.0, 4.0)
        leaf = start_leaf(s, pos)
        tick(s, leaf, pos)
        self.assertEqual(leaf.source, 'crumb-graph')
        return s, fake, leaf, pos

    def test_shorter_map_route_replaces_the_crumb_graph(self):
        s, fake, leaf, pos = self.crumb_route()
        deadline = leaf.path.deadline
        fake.replies = [Req([(4.0, 4.0), (2.6, 0.0)])]
        tick(s, leaf, pos, int(9.0 / s.ctx.dt))
        self.assertEqual(len(fake.calls), 1)                # not before replan_period_s
        tick(s, leaf, pos, int(1.5 / s.ctx.dt))
        self.assertEqual(len(fake.calls), 2)
        self.assertEqual(leaf.source, 'map')
        self.assertEqual(leaf.base[:-4], logic.resample([(4.0, 4.0), (2.6, 0.0)], 0.3))
        self.assertTrue(leaf.corners)
        self.assertEqual(leaf.path.deadline, deadline)
        self.assertEqual(leaf.replans, 0)                  # not counted against max_replans
        self.assertTrue(notes(s, 'RETURN periodic replan: map route'))
        self.assertTrue(notes(s, 'replaces the crumb-graph route'))

    def test_plan_from_an_older_pose_starts_at_the_vehicle(self):
        s, fake, leaf, pos = self.crumb_route()
        # requested from (5.0, 4.0); the vehicle is at (4.0, 4.0) when it is used
        fake.replies = [Req([(5.0, 4.0), (2.6, 4.0), (2.6, 0.0)])]
        tick(s, leaf, pos, int(10.5 / s.ctx.dt))
        self.assertEqual(leaf.source, 'map')
        self.assertEqual(leaf.base[0], (4.0, 4.0))
        self.assertTrue(all(b[0] <= 4.0 + 1e-9 for b in leaf.base))   # never turns back east

    def test_no_request_while_the_fuel_stop_is_unacknowledged(self):
        s, fake, leaf, pos = self.crumb_route()
        s.ctx.fuel_stop_unacked = True
        s.c.exploration_completed = False
        tick(s, leaf, pos, int(25.0 / s.ctx.dt))
        self.assertEqual(len(fake.calls), 1)
        s.c.exploration_completed = True                   # FUEL acknowledged after all
        tick(s, leaf, pos, 2)
        self.assertEqual(len(fake.calls), 2)

    def test_no_request_while_the_previous_one_still_runs(self):
        s, fake, leaf, pos = self.crumb_route()
        stuck = Req(None, done=False)
        fake.replies = [stuck]
        tick(s, leaf, pos, int(13.0 / s.ctx.dt))           # sent at 10 s, timed out at 13 s
        self.assertEqual(len(fake.calls), 2)
        tick(s, leaf, pos, int(20.0 / s.ctx.dt))           # still running in the service
        self.assertEqual(len(fake.calls), 2)
        stuck.done = True
        tick(s, leaf, pos, 2)
        self.assertEqual(len(fake.calls), 3)

    def test_not_shorter_by_two_metres_keeps_the_route(self):
        s, fake, leaf, pos = self.crumb_route()
        base = list(leaf.base)
        rem = leaf._remaining_route_m()
        # a detour as long as what is left
        detour = [(4.0, 4.0), (4.0, 7.0), (12.0, 7.0), (12.0, 0.0), (2.6, 0.0)]
        fake.replies = [Req(detour)]
        self.assertGreater(logic.path_length(detour), rem - 2.0)
        tick(s, leaf, pos, int(10.5 / s.ctx.dt))
        self.assertEqual(len(fake.calls), 2)
        self.assertEqual(leaf.source, 'crumb-graph')
        self.assertEqual(leaf.base, base)
        self.assertTrue(notes(s, 'keeping it'))

    def test_never_blocks_the_tick(self):
        s, fake, leaf, pos = self.crumb_route()
        fake.replies = [Req(None, done=False)]
        n0 = len(s.out.cmds)
        k = int(13.0 / s.ctx.dt)
        tick(s, leaf, pos, k)
        self.assertEqual(len(fake.calls), 2)
        self.assertIsNone(leaf.pending)
        self.assertEqual(len(s.out.cmds) - n0, k)          # commanded on every tick
        self.assertTrue(notes(s, 'RETURN periodic replan: no answer in 2.0 s'))
        self.assertEqual(leaf.source, 'crumb-graph')

    def test_no_request_while_a_shift_is_applied(self):
        s, fake, leaf, pos = self.crumb_route()
        s.c.drift_shift = lambda: (0.3, 0.0)
        tick(s, leaf, pos, int(25.0 / s.ctx.dt))
        self.assertEqual(len(fake.calls), 1)

    def test_period_zero_is_off(self):
        s, fake, leaf, pos = self.crumb_route(period=0.0)
        tick(s, leaf, pos, int(25.0 / s.ctx.dt))
        self.assertEqual(len(fake.calls), 1)

    def test_planner_disabled_never_asks(self):
        s = planner_sim(enabled=False)
        fake = s.out.plan_home = FakePlanner(Req([(12.0, 0.45), (2.6, 0.0)]))
        pos = (12.0, 0.45)
        leaf = start_leaf(s, pos)
        tick(s, leaf, pos, int(25.0 / s.ctx.dt))
        self.assertEqual(fake.calls, [])
        self.assertEqual(leaf.source, 'trail')


if __name__ == '__main__':
    unittest.main()
