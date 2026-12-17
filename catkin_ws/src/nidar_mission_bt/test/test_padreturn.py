#!/usr/bin/env python3
"""2026-11-22 p2: pad alignment that converges (steady target, averaged hand-off, timeout from
near the pad, trim) and a RETURN that keeps to the trail after its deadline."""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
sys.path.insert(0, os.path.dirname(__file__))

from py_trees.common import Status                                          # noqa: E402

from nidar_mission_bt.behaviours import AlignOverPad, FollowBreadcrumbs     # noqa: E402
from test_active import Sim                                                 # noqa: E402
from test_wallfix import _Fly, legacy_align                                 # noqa: E402

PAD_LIO = (0.09, 0.0)


def pad_sim(legacy=False):
    s = Sim()
    _Fly().explore(s)
    s.ctx.pad_xy, s.ctx.pad_lio, s.ctx.pad_z = (0.10, 0.0), PAD_LIO, 0.0
    s.c.on_state(s.t, True, 'OFFBOARD')
    if legacy:
        legacy_align(s.p)
    return s


def align(s, lio_at, seconds, speed=0.0, ekf_off=lambda t: (0.1, 0.0), leaf=None):
    """Tick AlignOverPad with FAST-LIO at lio_at(t) (vehicle does not follow commands)."""
    if leaf is None:
        leaf = AlignOverPad('a', s.ctx)
        x, y = lio_at(s.t)
        s.c.on_pose(s.t, x + 0.1, y, 1.2, 0.0)
        leaf.initialise()
    t_start = s.t
    for _ in range(int(round(seconds / s.ctx.dt))):
        s.t += s.ctx.dt
        s.c.now = s.t
        x, y = lio_at(s.t)
        o = ekf_off(s.t)
        s.c.on_odom(s.t, x, y, 0.0)
        s.c.on_pose(s.t, x + o[0], y + o[1], 1.2, 0.0)
        s.c.speed = speed
        if leaf.update() == Status.SUCCESS:
            return Status.SUCCESS, s.t - t_start, leaf
    return Status.RUNNING, None, leaf


def circling(r, period=3.0, c=PAD_LIO):
    return lambda t: (c[0] + r * math.cos(2 * math.pi * t / period),
                      c[1] + r * math.sin(2 * math.pi * t / period))


class TestAlignHandoff(unittest.TestCase):
    def test_circling_vehicle_hands_off_on_the_average(self):
        """Circling the pad at 0.13 m (the 22 Nov hover sd): never inside 0.08 m, average ~0."""
        s = pad_sim()
        r, t, _ = align(s, circling(0.13), 8.0, speed=0.10)
        self.assertEqual(r, Status.SUCCESS)
        self.assertLess(t, 3.0)
        self.assertGreaterEqual(t, s.p.align_settle_s)
        self.assertTrue(any('DESCEND aligned' in n[1] for n in s.ctx.notes))
        s = pad_sim(legacy=True)
        r, _, _ = align(s, circling(0.13), 8.0, speed=0.04)
        self.assertEqual(r, Status.RUNNING, 'the old instantaneous 0.08 m never hands over')

    def test_steady_offset_beyond_accept_does_not_hand_off(self):
        s = pad_sim()
        r, _, _ = align(s, lambda t: (PAD_LIO[0] + 0.2, 0.0), 8.0)
        self.assertEqual(r, Status.RUNNING)
        s = pad_sim()
        r, _, _ = align(s, lambda t: (PAD_LIO[0] + 0.12, 0.0), 8.0)
        self.assertEqual(r, Status.SUCCESS)

    def test_still_moving_does_not_hand_off(self):
        s = pad_sim()
        r, _, _ = align(s, lambda t: PAD_LIO, 6.0, speed=0.2)
        self.assertEqual(r, Status.RUNNING)

    def test_needs_half_a_window_of_samples(self):
        """No hand-off on the first samples: the average needs >= half of align_avg_s."""
        s = pad_sim()
        s.p.align_settle_s = 0.0
        r, t, _ = align(s, lambda t: PAD_LIO, 3.0)
        self.assertEqual(r, Status.SUCCESS)
        self.assertGreaterEqual(t, 0.5 * s.p.align_avg_s - 0.06)


class TestAlignTimeout(unittest.TestCase):
    def test_timeout_judged_on_the_average_not_the_last_sample(self):
        """Circling at 0.35 m with a centre 0.1 m off: last sample > chase max, average 0.1 m."""
        s = pad_sim()
        s.p.align_accept_m = 0.05                    # force the timeout
        r, t, _ = align(s, circling(0.35, c=(PAD_LIO[0] + 0.1, 0.0)), 21.0)
        self.assertEqual(r, Status.SUCCESS)
        self.assertGreaterEqual(t, s.p.align_timeout_s - 0.06)
        self.assertIsNone(s.ctx.pad_guide.hold, 'average 0.1 m: chase onto the pad')

    def test_genuinely_off_still_descends_in_place(self):
        s = pad_sim()
        r, t, _ = align(s, circling(0.1, c=(PAD_LIO[0] + 0.5, 0.0)), 21.0)
        self.assertEqual(r, Status.SUCCESS)
        self.assertIsNotNone(s.ctx.pad_guide.hold)
        self.assertTrue(any('descending in place' in n[1] for n in s.ctx.notes))

    def test_timeout_counts_from_near_the_pad(self):
        """Arriving from 3 m away: the 20 s start once within align_near_m."""
        s = pad_sim()
        s.p.align_accept_m = 0.01
        def lio(t, t0=s.t):                       # 3 m out for 10 s, then 0.5 m off the pad
            return (PAD_LIO[0] + (3.0 if t - t0 < 10.0 else 0.5), 0.0)
        r, t, leaf = align(s, lio, 29.0)
        self.assertEqual(r, Status.RUNNING)
        r, t, _ = align(s, lio, 2.0, leaf=leaf)
        self.assertEqual(r, Status.SUCCESS)

    def test_far_cap(self):
        s = pad_sim()
        r, t, _ = align(s, lambda t: (PAD_LIO[0] + 3.0, 0.0), 41.0)
        self.assertEqual(r, Status.SUCCESS)
        self.assertGreaterEqual(t, s.p.align_timeout_s + s.p.align_far_extra_s - 0.06)

    def test_legacy_timeout_from_start(self):
        s = pad_sim(legacy=True)
        r, t, _ = align(s, lambda t: (PAD_LIO[0] + 3.0, 0.0), 21.0)
        self.assertEqual(r, Status.SUCCESS)
        self.assertLess(t, s.p.align_timeout_s + 0.2)


class TestSteadyTarget(unittest.TestCase):
    def jittered(self, legacy):
        """EKF - LIO jumps +-0.1 m every 0.5 s (the 22 Nov hover jitter); vehicle still."""
        s = pad_sim(legacy=legacy)
        s.p.align_trim_gain = 0.0
        sp = []
        leaf = AlignOverPad('a', s.ctx)
        leaf.initialise()
        for k in range(200):
            s.t += s.ctx.dt
            s.c.now = s.t
            j = 0.1 if (k // 10) % 2 else -0.1
            s.c.on_odom(s.t, PAD_LIO[0] + 0.03, 0.0, 0.0)
            s.c.on_pose(s.t, PAD_LIO[0] + 0.03 + 0.15 + j, 0.0, 1.2, 0.0)
            s.c.speed = 0.3
            leaf.update()
            sp.append(s.ctx.pad_guide.last)
        steps = [math.hypot(sp[i][0] - sp[i - 10][0], sp[i][1] - sp[i - 10][1])
                 for i in range(120, 200)]             # target motion over 0.5 s
        return max(steps), sp

    def test_setpoint_jitter_is_filtered_near_the_pad(self):
        new, sp = self.jittered(False)
        old, _ = self.jittered(True)
        self.assertGreater(old, 0.10)
        self.assertLess(new, 0.06)
        self.assertAlmostEqual(sp[-1][0], PAD_LIO[0] + 0.15, delta=0.06)   # mean offset kept

    def test_slew_limit(self):
        s = pad_sim()
        s.p.align_trim_gain = 0.0
        s.p.align_corr_tau_near_s = 0.05            # isolate the slew limit
        leaf = AlignOverPad('a', s.ctx)
        leaf.initialise()
        sp = []
        for k in range(40):
            s.t += s.ctx.dt
            s.c.now = s.t
            s.c.on_odom(s.t, PAD_LIO[0], 0.0, 0.0)
            off = 0.0 if k < 10 else 0.5               # EKF frame jumps 0.5 m
            s.c.on_pose(s.t, PAD_LIO[0] + off, 0.0, 1.2, 0.0)
            s.c.speed = 0.3
            leaf.update()
            sp.append(s.ctx.pad_guide.last[0])
        for a, b in zip(sp[10:], sp[11:]):
            self.assertLessEqual(b - a, s.p.align_target_rate_mps * s.ctx.dt + 1e-9)
        self.assertAlmostEqual(sp[-1] - sp[9], 30 * s.ctx.dt * s.p.align_target_rate_mps, delta=0.01)

    def test_far_from_the_pad_is_unchanged(self):
        """Outside align_near_m: the old 0.4 s filter, no slew limit, no trim (= legacy output)."""
        out = {}
        for legacy in (False, True):
            s = pad_sim(legacy=legacy)
            g = s.ctx.pad_guide
            sp = []
            for k in range(60):
                s.t += s.ctx.dt
                s.c.now = s.t
                s.c.on_odom(s.t, 3.0, 1.0, 0.0)
                s.c.on_pose(s.t, 3.0 + (0.0 if k < 10 else 0.3), 1.0 + 0.02 * (k % 3), 1.2, 0.0)
                sp.append(g.setpoint())
            out[legacy] = sp
            if not legacy:
                self.assertFalse(g.near)
                self.assertEqual(g.trim, (0.0, 0.0))
        self.assertEqual(out[False], out[True])
        self.assertAlmostEqual(out[False][-1][0], PAD_LIO[0] + 0.3, delta=0.01)

    def test_trim_removes_a_px4_hold_offset(self):
        """PX4 holds 0.15 m off its setpoint: the trim brings FAST-LIO onto the pad."""
        for b, tol in ((0.15, 0.03), (0.4, None)):
            s = pad_sim()
            g = s.ctx.pad_guide
            leaf = AlignOverPad('a', s.ctx)
            leaf.initialise()
            s.p.align_accept_m = 0.0                    # keep aligning
            s.p.align_timeout_s = s.p.align_far_extra_s = 1000.0
            ekf = [PAD_LIO[0] + 0.1 + 0.3, 0.0]          # EKF = LIO + 0.1
            for _ in range(int(40.0 / s.ctx.dt)):
                s.t += s.ctx.dt
                s.c.now = s.t
                s.c.on_odom(s.t, ekf[0] - 0.1, ekf[1], 0.0)
                s.c.on_pose(s.t, ekf[0], ekf[1], 1.2, 0.0)
                s.c.speed = 0.0
                leaf.update()
                cmd = s.out.cmds[-1][1]
                a = s.ctx.dt / 1.0                       # vehicle: 1 s lag onto cmd + b
                ekf[0] += a * (cmd['x'] + b - ekf[0])
                ekf[1] += a * (cmd['y'] - ekf[1])
            lio_err = math.hypot(ekf[0] - 0.1 - PAD_LIO[0], ekf[1])
            if tol is not None:
                self.assertLess(lio_err, tol)
            else:
                self.assertAlmostEqual(math.hypot(*g.trim), s.p.align_trim_max_m, places=6)
                self.assertAlmostEqual(lio_err, b - s.p.align_trim_max_m, delta=0.03)


def return_sim(crumbs, pad=(0.0, 0.0), door=(2.0, 0.0)):
    s = Sim()
    _Fly().explore(s)
    s.p.door_wp_camera = door
    s.ctx.pad_xy = pad
    s.ctx.crumbs.crumbs = list(crumbs)
    s.ctx.crumbs.tags = [(0.0, 0.0)] * len(crumbs)
    s.c.on_state(s.t, True, 'OFFBOARD')
    return s


def fly_return(s, start, seconds, kp=1.2, vmax=0.6):
    """Vehicle = P controller onto the command, speed-limited. Returns (status, t, leaf)."""
    leaf = FollowBreadcrumbs('r', s.ctx)
    pos = list(start)
    s.c.now = s.t
    s.c.on_pose(s.t, pos[0], pos[1], 1.2, 0.0)
    leaf.initialise()
    t0 = s.t
    for _ in range(int(round(seconds / s.ctx.dt))):
        s.t += s.ctx.dt
        s.c.now = s.t
        s.c.on_odom(s.t)
        s.c.on_pose(s.t, pos[0], pos[1], 1.2, 0.0)
        s.c.speed = 0.3
        n = len(s.out.cmds)
        r = leaf.update()
        if r == Status.SUCCESS:
            return r, s.t - t0, leaf, pos
        if len(s.out.cmds) > n:
            c = s.out.cmds[-1][1]
            vx, vy = kp * (c['x'] - pos[0]), kp * (c['y'] - pos[1])
            v = math.hypot(vx, vy)
            if v > vmax:
                vx, vy = vx * vmax / v, vy * vmax / v
            pos[0] += vx * s.ctx.dt
            pos[1] += vy * s.ctx.dt
    return Status.RUNNING, None, leaf, pos


class TestReturn(unittest.TestCase):
    def straight(self, n=40):
        return [(2.5 + 0.5 * k, 0.0) for k in range(n)]        # laid outward from the door

    def test_timeout_far_from_the_pad_extends_along_the_trail(self):
        s = return_sim(self.straight())
        s.p.max_return_duration = 10.0
        r, t, leaf, pos = fly_return(s, (22.0, 0.0), 10.5)
        self.assertEqual(r, Status.RUNNING)
        self.assertTrue(leaf.extended)
        self.assertTrue(any('s more along the remaining waypoints' in n[1] for n in s.ctx.notes))
        s = return_sim(self.straight())
        s.p.max_return_duration = 10.0
        s.p.return_extend_s = 20.0
        s.c.armed_since = s.t               # 29 Nov: steps while it progresses, up to the hard cap
        s.p.clock_limit_s = 30.0
        s.p.land_allow_s = 0.0
        r, t, leaf, pos = fly_return(s, (22.0, 0.0), 40.0)
        self.assertEqual(r, Status.SUCCESS)
        self.assertGreater(t, 29.9)
        self.assertLess(t, 30.2)
        self.assertTrue(any('RETURN timeout at waypoint' in n[1] for n in s.ctx.notes))

    def test_timeout_near_the_pad_or_disabled_hands_over(self):
        s = return_sim([(0.6, 0.0)], door=(0.3, 0.0))
        s.p.max_return_duration = 0.5
        r, t, leaf, pos = fly_return(s, (0.4, 0.0), 2.0, kp=0.0)    # 29 Nov: <= 0.5 m (was 1.0)
        self.assertEqual(r, Status.SUCCESS)
        self.assertFalse(leaf.extended)
        s = return_sim(self.straight())
        s.p.max_return_duration = 5.0
        s.p.return_extend_s = 0.0
        r, t, leaf, pos = fly_return(s, (22.0, 0.0), 6.0)
        self.assertEqual(r, Status.SUCCESS)
        self.assertLess(t, 5.2)


if __name__ == '__main__':
    unittest.main()
