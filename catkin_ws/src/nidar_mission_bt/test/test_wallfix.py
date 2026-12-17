#!/usr/bin/env python3
"""2026-11-12 wallfix: FAST-LIO drift detector and reaction, dwell watchdog, pad record, tight
hand-off and the OFFBOARD pad descent on FAST-LIO (land_mode offboard)."""
import math
import os
import random
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
sys.path.insert(0, os.path.dirname(__file__))

from py_trees.common import Status                                          # noqa: E402

from nidar_mission_bt import params                                         # noqa: E402
from nidar_mission_bt.behaviours import (AlignOverPad, AnyCritical,        # noqa: E402
                                         LandAndConfirm, PreflightGate, ArmAndClimb)
from nidar_mission_bt.cache import StateCache                               # noqa: E402
import test_active                                                           # noqa: E402
from test_active import Sim                                                 # noqa: E402


def fresh_cache(**kw):
    p = params.load(lambda k, d: False if k == '~shadow' else d)
    for k, v in kw.items():
        setattr(p, k, v)
    return StateCache(p)


def run_trace(c, seconds, lio_v, flow_v, t0=0.0, pos=(0.0, 0.0), dt=0.1, noise=0.0, rng=None,
              scale=1.0, on_step=None):
    """Feed FAST-LIO poses and body-frame flow (yaw 0) at 10 Hz; returns the end pose and time.
    scale: the flow reads this times the truth (a 1-2 % path error is normal)."""
    x, y = pos
    t = t0
    for _ in range(int(round(seconds / dt))):
        t += dt
        c.now = t
        x += lio_v[0] * dt
        y += lio_v[1] * dt
        n = (rng.gauss(0, noise), rng.gauss(0, noise)) if noise else (0.0, 0.0)
        c.on_flow(t, flow_v[0] * scale + n[0], flow_v[1] * scale + n[1])
        c.on_odom(t, x, y, 0.0)
        if on_step is not None:
            on_step(t, x, y)
    return (x, y), t


def legacy_align(p):
    """The 2026-11-22 p2 align/return changes switched off: the 12 Nov hand-off values."""
    p.align_accept_m, p.align_settle_speed, p.align_settle_s = 0.08, 0.05, 1.5
    p.align_avg_s = p.align_far_extra_s = p.align_near_m = 0.0
    p.align_trim_gain = p.align_target_rate_mps = 0.0
    p.return_extend_s = 0.0


class TestDriftDetector(unittest.TestCase):
    def test_clean_trace_never_trips(self):
        """600 s of flying with a 2 % flow scale error and noise: well inside base + gain * path."""
        c = fresh_cache()
        rng = random.Random(3)
        pos, t = (0.0, 0.0), 0.0
        trips = []
        for leg in range(20):                      # 30 s legs, square-ish pattern
            v = [(0.5, 0.0), (0.0, 0.5), (-0.5, 0.0), (0.0, -0.5)][leg % 4]
            pos, t = run_trace(c, 30.0, v, v, t0=t, pos=pos, noise=0.02, rng=rng, scale=1.02,
                               on_step=lambda *_: trips.append(c.lio_slipped()))
        self.assertFalse(any(trips))
        self.assertLess(c.drift_win_err, c.drift_threshold())

    def test_nook_trace_with_steps_trips_and_estimates(self):
        """The 061927 pattern: fly in, then hover in a nook while FAST-LIO steps sideways in jolts."""
        c = fresh_cache()
        rng = random.Random(5)
        pos, t = run_trace(c, 40.0, (0.4, 0.0), (0.4, 0.0), noise=0.02, rng=rng, scale=1.01)
        self.assertFalse(c.lio_slipped())
        first, true = [None], [0.0, 0.0]
        steps = {60.0: (-0.3, 0.2), 100.0: (-0.25, 0.25), 140.0: (-0.3, 0.3)}   # hover time -> jump
        x, y = pos
        hover = 0.0
        while hover < 200.0:
            hover += 0.1
            t += 0.1
            c.now = t
            for h, (jx, jy) in steps.items():
                if h <= hover < h + 1.0:                     # each jolt spread over 1 s
                    x += jx * 0.1
                    y += jy * 0.1
                    true[0] += jx * 0.1
                    true[1] += jy * 0.1
            c.on_flow(t, rng.gauss(0, 0.02), rng.gauss(0, 0.02))
            c.on_odom(t, x, y, 0.0)
            if c.lio_slipped() and first[0] is None:
                first[0] = hover
                c.anchor_drift()
        self.assertIsNotNone(first[0], 'never tripped')
        self.assertLess(first[0], 100.0, 'caught after two jolts (0.7 m), well before 1 m')
        est = c.drift_est()
        self.assertLess(math.hypot(est[0] - true[0], est[1] - true[1]), 0.25,
                        'estimate %s vs true %s' % (est, true))

    def test_threshold_scales_with_flow_path(self):
        c = fresh_cache()
        run_trace(c, 35.0, (0.5, 0.0), (0.5, 0.0))
        self.assertAlmostEqual(c.drift_win_path, 0.5 * 30.0, delta=0.6)
        self.assertAlmostEqual(c.drift_threshold(), 0.30 + 0.02 * c.drift_win_path, places=6)
        self.assertGreater(c.drift_threshold(), 0.55)

    def test_flow_gap_restarts_the_window_and_pauses_the_estimate(self):
        c = fresh_cache()
        pos, t = run_trace(c, 35.0, (0.0, 0.2), (0.0, 0.0))     # sliding 0.2 m/s with flow still
        self.assertTrue(c.lio_slipped())
        c.anchor_drift()
        e0 = c.drift_est()
        for k in (1.0, 1.1):                                     # no flow for 1 s
            c.now = t + k
            c.on_odom(c.now, pos[0], pos[1] + 0.2, 0.0)
        self.assertFalse(c.lio_slipped(), 'window restarted: no reference')
        self.assertEqual(c.drift_est(), e0, 'no integration across the gap')

    def test_estimate_stops_growing_once_the_window_is_clean(self):
        """The flow's 1-2 % path error must not pile up for the rest of the flight."""
        c = fresh_cache()
        pos, t = run_trace(c, 40.0, (0.0, 0.0), (0.0, 0.0))
        pos, t = run_trace(c, 2.0, (0.0, 0.35), (0.0, 0.0), t0=t, pos=pos)   # a 0.7 m jolt in 2 s
        pos, t = run_trace(c, 20.0, (0.0, 0.0), (0.0, 0.0), t0=t, pos=pos)
        self.assertTrue(c.lio_slipped())
        c.anchor_drift()
        pos, t = run_trace(c, 60.0, (0.5, 0.0), (0.5, 0.0), t0=t, pos=pos, scale=0.98)
        e1 = c.drift_est()
        pos, t = run_trace(c, 300.0, (0.5, 0.0), (0.5, 0.0), t0=t, pos=pos, scale=0.98)
        e2 = c.drift_est()
        self.assertLess(math.hypot(e2[0] - e1[0], e2[1] - e1[1]), 0.05)
        self.assertAlmostEqual(e2[1], 0.7, delta=0.25)


class _Fly(object):
    """TestActive's helpers (explore, fly_with_flow, ...) without re-running its tests."""

    def __init__(self):
        self._h = test_active.TestActive('test_active_mode_and_rate')

    def __getattr__(self, name):
        return getattr(self._h, name)

    def trail(self, s, seconds=34.0):
        """Fly east with agreeing flow: fills the 30 s window and lays breadcrumbs."""
        self.fly_with_flow(s, seconds, (0.5, 0.0), (0.5, 0.0))

    def settle_back_off(self, s, limit=40.0):
        """Run the back-off with the vehicle tracking the setpoint (as the controller would)."""
        for _ in range(int(limit / s.ctx.dt)):
            if not s.ctx.relocalising:
                break
            if s.out.cmds:
                c = s.out.cmds[-1][1]
                s.pose = (c['x'], c['y'], c['z'])
            s.step()


class TestDriftReaction(unittest.TestCase):
    def setUp(self):
        self.h = _Fly()

    def slide(self, s, seconds=5.5):
        """FAST-LIO slides 0.12 m/s with the flow still (trips at ~0.56 m), then both stop."""
        self.h.fly_with_flow(s, seconds, (0.0, 0.12), (0.0, 0.0))
        self.h.fly_with_flow(s, 0.5, (0.0, 0.0), (0.0, 0.0))

    def test_soft_alarm_backs_off_slowly_then_hands_back(self):
        h = self.h
        s = Sim()
        h.explore(s)
        h.trail(s)
        n0 = len(s.out.cmds)
        self.slide(s)
        self.assertTrue(s.ctx.relocalising)
        self.assertIsNone(s.ctx.return_reason, 'first alarm below drift_hard_m is soft')
        self.assertEqual(s.ctx.slip_trips, 1)
        self.assertTrue(any(k == 'drift' and 'soft' in text for _, k, text in s.ctx.events))
        self.assertTrue(s.c.drift_active())
        self.assertEqual(s.ctx.phase, 'EXPLORATION')
        cmds = [c for _, c in s.out.cmds[n0:]]
        self.assertTrue(cmds)
        lead = max(math.hypot(c['x'] - s.pose[0], c['y'] - s.pose[1]) for c in cmds[-5:])
        self.assertLessEqual(lead, s.p.drift_lead + 1e-6, 'slow: setpoint lead is drift_lead')
        self.assertEqual(s.ctx.reloc.stage, 'back')
        self.assertLess(cmds[-1]['x'], s.pose[0], 'back along the trail')
        h.settle_back_off(s)
        self.assertFalse(s.ctx.relocalising)
        self.assertGreaterEqual(math.hypot(s.pose[0] - 17.0, s.pose[1]), 0.0)
        n1 = len(s.out.cmds)
        h.fly_with_flow(s, 2, (0.0, 0.0), (0.0, 0.0))
        self.assertEqual(len(s.out.cmds), n1, 'lease back to FUEL')

    def test_second_alarm_ends_exploration_and_returns(self):
        h = self.h
        s = Sim()
        h.explore(s)
        h.trail(s)
        self.slide(s)
        h.settle_back_off(s)
        self.assertIsNone(s.ctx.return_reason)
        h.fly_with_flow(s, 40, (0.5, 0.0), (0.5, 0.0))           # window refills
        self.slide(s)
        self.assertEqual(s.ctx.slip_trips, 2)
        self.assertIn('FAST-LIO drift', s.ctx.return_reason)
        s.c.on_completed(s.t, True)
        h.fly_with_flow(s, 1.0, (0.0, 0.0), (0.0, 0.0))
        self.assertEqual(s.ctx.phase, 'RETURN')
        self.assertIn('stop_exploration', s.out.would)
        self.assertTrue(s.ctx.events[-1][1] == 'drift' and 'hard' in s.ctx.events[-1][2])

    def test_large_estimate_is_hard_at_once(self):
        h = self.h
        s = Sim()
        s.p.drift_hard_m = 0.35
        h.explore(s)
        h.trail(s)
        self.slide(s)
        self.assertEqual(s.ctx.slip_trips, 1)
        self.assertIn('FAST-LIO drift', s.ctx.return_reason)
        self.assertFalse(s.ctx.relocalising)

    def test_return_target_is_shifted_by_the_estimate(self):
        h = self.h
        s = Sim()
        s.p.drift_hard_m = 0.35
        h.explore(s)
        s.ctx.pad_xy = (0.05, -0.02)
        h.trail(s)
        self.slide(s)
        est = s.c.drift_est()
        s.c.on_completed(s.t, True)                       # FUEL acknowledges the stop
        h.fly_with_flow(s, 2.0, (0.0, 0.0), (0.0, 0.0))
        leaf = s.tree.root.tip()
        wps = None
        for n in s.tree.root.iterate():
            if n.name == 'FollowBreadcrumbs':
                wps = n.path.wps
        self.assertIsNotNone(wps)
        self.assertAlmostEqual(wps[-1][0], 0.05 + est[0], places=3)
        self.assertAlmostEqual(wps[-1][1], -0.02 + est[1], places=3)
        self.assertGreater(math.hypot(est[0], est[1]), 0.35)
        self.assertIsNotNone(leaf)

    def test_estimate_over_land_limit_lands_in_place(self):
        h = self.h
        s = Sim()
        h.explore(s)
        s.c._drift_on, s.c._drift_acc = True, (1.2, 1.0)      # |1.56| > 1.5
        h.fly_with_flow(s, 1.0, (0.0, 0.0), (0.0, 0.0))
        self.assertIn('FAST-LIO drift estimate', s.ctx.safety_reason)
        self.assertEqual(s.ctx.phase, 'LAND')
        self.assertIn('landing_mode', s.out.would)
        self.assertNotIn('cut_vision', s.out.would)
        self.assertEqual(s.out.would.count('request_land'), 0, 'OFFBOARD descent in place')

    def test_estimate_under_land_limit_does_not_land(self):
        h = self.h
        s = Sim()
        h.explore(s)
        s.c._drift_on, s.c._drift_acc = True, (0.9, 0.0)
        h.fly_with_flow(s, 1.0, (0.0, 0.0), (0.0, 0.0))
        self.assertIsNone(s.ctx.safety_reason)

    def test_lost_flow_with_a_hard_estimate_lands(self):
        h = self.h
        s = Sim()
        h.explore(s)
        s.c._drift_on, s.c._drift_acc = True, (0.7, 0.0)
        h.fly_with_flow(s, 12.0, (0.0, 0.0), (0.0, 0.0), flow=False)
        self.assertIn('optical flow lost', s.ctx.safety_reason)

    def test_pilot_latched_nothing_happens(self):
        h = self.h
        s = Sim()
        h.explore(s)
        h.trail(s)
        s.c.pilot_latched = True
        n0 = len(s.out.cmds)
        self.slide(s)
        self.assertFalse(s.ctx.relocalising)
        self.assertIsNone(s.ctx.return_reason)
        self.assertEqual(s.ctx.slip_trips, 0)
        s.c._drift_on, s.c._drift_acc = True, (2.0, 0.0)
        h.fly_with_flow(s, 2.0, (0.0, 0.0), (0.0, 0.0))
        self.assertIsNone(s.ctx.safety_reason)
        self.assertEqual(s.out.would.count('request_land'), 0)
        self.assertEqual(s.out.would.count('request_disarm'), 0)
        self.assertEqual(len(s.out.cmds), n0)


class TestDwell(unittest.TestCase):
    def setUp(self):
        self.h = _Fly()

    def test_dwell_abandons_the_target_then_a_second_ends_exploration(self):
        h = self.h
        s = Sim()
        h.explore(s)
        h.trail(s, 20.0)
        here = s.pose
        h.fly_with_flow(s, 59.0, (0.0, 0.0), (0.0, 0.0))
        self.assertFalse(s.ctx.relocalising, 'under dwell_s')
        h.fly_with_flow(s, 3.0, (0.0, 0.0), (0.0, 0.0))
        self.assertEqual(s.ctx.dwell_trips, 1)
        self.assertTrue(s.ctx.relocalising)
        self.assertTrue(any(k == 'dwell' for _, k, _ in s.ctx.events))
        self.assertIsNone(s.ctx.return_reason)
        h.settle_back_off(s)
        self.assertFalse(s.ctx.relocalising)
        self.assertIn('rearm_trigger', s.out.would)
        s.pose = (here[0] + 0.3, here[1], here[2])               # back in the same place
        h.fly_with_flow(s, 64.0, (0.0, 0.0), (0.0, 0.0))
        self.assertEqual(s.ctx.dwell_trips, 2)
        self.assertIn('dwell', s.ctx.return_reason)
        s.c.on_completed(s.t, True)
        h.fly_with_flow(s, 1.0, (0.0, 0.0), (0.0, 0.0))
        self.assertEqual(s.ctx.phase, 'RETURN')

    def test_moving_vehicle_never_dwells(self):
        h = self.h
        s = Sim()
        h.explore(s)
        for _ in range(8):                                       # 80 s of slow laps in a 3 m box
            h.fly_with_flow(s, 5, (0.5, 0.0), (0.5, 0.0))
            h.fly_with_flow(s, 5, (-0.5, 0.0), (-0.5, 0.0), yaw=math.pi)
        self.assertEqual(s.ctx.dwell_trips, 0)
        self.assertFalse(s.ctx.relocalising)

    def test_dwell_check_off_and_pilot(self):
        h = self.h
        s = Sim()
        h.explore(s)
        h.trail(s, 20.0)
        s.c.pilot_latched = True
        h.fly_with_flow(s, 70.0, (0.0, 0.0), (0.0, 0.0))
        self.assertEqual(s.ctx.dwell_trips, 0)
        s2 = Sim()
        s2.p.dwell_check = False
        h.explore(s2)
        h.trail(s2, 20.0)
        h.fly_with_flow(s2, 70.0, (0.0, 0.0), (0.0, 0.0))
        self.assertEqual(s2.ctx.dwell_trips, 0)


class TestPadAndHandoff(unittest.TestCase):
    def setUp(self):
        self.h = _Fly()

    def test_preflight_gate_records_pad_xy_in_both_frames(self):
        s = Sim()
        s.c.now = 1.0
        s.c.on_pose(1.0, 0.07, -0.04, 0.12, 0.0)
        s.c.on_odom(1.0, -0.02, 0.03, 0.0)
        leaf = PreflightGate('g', s.ctx)
        leaf.initialise()
        self.assertEqual(leaf.update(), Status.SUCCESS)
        self.assertEqual(s.ctx.pad_xy, (0.07, -0.04))
        self.assertEqual(s.ctx.pad_lio, (-0.02, 0.03))
        self.assertAlmostEqual(s.ctx.pad_z, 0.12)

    def test_pad_is_refreshed_until_armed_then_frozen(self):
        s = Sim()
        s.ctx.pad_z = 0.1
        leaf = ArmAndClimb('a', s.ctx)
        leaf.initialise()
        s.c.now = 5.0
        s.c.on_pose(5.0, 0.0, 0.0, 0.1, 0.0)
        s.c.on_odom(5.0, 0.05, 0.0, 0.0)
        leaf.update()
        s.c.now = 25.0
        s.c.on_pose(25.0, 0.0, 0.0, 0.1, 0.0)
        s.c.on_odom(25.0, 0.09, 0.0, 0.0)                         # FAST-LIO has settled 9 cm out
        leaf.update()
        self.assertEqual(s.ctx.pad_lio, (0.09, 0.0))
        s.c.on_state(26.0, True, 'OFFBOARD')
        s.c.now = 30.0
        s.c.on_odom(30.0, 0.5, 0.0, 0.0)
        s.c.on_pose(30.0, 0.5, 0.0, 0.1, 0.0)
        leaf.update()
        self.assertEqual(s.ctx.pad_lio, (0.09, 0.0), 'frozen once armed')

    def _align(self, s, lio, seconds, speed=(0.0, 0.0)):
        """Tick AlignOverPad with FAST-LIO at `lio` and the EKF 0.1 m off it."""
        leaf = AlignOverPad('a', s.ctx)
        s.c.on_state(s.t, True, 'OFFBOARD')
        s.c.on_pose(s.t, lio[0] + 0.1, lio[1], 1.2, 0.0)
        leaf.initialise()
        r = Status.RUNNING
        t_ok = None
        for k in range(int(seconds / s.ctx.dt)):
            s.t += s.ctx.dt
            s.c.now = s.t
            x, y = lio[0] + speed[0] * k * s.ctx.dt, lio[1] + speed[1] * k * s.ctx.dt
            s.c.on_odom(s.t, x, y, 0.0)
            s.c.on_pose(s.t, x + 0.1, y, 1.2, 0.0)
            s.c.speed = math.hypot(*speed)
            r = leaf.update()
            if r == Status.SUCCESS:
                t_ok = k * s.ctx.dt
                break
        return r, t_ok, leaf

    def pad_sim(self, legacy=False):
        s = Sim()
        h = self.h
        h.explore(s)
        s.ctx.pad_xy, s.ctx.pad_lio, s.ctx.pad_z = (0.10, 0.0), (0.09, 0.0), 0.0
        if legacy:
            legacy_align(s.p)
        return s

    def test_handoff_needs_008_m_on_the_lio_distance_and_settle(self):
        """Legacy hand-off (the p2 params set back to the 12 Nov values)."""
        s = self.pad_sim(legacy=True)
        r, t_ok, leaf = self._align(s, (0.09 + 0.12, 0.0), 6.0)       # 0.12 m off on LIO
        self.assertEqual(r, Status.RUNNING, 'old 0.25 m accept would have handed over')
        s = self.pad_sim(legacy=True)
        r, t_ok, _ = self._align(s, (0.09 + 0.05, 0.0), 6.0)
        self.assertEqual(r, Status.SUCCESS)
        self.assertGreaterEqual(t_ok, s.p.align_settle_s - 0.06)
        self.assertLess(t_ok, s.p.align_settle_s + 0.2)

    def test_handoff_needs_005_ms(self):
        """Legacy hand-off (the p2 params set back to the 12 Nov values)."""
        s = self.pad_sim(legacy=True)
        r, _, _ = self._align(s, (0.09, 0.0), 4.0, speed=(0.0, 0.0))
        self.assertEqual(r, Status.SUCCESS)
        s = self.pad_sim(legacy=True)
        s.p.align_timeout_s = 100.0
        s.c.speed = 0.0
        leaf = AlignOverPad('a', s.ctx)
        leaf.initialise()
        for _ in range(100):
            s.t += s.ctx.dt
            s.c.now = s.t
            s.c.on_odom(s.t, 0.09, 0.0, 0.0)
            s.c.on_pose(s.t, 0.19, 0.0, 1.2, 0.0)
            s.c.speed = 0.08                                           # drifting past 0.05 m/s
            self.assertEqual(leaf.update(), Status.RUNNING)

    def test_timeout_is_20_s(self):
        s = self.pad_sim()
        r, t_ok, _ = self._align(s, (0.09 + 0.3, 0.0), 19.0)
        self.assertEqual(r, Status.RUNNING)
        r, t_ok, _ = self._align(s, (0.09 + 0.3, 0.0), 21.0)
        self.assertEqual(r, Status.SUCCESS)
        self.assertGreaterEqual(t_ok, 19.9)

    def test_auto_mode_keeps_the_old_handoff(self):
        s = self.pad_sim()
        s.p.land_mode = 'auto'
        r, t_ok, _ = self._align(s, (0.09 + 0.12, 0.0), 6.0, speed=(0.0, 0.0))
        self.assertEqual(r, Status.SUCCESS, 'old descend_accept 0.40 m / 1 s')
        self.assertLess(t_ok, 1.3)

    def test_setpoint_is_pad_on_lio_plus_ekf_offset(self):
        """Legacy hand-off (the p2 params set back to the 12 Nov values)."""
        s = self.pad_sim(legacy=True)
        leaf = AlignOverPad('a', s.ctx)
        leaf.initialise()
        for _ in range(60):
            s.t += s.ctx.dt
            s.c.now = s.t
            s.c.on_odom(s.t, 0.5, 0.2, 0.0)
            s.c.on_pose(s.t, 0.65, 0.17, 1.2, 0.0)                    # EKF is (+0.15, -0.03) off LIO
            leaf.update()
        c = s.out.cmds[-1][1]
        self.assertAlmostEqual(c['x'], 0.5 + (0.09 - 0.5) * 0 + 0.0, delta=0.7)   # lead-limited toward it
        sp = s.ctx.pad_guide.setpoint()
        self.assertAlmostEqual(sp[0], 0.09 + 0.15, places=2)
        self.assertAlmostEqual(sp[1], 0.0 - 0.03, places=2)


class TestPadDescent(unittest.TestCase):
    """LandAndConfirm in land_mode offboard: descend onto the recorded pad on FAST-LIO."""

    def setUp(self):
        self.h = _Fly()

    def landing_sim(self):
        s = Sim()
        self.h.explore(s)
        s.ctx.pad_xy, s.ctx.pad_lio, s.ctx.pad_z = (0.10, 0.0), (0.09, 0.0), 0.0
        s.c.on_state(s.t, True, 'OFFBOARD')
        return s

    def drive(self, s, leaf, seconds, lio, off=(0.15, -0.10), z0=1.2, lio_on=lambda t: True,
              rng_on=True, jitter=None):
        """Vehicle = EKF pose tracking the last setpoint; FAST-LIO = EKF - off. Returns the state."""
        pose = [lio[0] + off[0], lio[1] + off[1], z0]
        if s.out.cmds:
            pose = [pose[0], pose[1], pose[2]]
        trace = []
        for _ in range(int(seconds / s.ctx.dt)):
            s.t += s.ctx.dt
            s.c.now = s.t
            if lio_on(s.t):
                jx = jitter(s.t) if jitter else 0.0
                s.c.on_odom(s.t, pose[0] - off[0] + jx, pose[1] - off[1], 0.0)
            else:
                s.c.on_odom(s.t)
            s.c.on_pose(s.t, pose[0], pose[1], pose[2], 0.0)
            s.c.speed = 0.0
            if rng_on and pose[2] > -0.45:
                s._rn = getattr(s, '_rn', 0) + 1
                s.c.on_range(s.t, max(0.04, pose[2] - s.ctx.pad_z + 0.2 + 0.001 * (s._rn % 7)))
            n = len(s.out.cmds)
            leaf.update()
            if len(s.out.cmds) > n:
                c = s.out.cmds[-1][1]
                pose = [c['x'], c['y'], max(-1.0, c['z'])]
            trace.append((s.t, tuple(pose)))
        return pose, trace

    def start(self, s, lio=(0.09, 0.0), off=(0.15, -0.10)):
        s.c.on_pose(s.t, lio[0] + off[0], lio[1] + off[1], 1.2, 0.0)
        s.c.now = s.t
        s.c.on_odom(s.t, lio[0], lio[1], 0.0)
        s.c.on_range(s.t, 1.3)
        leaf = LandAndConfirm('l', s.ctx)
        leaf.initialise()
        return leaf

    def test_descends_offboard_onto_the_pad_on_lio(self):
        s = self.landing_sim()
        leaf = self.start(s)
        self.assertFalse(leaf.legacy)
        self.assertIn('landing_mode', s.out.would)
        pose, trace = self.drive(s, leaf, 5.0, (0.09, 0.0))
        self.assertEqual(s.out.would.count('request_land'), 0, 'no AUTO.LAND while descending')
        more, _ = self.drive(s, leaf, 7.0, (0.09, 0.0), z0=pose[2])
        pose = more
        # EKF-frame setpoint = pad(LIO) + (EKF - LIO): the vehicle's LIO position ends on the pad.
        self.assertAlmostEqual(pose[0] - 0.15, 0.09, delta=0.02)
        self.assertAlmostEqual(pose[1] + 0.10, 0.0, delta=0.02)
        self.assertLessEqual(pose[2], s.ctx.pad_z - s.p.land_floor_below_pad + 0.2)
        zs = [p[2] for _, p in trace]
        self.assertTrue(all(b <= a + 1e-9 for a, b in zip(zs, zs[1:])), 'monotonic descent')

    def test_xy_is_frozen_under_025_m_of_range(self):
        s = self.landing_sim()
        leaf = self.start(s)
        jit = lambda t: 0.05 * math.sin(40 * t)                       # LIO jitter on the floor
        pose, trace = self.drive(s, leaf, 14.0, (0.09, 0.0), jitter=jit)
        low = [(t, p) for t, p in trace if p[2] < 0.0]      # range under 0.2 m
        self.assertTrue(low, 'reached the floor')
        xs = set(round(p[0], 6) for _, p in low)
        self.assertEqual(len(xs), 1, 'xy frozen in the last 0.25 m')
        self.assertTrue(s.ctx.pad_guide.frozen)

    def test_lio_stale_falls_back_to_auto_land(self):
        s = self.landing_sim()
        leaf = self.start(s)
        self.drive(s, leaf, 1.5, (0.09, 0.0))
        self.assertEqual(s.out.would.count('request_land'), 0)
        self.drive(s, leaf, 2.0, (0.09, 0.0), lio_on=lambda t: False)
        self.assertEqual(s.out.would.count('request_land'), 1)
        self.assertTrue(s.ctx.mode_land_requested)

    def test_lio_stale_at_handoff_uses_auto_land(self):
        s = self.landing_sim()
        s.c.now = s.t + 5.0                                            # last LIO pose long gone
        leaf = LandAndConfirm('l', s.ctx)
        leaf.initialise()
        self.assertTrue(leaf.legacy)
        self.assertEqual(s.out.would.count('request_land'), 1)

    def test_stalled_descent_still_requests_auto_land(self):
        s = self.landing_sim()
        leaf = self.start(s)
        for _ in range(int(10.0 / s.ctx.dt)):                          # vehicle never comes down
            s.t += s.ctx.dt
            s.c.now = s.t
            s.c.on_odom(s.t, 0.09, 0.0, 0.0)
            s.c.on_pose(s.t, 0.24, -0.10, 1.2, 0.0)
            leaf.update()
        self.assertEqual(s.out.would.count('request_land'), 1)

    def test_land_mode_auto_requests_auto_land_at_once(self):
        s = self.landing_sim()
        s.p.land_mode = 'auto'
        leaf = self.start(s)
        self.assertTrue(leaf.legacy)
        self.assertEqual(s.out.would.count('request_land'), 1)
        self.assertNotIn('landing_mode', s.out.would)

    def test_disarm_logic_is_the_failsafes(self):
        s = self.landing_sim()
        leaf = self.start(s)
        pose, _ = self.drive(s, leaf, 14.0, (0.09, 0.0))
        s.c.on_extended_state(s.t, 1)
        self.drive(s, leaf, 6.0, (0.09, 0.0), z0=pose[2])
        self.assertGreaterEqual(s.out.would.count('request_disarm'), 1)

    def test_pilot_latched_no_mode_no_disarm(self):
        s = self.landing_sim()
        s.c.pilot_latched = True
        s.c.now = s.t
        s.c.on_odom(s.t, 0.09, 0.0, 0.0)
        leaf = LandAndConfirm('l', s.ctx)
        leaf.initialise()
        self.assertTrue(leaf.legacy)
        self.assertEqual(s.out.would.count('request_land'), 0)
        # Pad descent in progress, pilot takes over, FAST-LIO goes stale: still no request.
        s2 = self.landing_sim()
        leaf2 = self.start(s2)
        self.drive(s2, leaf2, 1.0, (0.09, 0.0))
        s2.c.pilot_latched = True
        self.drive(s2, leaf2, 3.0, (0.09, 0.0), lio_on=lambda t: False)
        self.assertEqual(s2.out.would.count('request_land'), 0)
        self.assertEqual(s2.out.would.count('request_disarm'), 0)


class TestReview3(unittest.TestCase):
    """Opus review of bt2: shifted return, false-alarm cost, hardware defaults, back-off order."""

    def setUp(self):
        self.h = _Fly()

    def slide(self, s, seconds=5.5, v=0.12):
        self.h.fly_with_flow(s, seconds, (0.0, v), (0.0, 0.0))
        self.h.fly_with_flow(s, 0.5, (0.0, 0.0), (0.0, 0.0))

    # 1. every return waypoint is shifted
    def test_hard_return_shifts_trail_door_and_pad(self):
        h = self.h
        s = Sim()
        s.p.drift_hard_m = 0.35
        h.explore(s)
        s.ctx.pad_xy = (0.05, -0.02)
        h.trail(s)
        self.slide(s)
        est = s.c.drift_est()
        self.assertGreater(math.hypot(*est), 0.35)
        s.c.on_completed(s.t, True)
        h.fly_with_flow(s, 2.0, (0.0, 0.0), (0.0, 0.0))
        fb = [n for n in s.tree.root.iterate() if n.name == 'FollowBreadcrumbs'][0]
        wps, base, tags = fb.path.wps, fb.base, fb.tags
        self.assertGreater(len(wps), 10)
        e = s.c.drift_shift()
        self.assertEqual(e, est)
        for i in range(fb.path.i, len(wps)):
            self.assertAlmostEqual(wps[i][0], base[i][0] + e[0] - tags[i][0], places=6)
            self.assertAlmostEqual(wps[i][1], base[i][1] + e[1] - tags[i][1], places=6)
        # crumbs laid before the first alarm (tag 0) and the door/pad all moved by the estimate
        self.assertAlmostEqual(wps[-5][1] - base[-5][1], e[1], places=6)    # door waypoint
        self.assertAlmostEqual(wps[-1][1], -0.02 + e[1], places=6)
        self.assertAlmostEqual(wps[0][1] - base[0][1], e[1] - tags[0][1], places=6)

    def test_crumbs_laid_under_a_shift_are_shifted_by_the_difference(self):
        s = Sim()
        s.c._drift_on, s.c.drift_hard, s.c._drift_acc = True, True, (0.0, 0.5)
        s.c.pose = (3.0, 1.0, 1.2)
        s.ctx.record_crumb()
        self.assertEqual(s.ctx.crumbs.tags[-1], (0.0, 0.5))
        self.assertEqual(len(s.ctx.crumbs.home_tags()), len(s.ctx.crumbs.home_waypoints(0.0, 0.0)))

    # 2. a lone false alarm does not move the landing target
    def test_single_false_alarm_leaves_the_landing_target_alone(self):
        h = self.h
        s = Sim()
        h.explore(s)
        s.ctx.pad_xy, s.ctx.pad_lio = (0.10, 0.0), (0.09, 0.0)
        h.fly_with_flow(s, 33.0, (0.0, 0.0), (0.0, 0.0))
        h.fly_with_flow(s, 5.0, (0.0, 0.07), (0.0, 0.0))        # 0.35 m just over the 0.30 limit
        h.fly_with_flow(s, 0.5, (0.0, 0.0), (0.0, 0.0))
        self.assertEqual(s.ctx.slip_trips, 1)
        self.assertTrue(s.c.drift_active())
        self.assertLess(math.hypot(*s.c.drift_est()), 0.5)
        self.assertEqual(s.c.drift_shift(), (0.0, 0.0))
        self.assertEqual(s.ctx.pad_guide.pad_ekf(), (0.10, 0.0))
        self.assertEqual(s.ctx.pad_guide.pad_lio_target(), (0.09, 0.0))
        h.fly_with_flow(s, 40.0, (0.0, 0.0), (0.0, 0.0))        # windows agree again
        self.assertFalse(s.c.drift_active(), 'soft estimate dropped')
        self.assertTrue(any('CLEARED' in t for _, _, t in s.ctx.events))

    def test_confirmed_or_hard_estimate_is_applied(self):
        s = Sim()
        s.c._drift_on, s.c._drift_acc = True, (0.0, 0.4)
        self.assertEqual(s.c.drift_shift(), (0.0, 0.0))
        s.c.drift_hard = True
        self.assertEqual(s.c.drift_shift(), (0.0, 0.4))
        s2 = Sim()
        s2.c._drift_on, s2.c._drift_acc = True, (0.0, 0.55)
        s2.c.drift_confirmed = True
        self.assertEqual(s2.c.drift_shift(), (0.0, 0.55))

    # 3. hardware defaults
    def test_hardware_defaults_to_auto_land_and_log_only(self):
        from test_tree import CFG
        sim = params.load(lambda k, d: False if k == '~shadow' else CFG.get(k, d))
        self.assertEqual((sim.land_mode, sim.drift_action), ('offboard', 'react'))
        hw_cfg = dict(CFG)
        hw_cfg['/hardware'] = {'fcu': {'url': '/dev/ttyTHS1:921600'}}
        hw = params.load(lambda k, d: False if k == '~shadow' else hw_cfg.get(k, d))
        self.assertEqual((hw.land_mode, hw.drift_action), ('auto', 'log'))
        hw_cfg['/nidar/mission_bt'] = {'land_mode': 'offboard', 'drift_action': 'react'}
        hw2 = params.load(lambda k, d: False if k == '~shadow' else hw_cfg.get(k, d))
        self.assertEqual((hw2.land_mode, hw2.drift_action), ('offboard', 'react'))

    def test_log_only_trips_and_dwells_are_logged_not_acted_on(self):
        h = self.h
        s = Sim()
        s.p.drift_action = 'log'
        h.explore(s)
        h.trail(s)
        self.slide(s)
        self.assertEqual(s.ctx.slip_trips, 1)
        self.assertTrue(any('log only' in t for _, k, t in s.ctx.events))
        self.assertFalse(s.ctx.relocalising)
        self.assertIsNone(s.ctx.return_reason)
        self.assertEqual(s.c.drift_shift(), (0.0, 0.0))
        s.c._drift_acc = (2.0, 0.0)
        h.fly_with_flow(s, 2.0, (0.0, 0.0), (0.0, 0.0))
        self.assertIsNone(s.ctx.safety_reason)
        h.fly_with_flow(s, 65.0, (0.0, 0.0), (0.0, 0.0))
        self.assertGreaterEqual(s.ctx.dwell_trips, 1)
        self.assertFalse(s.ctx.relocalising)
        self.assertIsNone(s.ctx.return_reason)

    # 4. back-off walks the trail
    def test_backoff_follows_the_crumbs_in_reverse(self):
        h = self.h
        s = Sim()
        h.explore(s)
        crumbs = [(0.0, 0.0), (0.5, 0.0), (1.0, 0.0), (1.5, 0.0), (2.0, 0.0), (2.0, 0.5),
                  (2.0, 1.0)]
        s.ctx.crumbs.crumbs = list(crumbs)
        s.ctx.crumbs.tags = [(0.0, 0.0)] * len(crumbs)
        s.pose = (2.0, 1.0, s.pose[2])
        s.step(2, pose=s.pose)
        self.assertTrue(s.ctx.reloc._start_backoff('test'))
        self.assertEqual(s.ctx.reloc.wps, list(reversed(crumbs))[:6])
        self.assertEqual(s.ctx.reloc.wps[-1], (0.5, 0.0))
        s.step(2, pose=s.pose)
        c = s.out.cmds[-1][1]
        self.assertAlmostEqual(c['x'], 2.0, places=2)
        self.assertLess(c['y'], 1.0, 'towards the previous crumb, down the trail')
        self.assertGreater(c['y'], 0.65, 'not the straight line to (0.5, 0)')
        seen = []
        for _ in range(int(60 / s.ctx.dt)):
            if not s.ctx.relocalising:
                break
            s.pose = (c['x'], c['y'], c['z'])
            s.step(pose=s.pose)
            c = s.out.cmds[-1][1]
            seen.append(s.ctx.reloc.wi)
        self.assertEqual(seen, sorted(seen))
        self.assertFalse(s.ctx.relocalising)

    # 5. the estimate survives a back-off's window reset and keeps accumulating
    def test_back_off_reset_keeps_and_continues_the_estimate(self):
        c = fresh_cache()
        pos, t = run_trace(c, 35.0, (0.0, 0.0), (0.0, 0.0))
        pos, t = run_trace(c, 5.0, (0.0, 0.12), (0.0, 0.0), t0=t, pos=pos)
        self.assertTrue(c.lio_slipped())
        c.anchor_drift()
        e0 = c.drift_est()
        c.reset_slip()
        self.assertEqual(c.drift_est(), e0)
        self.assertFalse(c.lio_slipped())
        pos, t = run_trace(c, 6.0, (0.0, 0.12), (0.0, 0.0), t0=t, pos=pos)    # window refilling
        self.assertAlmostEqual(c.drift_est()[1] - e0[1], 0.72, delta=0.25)

    # 6. timed-out approach descends in place
    def test_far_timeout_descends_in_place_near_timeout_chases(self):
        h = self.h
        pad = TestPadAndHandoff()
        pad.h = h
        s = pad.pad_sim()
        r, t_ok, _ = pad._align(s, (0.09 + 0.5, 0.0), 21.0)
        self.assertEqual(r, Status.SUCCESS)
        g = s.ctx.pad_guide
        self.assertIsNotNone(g.hold)
        self.assertAlmostEqual(g.hold[0], 0.09 + 0.5 + 0.1, places=2)
        self.assertEqual(g.setpoint(), g.hold)
        s2 = pad.pad_sim()
        r, _, _ = pad._align(s2, (0.09 + 0.2, 0.0), 21.0)
        self.assertEqual(r, Status.SUCCESS)
        self.assertIsNone(s2.ctx.pad_guide.hold)

    # 7. starvation does not count towards the hard-trip limit
    def test_starvation_trips_do_not_count_as_drift_trips(self):
        h = self.h
        s = Sim()
        s.p.starve_check = True
        h.explore(s)
        h.fly_with_flow(s, 34, (0.5, 0.0), (0.5, 0.0), frac=0.40)
        h.fly_with_flow(s, 2.5, (0.0, 0.0), (0.0, 0.0), frac=0.05)
        self.assertEqual((s.ctx.slip_trips, s.ctx.starve_trips), (1, 1))
        h.settle_back_off(s)
        h.fly_with_flow(s, 40, (0.5, 0.0), (0.5, 0.0), frac=0.40)
        self.slide(s)
        self.assertEqual(s.ctx.slip_trips, 2)
        self.assertIsNone(s.ctx.return_reason, 'first drift trip is soft')
        self.assertTrue(s.ctx.relocalising)


if __name__ == '__main__':
    unittest.main()
