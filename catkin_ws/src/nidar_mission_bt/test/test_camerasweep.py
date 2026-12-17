#!/usr/bin/env python3
"""2026-11-28 camera sweep (CameraSweep leaf, camera_search): goal sequencing through
/planning/plan_home + RouteFollower + turn + dwell, every stop condition, and enabled: false =
the RETURN exactly as before (same commands, same phases, no notes)."""
import json
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
sys.path.insert(0, os.path.dirname(__file__))

from py_trees.common import Status                                          # noqa: E402

from nidar_mission_bt import logic                                          # noqa: E402
from nidar_mission_bt.behaviours import CameraSweep                         # noqa: E402
import test_padreturn as tp                                                 # noqa: E402
import test_planhome as th                                                  # noqa: E402

FR = 'camera_init'


def goal(x, y, yaw=0.0, gain=10.0):
    return {'x': x, 'y': y, 'yaw': yaw, 'gain': gain, 'tx': x + 1.0, 'ty': y}


class SweepSim(object):
    """A return_sim with a trail, the sweep leaf, a P-controlled vehicle (position and yaw) and a
    tracker that publishes at 1 Hz."""

    def __init__(self, goals=(), pct=40.0, ru=50, start=(6.0, 0.0), mission_s=300.0,
                 replies=None, **cfg):
        self.s = s = tp.return_sim([], door=(2.0, 0.0))
        s.ctx.crumbs = logic.Breadcrumbs(s.p.crumb_spacing, s.p.crumb_loop_radius)
        th.lay(s.ctx.crumbs, th.line((2.5, 0.0), (6.0, 0.0)))
        s.p.return_planner['enabled'] = True
        c = dict(enabled=True)
        c.update(cfg)
        s.p.camera_search.update(c)
        s.ctx.return_reason = 'FUEL completed'
        s.c.armed_since = s.t - mission_s
        self.goals, self.pct, self.ru = list(goals), pct, ru
        self.pos, self.yaw = list(start), 0.0
        self.pub = True
        self.fake = th.FakePlanner(*(replies or [self.straight]))
        s.out.plan_home = self.fake
        self.leaf = CameraSweep('sweep', s.ctx)
        s.c.now = s.t
        s.c.on_pose(s.t, self.pos[0], self.pos[1], 1.2, self.yaw)
        self.last_pub = None
        self.publish()
        self.leaf.initialise()
        self.cmds = s.out.cmds

    def straight(self):
        """The plan: a straight line from the request's start to its goal."""
        a, b = self.fake.calls[-1][0], self.fake.calls[-1][1]
        return th.Req(th.line(a, b, 0.5))

    def publish(self):
        s = self.s
        if self.pub:
            s.c.on_cam_status(s.t, json.dumps({'t': s.t, 'frame': FR, 'free_cells': 1000,
                                               'framed_cells': 400, 'framed_pct': self.pct,
                                               'reachable_unframed': self.ru}), FR)
            s.c.on_cam_goals(s.t, json.dumps({'t': s.t, 'frame': FR, 'goals': self.goals}), FR)
        self.last_pub = s.t

    def tick(self, n=1, kp=1.2, vmax=0.6, move=True):
        s, r = self.s, None
        for _ in range(n):
            s.t += s.ctx.dt
            s.c.now = s.t
            s.c.on_odom(s.t)
            s.c.on_pose(s.t, self.pos[0], self.pos[1], 1.2, self.yaw)
            s.c.speed = 0.3
            if s.t - self.last_pub >= 1.0:
                self.publish()
            n0 = len(self.cmds)
            r = self.leaf.update()
            if r != Status.RUNNING:
                return r
            if move and len(self.cmds) > n0:
                c = self.cmds[-1][1]
                vx, vy = kp * (c['x'] - self.pos[0]), kp * (c['y'] - self.pos[1])
                v = math.hypot(vx, vy)
                if v > vmax:
                    vx, vy = vx * vmax / v, vy * vmax / v
                self.pos[0] += vx * s.ctx.dt
                self.pos[1] += vy * s.ctx.dt
                dy = math.atan2(math.sin(c['yaw'] - self.yaw), math.cos(c['yaw'] - self.yaw))
                self.yaw += max(-0.8 * s.ctx.dt, min(0.8 * s.ctx.dt, 2.0 * dy * s.ctx.dt))
        return r

    def run(self, seconds):
        for _ in range(int(seconds / self.s.ctx.dt)):
            r = self.tick()
            if r != Status.RUNNING:
                return r
        return Status.RUNNING

    def notes(self, text):
        return [n for _, n in self.s.ctx.notes if text in n]


class TestSequencing(unittest.TestCase):
    def test_two_goals_in_order_each_planned_flown_turned_and_dwelt(self):
        sim = SweepSim([goal(8.0, 1.0, 1.0, 10.0), goal(8.0, -2.0, -1.5, 6.0)],
                       dwell_s=2.0, max_sweep_s=600.0)
        s = sim.s
        r = sim.run(200)
        self.assertEqual(r, Status.SUCCESS)
        self.assertEqual(s.ctx.sweep_goals, 2)
        self.assertEqual(s.ctx.sweep_end_reason, 'no goal left')
        self.assertFalse(s.ctx.sweeping)
        goals_planned = [c[1] for c in sim.fake.calls]
        self.assertEqual(goals_planned, [(8.0, 1.0), (8.0, -2.0)], 'best gain/(dist+bias) first')
        svc = sim.fake.calls[0]
        self.assertEqual(svc[2], '/planning/plan_home')
        self.assertAlmostEqual(svc[5], s.p.camera_search['goal_tol_m'])
        self.assertEqual(s.ctx.phase, 'EXPLORATION')
        self.assertEqual(len(sim.notes('framed from')), 2)

    def test_dwell_faces_the_goal_yaw_for_dwell_s(self):
        sim = SweepSim([goal(8.0, 1.0, 1.0)], dwell_s=2.0)
        s = sim.s
        while s.ctx.sweep_goals == 0 and s.t < 200:
            sim.tick()
            if sim.leaf.stage == 'dwell':
                break
        self.assertEqual(sim.leaf.stage, 'dwell')
        t0 = s.t
        self.assertAlmostEqual(self.last_yaw(sim), 1.0, places=6)
        self.assertLess(abs(math.atan2(math.sin(1.0 - sim.yaw), math.cos(1.0 - sim.yaw))),
                        math.radians(s.p.camera_search['yaw_tol_deg']) + 1e-6)
        while sim.leaf.stage == 'dwell':
            sim.tick()
        self.assertGreaterEqual(s.t - t0, 2.0 - 1e-6)
        self.assertLess(s.t - t0, 2.0 + 0.2)

    @staticmethod
    def last_yaw(sim):
        return sim.cmds[-1][1]['yaw']

    def test_yaw_is_held_while_translating(self):
        sim = SweepSim([goal(10.0, 0.0, 2.0)])
        s = sim.s
        sim.yaw = 0.3
        s.c.on_pose(s.t, sim.pos[0], sim.pos[1], 1.2, 0.3)
        n0 = len(sim.cmds)
        while sim.leaf.stage != 'turn' and s.t < 100:
            sim.tick()
        legs = [c['yaw'] for _, c in sim.cmds[n0:]]
        self.assertTrue(legs)
        self.assertTrue(all(abs(y - 0.3) < 1e-6 for y in legs), 'no turn on the leg')

    def test_commands_come_from_the_mission_lease(self):
        sim = SweepSim([goal(8.0, 1.0)])
        sim.tick(5)
        self.assertTrue(sim.s.ctx.sweeping)
        self.assertEqual(logic.command_owner('EXPLORATION', False, False, False, True), 'mission')
        self.assertEqual(logic.command_owner('EXPLORATION', False, False, False, False), 'planner')

    def test_visited_and_min_gain_goals_are_not_repeated(self):
        sim = SweepSim([goal(8.0, 1.0), goal(8.2, 1.1, gain=9.0), goal(9.0, 2.0, gain=0.5)])
        r = sim.run(200)
        self.assertEqual(r, Status.SUCCESS)
        self.assertEqual(len(sim.fake.calls), 1, 'the 2nd is within visited_radius_m, the 3rd '
                         'under min_gain')
        self.assertEqual(sim.s.ctx.sweep_end_reason, 'no goal left')

    def test_plan_that_misses_the_goal_is_a_failure(self):
        far = th.Req([(6.0, 0.0), (7.0, 0.0)])          # ends 2 m from the goal
        sim = SweepSim([goal(9.0, 0.0)], replies=[far], max_plan_failures=3)
        sim.run(30)
        self.assertEqual(sim.s.ctx.sweep_goals, 0)
        self.assertTrue(sim.notes('plan ends'))


class TestStops(unittest.TestCase):
    def ends(self, sim, why, seconds=60):
        self.assertEqual(sim.run(seconds), Status.SUCCESS)
        self.assertIn(why, sim.s.ctx.sweep_end_reason)
        self.assertFalse(sim.s.ctx.sweeping)

    def test_budget_at_start(self):
        sim = SweepSim([goal(8.0, 1.0)], mission_s=1500.0)
        self.assertEqual(sim.tick(), Status.SUCCESS)
        self.assertIn('budget', sim.s.ctx.sweep_end_reason)
        self.assertEqual(sim.fake.calls, [])

    def test_budget_counts_the_estimated_return(self):
        # 6 m of trail at 0.18 m/s = 33 s + 120 s margins: 1400 s + 153 s >= 1500 s
        sim = SweepSim([goal(8.0, 1.0)], mission_s=1400.0)
        self.assertEqual(sim.tick(), Status.SUCCESS)
        self.assertIn('budget', sim.s.ctx.sweep_end_reason)
        ok = SweepSim([goal(8.0, 1.0)], mission_s=1000.0)
        ok.tick()
        self.assertTrue(ok.s.ctx.sweeping)

    def test_budget_stops_a_goal_whose_leg_does_not_fit(self):
        sim = SweepSim([goal(26.0, 0.0)], start=(6.0, 0.0), mission_s=1150.0)
        self.ends(sim, 'budget: goal', 30)
        self.assertEqual(sim.s.ctx.sweep_goals, 0)

    def test_budget_mid_sweep(self):
        sim = SweepSim([goal(9.0, 0.0)], mission_s=1000.0)
        sim.tick(10)
        sim.s.c.armed_since -= 500.0                      # the clock jumps past the budget
        self.ends(sim, 'budget', 5)

    def test_max_sweep_s(self):
        sim = SweepSim([goal(9.0, 0.0), goal(9.0, 3.0)], max_sweep_s=5.0)
        self.ends(sim, 'max_sweep_s', 30)

    def test_no_goals(self):
        sim = SweepSim([])
        self.ends(sim, 'no goal left', 5)
        self.assertEqual(sim.s.ctx.sweep_goals, 0)

    def test_framed_target_reached(self):
        sim = SweepSim([goal(9.0, 0.0)], pct=96.0, target_pct=95.0)
        self.ends(sim, 'framed', 5)
        self.assertEqual(sim.fake.calls, [])
        sim2 = SweepSim([goal(9.0, 0.0), goal(9.0, 3.0)], target_pct=95.0)
        sim2.run(3)
        sim2.pct = 97.0
        self.ends(sim2, 'framed', 60)

    def test_nothing_reachable_unframed(self):
        self.ends(SweepSim([goal(9.0, 0.0)], ru=0), 'no reachable unframed', 5)

    def test_three_plan_failures(self):
        sim = SweepSim([goal(9.0, 0.0), goal(9.0, 3.0), goal(9.0, -3.0), goal(9.0, 6.0)],
                       replies=[th.Req(None, error='empty plan')], max_plan_failures=3)
        self.ends(sim, '3 consecutive', 30)
        self.assertEqual(len(sim.fake.calls), 3)
        self.assertEqual(sim.s.ctx.sweep_goals, 0)

    def test_a_success_resets_the_failure_count(self):
        bad = th.Req(None, error='empty plan')
        sim = SweepSim([goal(8.0, 1.0, gain=10), goal(9.0, 3.0, gain=5), goal(9.0, -3.0, gain=4),
                        goal(9.0, 6.0, gain=3)], max_plan_failures=2)
        calls = []

        def planner():
            calls.append(1)
            return bad if len(calls) in (2, 4) else sim.straight()
        sim.fake.replies = [planner]
        sim.run(400)
        self.assertGreaterEqual(len(sim.fake.calls), 4, 'failures 1, 1 separated by successes')

    def test_service_unavailable_counts_as_failure(self):
        sim = SweepSim([goal(9.0, 0.0), goal(9.0, 3.0)], max_plan_failures=2)
        sim.s.out.plan_home = lambda *a, **k: None
        self.ends(sim, '2 consecutive', 10)

    def test_plan_timeout(self):
        pending = th.Req(None, done=False)
        sim = SweepSim([goal(9.0, 0.0)], replies=[pending], plan_timeout_s=1.0,
                       max_plan_failures=1)
        self.ends(sim, '1 consecutive', 10)
        self.assertTrue(sim.notes('no answer'))

    def test_leg_timeout_is_a_failure(self):
        sim = SweepSim([goal(9.0, 0.0)], max_plan_failures=1, leg_timeout_min_s=3.0)
        sim.s.p.return_speed_ff['speed_mps'] = 3.0       # deadline = max(3, 3 x 3 / 3 + 20) -> 23 s
        for _ in range(700):
            if sim.tick(move=False) != Status.RUNNING:
                break
        self.assertIn('1 consecutive', sim.s.ctx.sweep_end_reason)
        self.assertTrue(sim.notes('leg timeout'))

    def test_drift_shift_ends_it(self):
        sim = SweepSim([goal(10.0, 0.0), goal(10.0, 3.0)])
        sim.tick(10)
        self.assertTrue(sim.s.ctx.sweeping)
        sim.s.c.drift_shift = lambda: (0.4, 0.1)
        self.ends(sim, 'drift shift', 5)

    def test_stale_tracker_ends_it(self):
        sim = SweepSim([goal(10.0, 0.0), goal(10.0, 3.0)], stale_s=3.0)
        sim.tick(10)
        sim.pub = False                                   # the tracker goes silent
        self.ends(sim, 'stale', 10)

    def test_no_tracker_at_all_skips_the_sweep(self):
        sim = SweepSim([goal(10.0, 0.0)])
        sim.pub = False
        sim.s.c.cam_status = sim.s.c.cam_status_t = None
        sim.s.c.cam_goals = sim.s.c.cam_goals_t = None
        self.assertEqual(sim.tick(), Status.SUCCESS)
        self.assertTrue(sim.notes('skipped'))
        self.assertFalse(sim.s.ctx.sweeping)

    def test_other_return_reasons_do_not_sweep(self):
        for why in ('mission clock reserve', 'FUEL map frozen', 'FUEL lost again (restarts used: 1)'):
            sim = SweepSim([goal(9.0, 0.0)])
            sim.s.ctx.return_reason = why
            self.assertEqual(sim.tick(), Status.SUCCESS)
            self.assertEqual(sim.fake.calls, [])
            self.assertFalse(sim.s.ctx.sweeping)

    def test_needs_the_return_planner(self):
        sim = SweepSim([goal(9.0, 0.0)])
        sim.s.p.return_planner['enabled'] = False
        self.assertEqual(sim.tick(), Status.SUCCESS)
        self.assertIn('return_planner', sim.s.ctx.sweep_end_reason)

    def test_wrong_frame_and_garbage_are_ignored(self):
        sim = SweepSim([goal(9.0, 0.0)])
        c = sim.s.c
        n = c.cam_bad
        c.on_cam_status(1.0, json.dumps({'frame': 'map', 'framed_pct': 99.0}), FR)
        c.on_cam_goals(1.0, 'not json', FR)
        c.on_cam_goals(1.0, json.dumps({'frame': FR, 'goals': [{'x': 1}, {'x': 1, 'y': 2,
                       'yaw': float('nan'), 'gain': 1}]}), FR)
        self.assertEqual(c.cam_bad, n + 2)
        self.assertEqual(c.cam_goals, [], 'malformed / non-finite goals dropped')
        self.assertLess(c.cam_framed_pct(), 99.0)


class TestDisabledIsUnchanged(unittest.TestCase):
    def test_disabled_is_a_silent_instant_success(self):
        sim = SweepSim([goal(9.0, 0.0)], enabled=False)
        ph = sim.s.ctx.phase
        self.assertEqual(sim.tick(), Status.SUCCESS)
        self.assertEqual(sim.s.ctx.phase, ph)
        self.assertEqual(sim.cmds[len(sim.cmds):], [])
        self.assertEqual(sim.fake.calls, [])
        self.assertEqual(sim.notes('CAMERA'), [])
        self.assertFalse(sim.s.ctx.sweeping)

    def test_default_params_are_disabled(self):
        from nidar_mission_bt import params
        import test_active as ta
        p = params.load(ta.get)
        self.assertFalse(p.camera_search['enabled'])

    def _return_trace(self, enabled, tree=True):
        s = tp.return_sim([], door=(2.0, 0.0))
        s.ctx.crumbs = logic.Breadcrumbs(s.p.crumb_spacing, s.p.crumb_loop_radius)
        th.lay(s.ctx.crumbs, th.line((2.5, 0.0), (8.0, 0.0)))
        s.p.camera_search['enabled'] = enabled
        s.p.return_planner['enabled'] = True
        s.out.plan_home = th.FakePlanner(lambda: th.Req(th.line((8.0, 0.0), (2.6, 0.0), 0.5)))
        if not tree:                     # the tree without the CameraSweep leaf = the old tree
            seq = s.tree.root.children[1]
            seq.children = [ch for ch in seq.children if ch.name != 'CameraSweep']
        s.c.armed_since = s.t - 300.0
        s.c.on_state(s.t, True, 'OFFBOARD')
        s.c.exploration_completed = True
        pos = [8.0, 0.0]
        trace = []
        for _ in range(900):
            s.t += s.ctx.dt
            s.c.now = s.t
            s.c.on_odom(s.t)
            s.c.on_pose(s.t, pos[0], pos[1], 1.2, 0.0)
            s.c.speed = 0.3
            n0 = len(s.out.cmds)
            s.tree.tick()
            if len(s.out.cmds) > n0:
                c = s.out.cmds[-1][1]
                trace.append((s.ctx.phase, tuple(sorted(c.items()))))
                pos[0] += max(-0.03, min(0.03, 1.2 * (c['x'] - pos[0]) * s.ctx.dt))
                pos[1] += max(-0.03, min(0.03, 1.2 * (c['y'] - pos[1]) * s.ctx.dt))
        return trace, s.ctx.phase_events, [n for _, n in s.ctx.notes if 'CAMERA' in n]

    def test_tree_with_the_leaf_disabled_equals_the_tree_without_it(self):
        a, pa, na = self._return_trace(False, tree=True)
        b, pb, nb = self._return_trace(False, tree=False)
        self.assertTrue(a, 'the return flew')
        self.assertEqual(a, b)
        self.assertEqual(pa, pb)
        self.assertEqual(na, [])


class TestInTheTree(unittest.TestCase):
    def test_sweep_sits_between_the_handover_and_the_return(self):
        from nidar_mission_bt.tree import build
        s = tp.return_sim([], door=(2.0, 0.0))
        names = [ch.name for ch in s.tree.root.children[1].children]
        self.assertEqual(names, ['ReturnRequired', 'StopFuelAndWaitHandover', 'CameraSweep',
                                 'FollowBreadcrumbs', 'AlignOverPad', 'LandAndConfirm'])
        del build

    def test_enabled_sweep_then_return_through_the_tree(self):
        sim = SweepSim([goal(8.0, 1.0)], start=(6.0, 0.0))
        s = sim.s
        s.c.on_state(s.t, True, 'OFFBOARD')
        s.ctx.return_reason = None
        s.c.exploration_completed = True
        s.ctx.exploring = True
        s.ctx.phase = 'EXPLORATION'
        seen = []
        for _ in range(4000):
            s.t += s.ctx.dt
            s.c.now = s.t
            s.c.on_odom(s.t)
            s.c.on_pose(s.t, sim.pos[0], sim.pos[1], 1.2, sim.yaw)
            s.c.speed = 0.3
            if s.t - sim.last_pub >= 1.0:
                sim.publish()
            if s.t - getattr(sim, 'cov_t', -9.0) >= 2.0:
                sim.cov_t, sim.cov_age = s.t, getattr(sim, 'cov_age', 100.0) + 2.0
                data = [0.0] * 11
                data[7], data[10] = 90.0, sim.cov_age
                s.c.on_coverage(s.t, data)
            n0 = len(sim.cmds)
            s.tree.tick()
            seen.append(s.ctx.sweeping)
            if len(sim.cmds) > n0:
                c = sim.cmds[-1][1]
                sim.pos[0] += max(-0.03, min(0.03, 1.2 * (c['x'] - sim.pos[0]) * s.ctx.dt))
                sim.pos[1] += max(-0.03, min(0.03, 1.2 * (c['y'] - sim.pos[1]) * s.ctx.dt))
                sim.yaw = c['yaw'] if abs(c['yaw'] - sim.yaw) < 0.02 else \
                    sim.yaw + math.copysign(0.02, c['yaw'] - sim.yaw)
        self.assertEqual(s.ctx.return_reason, 'FUEL completed')
        self.assertTrue(any(seen) and not seen[-1])
        self.assertEqual(s.ctx.sweep_goals, 1)
        self.assertIn(s.ctx.phase, ('RETURN', 'DESCEND', 'LAND'))


if __name__ == '__main__':
    unittest.main()
