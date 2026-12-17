#!/usr/bin/env python3
"""ROS-free tests for nidar_mission_bt (BT implementation doc §10).

    PYTHONPATH=catkin_ws/src/nidar_mission_bt/src python3 -m unittest discover \
        -s catkin_ws/src/nidar_mission_bt/test
"""
import math
import os
import sys
import time
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))

from nidar_mission_bt import logic, params                                  # noqa: E402
from nidar_mission_bt.behaviours import MissionContext                      # noqa: E402
from nidar_mission_bt.cache import StateCache                               # noqa: E402
from nidar_mission_bt.tree import build                                     # noqa: E402

CFG = {
    '/nidar/arena/active': 'arina_nidar',
    '/nidar/arenas/arina_nidar/entry/line': -7.5,
    '/nidar/arenas/arina_nidar/entry/center/x': 0.0,
    '/nidar/arenas/arina_nidar/entry/center': {'x': 0.0, 'y': -7.5},
    '/nidar/launch_pad/center/x': 0.0,
    '/nidar/launch_pad/center/y': -9.5,
    '/nidar/mission/clock_limit_s': 1800.0,
    '/nidar/mission/clock_return_margin_s': 300.0,
}


def get(key, default):
    return CFG.get(key, default)


class Sim(object):
    """Drives the tree with scripted inputs at 10 Hz."""

    def __init__(self):
        self.p = params.load(get)
        self.c = StateCache(self.p)
        self.ctx = MissionContext(self.p, self.c)
        self.tree = build(self.ctx)
        tick = self.tree.tick
        self.tree.tick = lambda: (self.feed_range(), tick())[1]
        self.t = 0.0
        self.phases = []

    range_feed = True

    def feed_range(self):
        """The sim rangefinder: 20 Hz with 1 cm noise, so never exactly constant; the real driver
        drops readings under 0.10 m, modelled as nothing below 0.5 m of height."""
        z = (self.c.pose[2] if self.c.pose is not None else 0.0) - (self.ctx.pad_z or 0.0)
        if self.range_feed and z > 0.5 and self.c.range_t != self.c.now:
            self._rn = getattr(self, '_rn', 0) + 1
            self.c.on_range(self.c.now, z + 0.1 + 0.001 * (self._rn % 7))

    def step(self, n=1, **kw):
        for _ in range(n):
            self.t += 0.1
            self.c.now = self.t
            self.c.on_odom(self.t)
            if 'pose' in kw:
                x, y, z = kw['pose']
                self.c.on_pose(self.t, x, y, z, 0.0)
            self.tree.tick()
            self.phases += [ph for _, ph in self.ctx.phase_events]
            del self.ctx.phase_events[:]

    def fly(self, target, speed=0.5, z=None):
        x0, y0, z0 = self.c.pose
        tx, ty = target
        d = math.hypot(tx - x0, ty - y0)
        n = max(1, int(d / (speed * 0.1)))
        for i in range(1, n + 1):
            f = i / n
            self.step(pose=(x0 + f * (tx - x0), y0 + f * (ty - y0), z if z is not None else z0))

    def nominal_until_exploring(self):
        self.step(3, pose=(0.0, 0.0, 0.0))
        self.c.on_state(self.t, True, 'OFFBOARD')
        for k in range(15):
            self.step(pose=(0.0, 0.0, 0.1 * (k + 1)))
        self.step(5, pose=(0.0, 0.0, 1.5))
        self.fly((3.2, 0.0), z=1.5)                 # door line at x=2.0, +1.0 confirm depth
        self.c.on_fuel_trigger(self.t)
        self.step(2, pose=(3.2, 0.0, 1.5))
        for p in [(4, 1), (5, 2), (6, 3), (5, 4), (4, 4)]:
            self.fly(p, z=1.5)


class TestLogic(unittest.TestCase):
    def test_command_owner(self):
        self.assertEqual(logic.command_owner('EXPLORATION'), 'planner')
        for ph in (None, 'IDLE', 'TAKEOFF', 'ENTRY_SEARCH', 'ENTRY_CONFIRMATION', 'RETURN',
                   'DESCEND', 'LAND'):
            self.assertEqual(logic.command_owner(ph), 'mission', ph)

    def test_breadcrumbs_spacing_and_loop_closure(self):
        b = logic.Breadcrumbs(0.5, 0.3)
        for x in [0.0, 0.2, 0.6, 1.2, 1.8]:
            b.record(x, 0.0)
        self.assertEqual(len(b.crumbs), 4)          # 0.2 is inside the spacing
        b.record(1.2, 0.5)
        b.record(0.6, 0.1)                          # closes a loop near (0.6, 0)
        self.assertEqual(b.crumbs[-1], (0.6, 0.1))
        self.assertNotIn((1.2, 0.0), b.crumbs)
        wps = b.home_waypoints(2.0, 0.0)
        self.assertEqual(wps[-4:], [(2.5, 0.0), (2.0, 0.0), (1.0, 0.0), (0.0, 0.0)])

    def test_plateau_needs_full_window(self):
        m = logic.PlateauMonitor(45.0, 0.5, 97.0)
        fired = [m.update(t, [0, 0, 0, 100.0, 0, 0, 0, 98.0]) for t in range(0, 44, 2)]
        self.assertFalse(any(fired))
        self.assertTrue(m.update(46.0, [0, 0, 0, 100.1, 0, 0, 0, 98.0]))
        m.reset()
        self.assertFalse(m.update(0.0, [0, 0, 0, 0, 0, 0, 0, 50.0]))

    def test_params_door(self):
        p = params.load(get)
        self.assertAlmostEqual(p.entry_line_camera_x, 2.0)
        self.assertEqual(p.door_wp_camera, (2.0, -0.0))


class TestTree(unittest.TestCase):
    def test_nominal_mission_phase_sequence(self):
        s = Sim()
        s.nominal_until_exploring()
        self.assertEqual(s.ctx.phase, 'EXPLORATION')
        s.c.on_completed(s.t, True)
        s.step()
        self.assertEqual(s.ctx.phase, 'RETURN')
        self.assertEqual(s.ctx.return_reason, 'FUEL completed')
        for wp in s.ctx.crumbs.home_waypoints(*s.p.door_wp_camera):
            s.fly(wp, z=1.5)
        s.step(int((s.p.descend_settle_s + 1.0) / 0.1), pose=tuple(s.c.pose[:3]))   # stopped first
        self.assertEqual(s.ctx.phase, 'LAND')
        s.c.on_extended_state(s.t, 1)
        s.c.on_state(s.t, False, 'AUTO.LAND')
        s.step()
        self.assertEqual(s.phases, ['TAKEOFF', 'ENTRY_SEARCH', 'ENTRY_CONFIRMATION',
                                    'EXPLORATION', 'RETURN', 'DESCEND', 'LAND'])

    def test_shadow_never_commands_twice(self):
        s = Sim()
        s.nominal_until_exploring()
        s.step(50, pose=(4.0, 4.0, 1.5))
        self.assertLessEqual(s.ctx.out.would.count('fuel_trigger'), 1)

    def test_abort_preempts_exploration(self):
        s = Sim()
        s.nominal_until_exploring()
        s.c.on_abort(s.t, True)
        s.step()
        self.assertEqual(s.ctx.phase, 'LAND')
        self.assertEqual(s.ctx.safety_reason, 'operator abort')
        self.assertIn('stop_exploration', s.ctx.out.would)

    def test_clock_reserve_waits_for_handover(self):
        s = Sim()
        s.nominal_until_exploring()
        s.c.armed_since = s.t - (s.p.clock_limit_s - s.p.clock_return_margin_s) - 1
        s.step()
        self.assertEqual(s.ctx.return_reason, 'mission clock reserve')
        self.assertEqual(s.ctx.phase, 'EXPLORATION')          # waiting for FUEL to stop
        self.assertIn('stop_exploration', s.ctx.out.would)
        s.c.on_completed(s.t, True)
        s.step()
        self.assertEqual(s.ctx.phase, 'RETURN')

    def test_handover_timeout_returns_anyway(self):
        s = Sim()
        s.nominal_until_exploring()
        s.c.armed_since = s.t - (s.p.clock_limit_s - s.p.clock_return_margin_s) - 1
        s.step(int(s.p.plateau_stop_timeout_s * 10) + 2)
        self.assertEqual(s.ctx.phase, 'RETURN')

    def test_stale_odometry_is_localisation_lost(self):
        s = Sim()
        s.nominal_until_exploring()
        last = s.t
        for _ in range(40):                       # 4 s without odometry, airborne
            s.t += 0.1
            s.c.now = s.t
            s.tree.tick()
        self.assertTrue(s.c.now - last > s.p.odom_timeout_s + s.p.localisation_recover_s)
        self.assertIn('localisation lost', s.ctx.safety_reason)
        self.assertEqual(s.ctx.phase, 'LAND')

    def test_not_on_pad_never_progresses(self):
        s = Sim()
        s.step(30, pose=(3.0, 0.0, 1.5))          # started airborne, away from the pad
        self.assertEqual(s.phases, ['TAKEOFF'])

    def test_tick_cost(self):
        s = Sim()
        s.nominal_until_exploring()
        t0 = time.perf_counter()
        for _ in range(1000):
            s.tree.tick()
        per_ms = (time.perf_counter() - t0)
        self.assertLess(per_ms, 1.0, 'mean tick %.3f ms' % per_ms)   # 1000 ticks < 1 s


if __name__ == '__main__':
    unittest.main()
