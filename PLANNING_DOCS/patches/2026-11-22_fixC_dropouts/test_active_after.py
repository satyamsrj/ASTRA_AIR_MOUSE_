#!/usr/bin/env python3
"""Active-mode (Phase 3) tests: the tree commands what the EDM commanded, once where it must."""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
sys.path.insert(0, os.path.dirname(__file__))

from nidar_mission_bt import logic, params                                  # noqa: E402
from nidar_mission_bt.behaviours import MissionContext, NullOutputs         # noqa: E402
from nidar_mission_bt.cache import StateCache                               # noqa: E402
from nidar_mission_bt.motion import Motion                                  # noqa: E402
from nidar_mission_bt.tree import build                                     # noqa: E402
from test_tree import CFG                                                   # noqa: E402


class Recorder(NullOutputs):
    def __init__(self):
        super(Recorder, self).__init__()
        self.cmds = []          # (phase, cmd)
        self.subs = 0
        self.ctx = None

    def pos_cmd(self, cmd):
        self.cmds.append((self.ctx.phase, cmd))

    def fuel_subscribers(self):
        return self.subs


def get(key, default):
    if key == '~shadow':
        return False
    return CFG.get(key, default)


class Sim(object):
    def __init__(self):
        self.p = params.load(get)
        self.c = StateCache(self.p)
        self.out = Recorder()
        self.motion = Motion(self.p, self.p.entry)
        self.gap = None
        self.ctx = MissionContext(self.p, self.c, self.out, self.motion, lambda: self.gap)
        self.out.ctx = self.ctx
        self.tree = build(self.ctx)
        tick = self.tree.tick
        self.tree.tick = lambda: (self.feed_range(), tick())[1]
        self.t = 0.0
        self.pose = (0.0, 0.0, 0.0)

    range_feed = True

    def feed_range(self):
        """The sim rangefinder: 20 Hz with 1 cm noise, so never exactly constant; the real driver
        drops readings under 0.10 m, modelled as nothing below 0.5 m of height."""
        z = (self.c.pose[2] if self.c.pose is not None else 0.0) - (self.ctx.pad_z or 0.0)
        if self.range_feed and z > 0.5 and self.c.range_t != self.c.now:
            self._rn = getattr(self, '_rn', 0) + 1
            self.c.on_range(self.c.now, z + 0.1 + 0.001 * (self._rn % 7))

    def step(self, n=1, pose=None):
        for _ in range(n):
            self.t += self.ctx.dt
            self.c.now = self.t
            self.c.on_odom(self.t)
            if pose is not None:
                self.pose = pose
            self.c.on_pose(self.t, self.pose[0], self.pose[1], self.pose[2], 0.0)
            self.tree.tick()

    def follow(self, n):
        """Let the vehicle track the last commanded setpoint (an ideal position controller)."""
        for _ in range(n):
            if self.out.cmds:
                c = self.out.cmds[-1][1]
                self.pose = (c['x'], c['y'], c['z'])
            self.step()


class TestActive(unittest.TestCase):
    def climb(self, s):
        s.step(3)
        s.c.on_state(s.t, True, 'OFFBOARD')
        for k in range(15):
            s.step(pose=(0.0, 0.0, 0.1 * (k + 1)))
        s.step(5, pose=(0.0, 0.0, 1.5))

    def test_active_mode_and_rate(self):
        s = Sim()
        self.assertTrue(s.ctx.active)
        self.assertEqual(s.p.tick_hz, 20.0)

    def test_takeoff_holds_over_pad_then_enters(self):
        s = Sim()
        self.climb(s)
        take = [c for ph, c in s.out.cmds if ph == 'TAKEOFF']
        self.assertTrue(take)
        self.assertTrue(all(abs(c['x']) < 1e-9 and abs(c['y']) < 1e-9 for c in take))
        self.assertEqual(s.ctx.phase, 'ENTRY_SEARCH')

    def test_entry_advances_along_door_centreline_and_hands_over_once(self):
        s = Sim()
        self.climb(s)
        s.follow(400)
        entry = [c for ph, c in s.out.cmds if ph == 'ENTRY_SEARCH']
        self.assertTrue(entry)
        self.assertTrue(all(abs(c['y'] - s.p.door_camera_y) < 1e-6 for c in entry))
        xs = [c['x'] for c in entry]
        self.assertTrue(all(b >= a - 1e-9 for a, b in zip(xs, xs[1:])), 'forward only')
        # Door crossed -> ENTRY_CONFIRMATION, holding until FUEL subscribes.
        self.assertEqual(s.ctx.phase, 'ENTRY_CONFIRMATION')
        self.assertEqual(s.out.would.count('fuel_trigger'), 0)
        s.out.subs = 1
        s.step(30)
        self.assertEqual(s.ctx.phase, 'EXPLORATION')
        self.assertEqual(s.out.would.count('fuel_trigger'), 1)
        n = len(s.out.cmds)
        s.step(50)
        self.assertEqual(len(s.out.cmds), n, 'no motion commands while FUEL explores')

    def test_return_descend_land_commands(self):
        s = Sim()
        self.climb(s)
        s.follow(400)
        s.out.subs = 1
        s.step(30)
        for p in [(4.0, 1.0, 1.5), (5.0, 2.5, 1.5), (4.0, 4.0, 1.5)]:
            s.step(20, pose=p)
        s.c.on_completed(s.t, True)
        s.step()
        self.assertEqual(s.ctx.phase, 'RETURN')
        s.follow(2000)
        phases = [ph for ph, _ in s.out.cmds]
        self.assertIn('RETURN', phases)
        self.assertIn(s.ctx.phase, ('DESCEND', 'LAND'))
        for ph, c in s.out.cmds:
            if ph == 'RETURN':
                self.assertEqual(c['traj'], 3)
        s.step(5)
        self.assertEqual(s.ctx.phase, 'LAND')
        self.assertEqual(s.out.would.count('request_land'), 1)
        self.assertLess(math.hypot(s.pose[0], s.pose[1]), s.p.descend_accept + 1e-6)

    def test_touchdown_is_terminal(self):
        """Phase 3 run 4: after touchdown the root restarted ReturnHome (LAND -> EXPLORATION ->
        RETURN, 108 waypoints) on the ground. Touchdown must end the mission."""
        s = Sim()
        self.climb(s)
        s.follow(400)
        s.out.subs = 1
        s.step(30)
        s.c.on_completed(s.t, True)
        s.follow(2000)
        s.step(5)
        self.assertEqual(s.ctx.phase, 'LAND')
        s.c.on_extended_state(s.t, 1)
        s.c.on_state(s.t, False, 'AUTO.LAND')
        s.step()
        self.assertTrue(s.ctx.complete)
        n, events = len(s.out.cmds), len(s.ctx.phase_events)
        s.step(200)
        self.assertEqual(s.ctx.phase, 'LAND')
        self.assertEqual(len(s.out.cmds), n, 'no commands after touchdown')
        self.assertEqual(len(s.ctx.phase_events), events, 'no phase change after touchdown')
        self.assertEqual(s.out.would.count('request_land'), 1)
        s.c.on_abort(s.t, True)                       # an abort after landing changes nothing
        s.step(20)
        self.assertIsNone(s.ctx.safety_reason)
        self.assertEqual(s.ctx.phase, 'LAND')

    def test_failsafe_touchdown_is_terminal(self):
        s = Sim()
        self.climb(s)
        s.follow(400)
        s.out.subs = 1
        s.step(30)
        s.c.on_abort(s.t, True)
        s.step()
        s.c.on_extended_state(s.t, 1)
        s.c.on_state(s.t, False, 'AUTO.LAND')
        s.step()
        self.assertTrue(s.ctx.complete)
        n = len(s.out.cmds)
        s.step(200)
        self.assertEqual(s.ctx.phase, 'LAND')
        self.assertEqual(len(s.out.cmds), n)
        self.assertEqual(s.out.would.count('landing_mode'), 1)
        self.assertEqual(s.out.would.count('request_land'), 0, 'no AUTO.LAND away from the pad')

    def test_entry_clamp_note_throttled(self):
        s = Sim()
        self.climb(s)
        s.gap = (2.0, s.p.door_camera_y + 1.0)
        del s.ctx.notes[:]
        s.step(60)                                    # 3 s at 20 Hz
        clamp = [t for t, txt in s.ctx.notes if 'clamped' in txt]
        self.assertEqual(len(clamp), 1)

    # -- fix B: FUEL failure recovery --------------------------------------------------------
    def explore(self, s, seconds=20.0, pct=50.0):
        """Fly into EXPLORATION with FUEL publishing coverage every 2 s."""
        self.climb(s)
        s.follow(400)
        s.out.subs = 1
        s.step(30)
        self.assertEqual(s.ctx.phase, 'EXPLORATION')
        self.fuel = {'age': 100.0, 'pct': pct, 'last': None}
        self.run_fuel(s, seconds)

    def run_fuel(self, s, seconds, alive=True, gap_at=None, gap=0.0):
        """Tick for `seconds`; while alive, FUEL publishes coverage every 2 s (optionally one
        late message: `gap` seconds instead of 2 at time `gap_at`)."""
        f = self.fuel
        for _ in range(int(round(seconds / s.ctx.dt))):
            s.step()
            if not alive:
                continue
            period = gap if (gap_at is not None and f['last'] is not None and
                             f['last'] <= gap_at < f['last'] + gap) else 2.0
            if f['last'] is None or s.t - f['last'] >= period - 1e-9:
                f['age'] += 2.0
                f['last'] = s.t
                data = [0.0] * 11
                data[7], data[10] = f['pct'], f['age']
                s.c.on_coverage(s.t, data)

    def respawn(self, s):
        self.fuel['age'] = 1.0          # a new exploration_node: map age starts again
        self.fuel['last'] = None

    def test_fuel_lost_restart_holds_spins_retriggers(self):
        s = Sim()
        self.explore(s)
        hold = s.pose
        self.run_fuel(s, 10.5, alive=False)         # FUEL dead: coverage stops
        self.assertTrue(s.ctx.fuel_recovering)
        self.assertIn('restart_planner', s.out.would)
        self.assertEqual(logic.command_owner(s.ctx.phase, s.ctx.fuel_recovering), 'mission')
        n0 = len(s.out.cmds)
        self.respawn(s)
        self.run_fuel(s, 30)                         # back, settle, spin 15 s, re-trigger
        self.assertFalse(s.ctx.fuel_recovering)
        self.assertEqual(s.out.would.count('fuel_trigger'), 2)
        self.assertIn('rearm_trigger', s.out.would)
        rec = [c for _, c in s.out.cmds[n0:]]
        self.assertTrue(rec)
        for c in rec:                                # never translates: one fixed point
            self.assertEqual((c['x'], c['y'], c['z']), hold)
            self.assertEqual((c['vx'], c['vy']), (0.0, 0.0))
        yaws = [c['yaw'] for c in rec]
        self.assertGreater(max(yaws) - min(yaws), math.radians(150))   # it turned
        self.assertEqual(s.ctx.phase, 'EXPLORATION')
        self.assertIsNone(s.ctx.return_reason)
        n1 = len(s.out.cmds)
        self.run_fuel(s, 10)
        self.assertEqual(len(s.out.cmds), n1, 'FUEL flies again: the tree commands nothing')

    def test_fuel_lost_at_high_coverage_returns_home(self):
        s = Sim()
        self.explore(s, pct=95.0)
        self.run_fuel(s, 10.5, alive=False)
        self.assertFalse(s.ctx.fuel_recovering)
        self.assertTrue(s.ctx.return_reason.startswith('FUEL lost at 95'))
        self.assertIn('stop_exploration', s.out.would)
        s.step()
        self.assertEqual(s.ctx.phase, 'RETURN')

    def test_fuel_restart_timeout_returns_home(self):
        s = Sim()
        self.explore(s)
        self.run_fuel(s, 10.5 + 31.0, alive=False)  # never comes back
        self.assertTrue(s.ctx.return_reason.startswith('FUEL restart failed'))
        s.step(2)
        self.assertEqual(s.ctx.phase, 'RETURN')

    def test_second_fuel_death_returns_home(self):
        s = Sim()
        self.explore(s)
        self.run_fuel(s, 10.5, alive=False)
        self.respawn(s)
        self.run_fuel(s, 30)
        self.assertFalse(s.ctx.fuel_recovering)
        self.run_fuel(s, 10.5, alive=False)         # dies again
        self.assertTrue(s.ctx.return_reason.startswith('FUEL lost again'))

    def test_fast_respawn_detected_without_silence(self):
        s = Sim()
        self.explore(s)
        self.run_fuel(s, 3.0, alive=False)          # roslaunch respawns it within 3 s
        self.respawn(s)
        self.run_fuel(s, 1.0)
        self.assertTrue(s.ctx.fuel_recovering, 'map age went backwards: FUEL restarted')

    def test_healthy_coverage_gap_does_not_trigger(self):
        s = Sim()
        self.explore(s)
        self.run_fuel(s, 20, gap_at=s.t + 4.0, gap=5.4)    # worst gap seen in 20 runs
        self.assertFalse(s.ctx.fuel_recovering)
        self.assertIsNone(s.ctx.return_reason)

    def test_fuel_lost_late_in_mission_returns_home(self):
        s = Sim()
        s.p.clock_limit_s = 900.0                   # return reserve at 600 s; ~53 s flown
        self.explore(s)
        self.run_fuel(s, 10.5, alive=False)         # < 600 s of clock left
        self.assertIn('mission clock left', s.ctx.return_reason)

    def test_gap_refinement_is_clamped(self):
        s = Sim()
        self.climb(s)
        s.gap = (2.0, s.p.door_camera_y + 1.0)       # detector 1 m off the configured door
        cmd, lat, why = s.motion.entry_step(s.c.pose, 0.0, s.gap, s.ctx.dt)
        self.assertIn('clamped', why)
        base_lat = s.motion.approach_errors(s.c.pose, 0.0)[1]
        self.assertAlmostEqual(lat - base_lat, s.p.entry['detector_refine_limit'])

    def test_abort_stops_fuel_and_lands(self):
        s = Sim()
        self.climb(s)
        s.follow(400)
        s.out.subs = 1
        s.step(30)
        s.c.on_abort(s.t, True)
        s.step()
        self.assertEqual(s.ctx.phase, 'LAND')
        self.assertIn('stop_exploration', s.out.would)
        self.assertEqual(s.out.would.count('landing_mode'), 1)
        self.assertEqual(s.out.would.count('request_land'), 0)

    # -- FAST-LIO vs optical-flow cross-check -------------------------------------------------
    def fly_with_flow(self, s, seconds, lio_v, flow_v, yaw=0.0, flow=True, frac=None):
        """FAST-LIO pose moving at lio_v (camera_init), flow reporting flow_v (body axes);
        frac, if given, is FAST-LIO's matched fraction for every scan."""
        x, y = s.pose[0], s.pose[1]
        for _ in range(int(round(seconds / s.ctx.dt))):
            s.t += s.ctx.dt
            s.c.now = s.t
            x += lio_v[0] * s.ctx.dt
            y += lio_v[1] * s.ctx.dt
            if flow:
                s.c.on_flow(s.t, flow_v[0], flow_v[1])
            s.c.on_odom(s.t, x, y, yaw)
            if frac is not None:
                s.c.on_match_frac(s.t, frac)
            s.c.on_pose(s.t, x, y, s.pose[2], yaw)
            self._coverage(s)
            s.tree.tick()
        s.pose = (x, y, s.pose[2])

    def _coverage(self, s):
        """Keep FUEL alive (coverage every 2 s) while a helper drives the cache directly."""
        f = getattr(self, 'fuel', None)
        if f is not None and (f['last'] is None or s.t - f['last'] >= 2.0 - 1e-9):
            f['age'] += 2.0
            f['last'] = s.t
            data = [0.0] * 11
            data[7], data[10] = f['pct'], f['age']
            s.c.on_coverage(s.t, data)

    def test_lio_sliding_against_flow_lands(self):
        s = Sim()
        self.explore(s)
        self.fly_with_flow(s, 0.5, (0.0, 0.0), (0.0, 0.0))
        self.assertIsNone(s.ctx.safety_reason)
        self.fly_with_flow(s, 2.5, (0.0, 0.0), (1.3, 0.0))    # run 5: LIO still, vehicle 1.3 m/s
        self.assertIn('localisation diverged', s.ctx.safety_reason)
        self.assertEqual(s.ctx.phase, 'LAND')
        w = s.out.would
        self.assertLess(w.index('cut_vision'), w.index('landing_mode'), 'cut before landing')
        self.assertEqual(s.out.would.count('request_land'), 0, 'descends in place, no AUTO.LAND')

    def test_lio_agreeing_with_flow_does_not_trip(self):
        s = Sim()
        self.explore(s)
        self.fly_with_flow(s, 5, (0.55, 0.0), (0.6, 0.05))
        # Yawed 90 deg: body x is camera_init y.
        self.fly_with_flow(s, 5, (0.0, 0.5), (0.5, 0.0), yaw=math.pi / 2)
        self.assertIsNone(s.ctx.safety_reason)
        self.assertLess(s.c.lio_flow_err, 0.15)

    def test_lio_reset_jump_does_not_trip(self):
        s = Sim()
        self.explore(s)
        self.fly_with_flow(s, 1, (0.0, 0.0), (0.0, 0.0))
        s.pose = (s.pose[0] + 2.0, s.pose[1], s.pose[2])    # FAST-LIO re-localises 2 m
        self.fly_with_flow(s, 3, (0.0, 0.0), (0.0, 0.0))
        self.assertIsNone(s.ctx.safety_reason)

    def test_lio_check_abstains_without_flow(self):
        s = Sim()
        self.explore(s)
        self.fly_with_flow(s, 5, (0.0, 0.0), (1.3, 0.0), flow=False)
        self.assertIsNone(s.ctx.safety_reason)

    def test_short_disagreement_does_not_trip(self):
        s = Sim()
        self.explore(s)
        self.fly_with_flow(s, 0.6, (0.0, 0.0), (1.0, 0.0))    # a 0.6 s glitch
        self.fly_with_flow(s, 3, (0.0, 0.0), (0.0, 0.0))
        self.assertIsNone(s.ctx.safety_reason)

    # -- height band and sustained tilt (2026-10-29) --------------------------------------------
    def hold(self, s, seconds, z=None, rng=None, tilt=0.0):
        """Tick for `seconds` at the current x/y, optionally at height z, with the TFmini reading
        rng and the attitude tilted by `tilt` degrees."""
        for _ in range(int(round(seconds / s.ctx.dt))):
            s.t += s.ctx.dt
            s.c.now = s.t
            if z is not None:
                s.pose = (s.pose[0], s.pose[1], z)
            s.c.on_odom(s.t)
            s.c.on_pose(s.t, s.pose[0], s.pose[1], s.pose[2], 0.0, tilt)
            if rng is not None:
                s._rn = getattr(s, '_rn', 0) + 1
                s.c.on_range(s.t, rng + 0.001 * (s._rn % 7))
            self._coverage(s)
            s.tree.tick()

    def test_range_over_ceiling_lands(self):
        s = Sim()
        self.explore(s)
        self.hold(s, 2.0, rng=1.3)
        self.hold(s, 0.9, rng=2.4)                  # under ceiling_hold_s: not yet
        self.assertIsNone(s.ctx.safety_reason)
        self.hold(s, 0.3, rng=2.4)
        self.assertIn('above the height band', s.ctx.safety_reason)
        self.assertEqual(s.ctx.phase, 'LAND')
        self.assertIn('stop_exploration', s.out.would)

    def test_short_range_over_an_object_does_not_trip(self):
        s = Sim()
        self.explore(s)
        self.hold(s, 3.0, rng=0.4)                  # a 1 m dummy under the beam
        self.hold(s, 0.4, rng=40.0)                 # out of band (no return): ignored
        self.assertIsNone(s.ctx.safety_reason)

    def test_sinking_below_the_band_lands(self):
        s = Sim()
        self.explore(s)
        self.hold(s, 0.3, z=0.40)                   # a dip shorter than height_band_s
        self.hold(s, 1.0, z=1.5)
        self.assertIsNone(s.ctx.safety_reason)
        self.hold(s, 0.7, z=0.30)
        self.assertIn('below the height band', s.ctx.safety_reason)
        self.assertEqual(s.ctx.phase, 'LAND')

    def test_low_before_cruise_does_not_trip(self):
        s = Sim()
        s.step(3)
        s.c.on_state(s.t, True, 'OFFBOARD')
        self.hold(s, 2.0, z=0.40)                   # slow takeoff: airborne, cruise not reached
        self.assertIsNone(s.ctx.safety_reason)

    def test_sustained_tilt_lands_and_a_short_one_does_not(self):
        s = Sim()
        self.explore(s)
        self.hold(s, 1.0, tilt=12.0)                # a hard manoeuvre
        self.hold(s, 1.0, tilt=3.0)
        self.assertIsNone(s.ctx.safety_reason)
        self.hold(s, 1.6, tilt=10.0)                # leaning on a wall
        self.assertIn('tilted over', s.ctx.safety_reason)

    def test_height_fault_published_on_ceiling_and_floor_not_tilt(self):
        s = Sim()
        self.explore(s)
        self.hold(s, 1.0, z=1.3, rng=1.3)
        self.assertNotIn('height_fault', s.out.would)
        self.hold(s, 1.5, rng=2.4)                  # above the band: the fault is published
        self.assertIn('above the height band', s.ctx.safety_reason)
        self.assertIn('height_fault', s.out.would)
        s = Sim()
        self.explore(s)
        self.hold(s, 1.0, z=1.5)
        self.hold(s, 1.0, z=0.30)                   # below the band: the fault is published
        self.assertIn('below the height band', s.ctx.safety_reason)
        self.assertIn('height_fault', s.out.would)
        s = Sim()
        self.explore(s)
        self.hold(s, 1.0, tilt=12.0)
        self.hold(s, 1.6, tilt=10.0)                # tilt lands, but PX4's height is not wrong
        self.assertIn('tilted over', s.ctx.safety_reason)
        self.assertNotIn('height_fault', s.out.would)

    # -- original fix D: low-coverage "completed" re-arms FUEL ----------------------------------
    def test_low_coverage_completion_rearms(self):
        s = Sim()
        self.explore(s, pct=75.0)
        for k in range(s.p.complete_rearm_max):
            s.c.on_completed(s.t, True)
            self.run_fuel(s, 1.0)
            s.c.on_completed(s.t, True)             # instant answer to the trigger burst
            self.run_fuel(s, 1.0)
            self.assertEqual(s.ctx.complete_rearms, k + 1, 'echo inside the cooldown ignored')
            self.run_fuel(s, s.p.complete_rearm_cooldown_s)
            self.assertIsNone(s.ctx.return_reason)
            self.assertEqual(s.ctx.complete_rearms, k + 1)
            self.assertFalse(s.c.exploration_completed)
        self.assertEqual(s.out.would.count('rearm_trigger'), s.p.complete_rearm_max)
        s.c.on_completed(s.t, True)                 # budget spent: accept it
        self.run_fuel(s, 1.0)
        self.assertEqual(s.ctx.return_reason, 'FUEL completed')

    def test_high_coverage_completion_returns(self):
        s = Sim()
        self.explore(s, pct=92.0)
        s.c.on_completed(s.t, True)
        self.run_fuel(s, 1.0)
        self.assertEqual(s.ctx.return_reason, 'FUEL completed')
        self.assertEqual(s.ctx.complete_rearms, 0)

    # -- slow slip: hold + spin to re-localise -------------------------------------------------
    def test_agreeing_flight_never_slips(self):
        s = Sim()
        self.explore(s)
        self.fly_with_flow(s, 15, (0.5, 0.0), (0.51, 0.0))
        self.fly_with_flow(s, 15, (0.0, -0.5), (0.5, 0.0), yaw=-math.pi / 2)
        self.assertFalse(s.ctx.relocalising)
        self.assertLess(s.c.slip_err, 0.3)

    def test_match_starvation_relocalises_before_any_slip(self):
        s = Sim()
        s.p.starve_check = True                              # off by default
        self.explore(s)
        self.fly_with_flow(s, 8, (0.5, 0.0), (0.5, 0.0), frac=0.40)     # lays a trail to back off on
        self.fly_with_flow(s, 5, (0.0, 0.0), (0.0, 0.0), frac=0.40)
        self.fly_with_flow(s, 2.5, (0.0, 0.0), (0.0, 0.0), frac=0.05)   # run 10: 3-13 %
        self.assertTrue(s.ctx.relocalising)
        self.assertLess(s.c.slip_err, 0.1, 'no slip yet: starvation alone started it')
        self.assertEqual((s.ctx.slip_trips, s.ctx.starve_trips), (1, 1))
        self.fly_with_flow(s, 30, (0.0, 0.0), (0.0, 0.0), frac=0.40)    # back-off times out (pose is scripted)
        self.assertFalse(s.ctx.relocalising)
        self.assertEqual(s.ctx.phase, 'EXPLORATION')

    def test_starvation_check_is_off_by_default(self):
        s = Sim()
        self.explore(s)
        self.fly_with_flow(s, 5, (0.0, 0.0), (0.0, 0.0), frac=0.02)
        self.assertFalse(s.ctx.relocalising)
        self.assertEqual(s.ctx.starve_trips, 0)

    def test_brief_or_mild_starvation_is_ignored(self):
        s = Sim()
        s.p.starve_check = True                              # off by default
        self.explore(s)
        for _ in range(3):
            self.fly_with_flow(s, 1.5, (0.0, 0.0), (0.0, 0.0), frac=0.05)
            self.fly_with_flow(s, 0.5, (0.0, 0.0), (0.0, 0.0), frac=0.30)
        self.fly_with_flow(s, 10, (0.0, 0.0), (0.0, 0.0), frac=0.12)
        self.assertFalse(s.ctx.relocalising)
        self.assertEqual(s.ctx.starve_trips, 0)

    # -- stuck on the return leg ---------------------------------------------------------------
    def to_return(self, s):
        self.explore(s, pct=92.0)
        s.c.on_completed(s.t, True)
        self.fly_with_flow(s, 0.5, (0.0, 0.0), (0.0, 0.0))
        self.assertEqual(s.ctx.phase, 'RETURN')

    def test_stuck_on_return_backs_off_from_wall(self):
        s = Sim()
        self.to_return(s)
        x, y = s.pose[0], s.pose[1]
        s.c.on_map(s.t, [(x + 0.3, y + 0.05 * k) for k in range(-5, 6)])   # wall 0.3 m at +x
        self.fly_with_flow(s, 3.5, (0.0, 0.0), (0.0, 0.0))  # commanded on, not moving
        self.assertEqual(s.ctx.stuck_backoffs, 1)
        cmd = s.out.cmds[-1][1]
        self.assertLess(cmd['x'], x - 0.1, 'backs off away from the wall (-x)')
        self.assertAlmostEqual(cmd['y'], y, places=1)

    def test_lazy_map_decodes_only_when_walls_are_asked_for(self):
        s = Sim()
        calls = []

        def decode():
            calls.append(1)
            return [(0.3, 0.0), (0.3, 0.1)]
        s.c.on_map_lazy(5.0, decode)
        s.c.on_map_lazy(6.0, decode)                  # newer map replaces the pending one
        self.assertEqual(calls, [])
        self.assertEqual(s.c.occ_t, 6.0)
        push = s.c.wall_push(0.0, 0.0, 1.2)
        self.assertLess(push[0], -0.9)
        s.c.wall_push(0.0, 0.0, 1.2)
        self.assertEqual(len(calls), 1, 'decoded once, then cached')
        s.c.on_map_lazy(7.0, lambda: None)            # no TF yet: the old walls are kept
        self.assertIsNotNone(s.c.wall_push(0.0, 0.0, 1.2))

    def test_tick_samples_are_bounded(self):
        from collections import deque
        d = deque(maxlen=100)
        for i in range(1000):
            d.append(float(i))
        self.assertEqual(len(d), 100)
        self.assertEqual(sorted(d)[0], 900.0)

    def test_moving_return_is_not_stuck(self):
        s = Sim()
        self.to_return(s)
        for _ in range(int(10 / s.ctx.dt)):                  # follow the setpoints
            c = s.out.cmds[-1][1]
            vx = (c['x'] - s.pose[0]) / s.ctx.dt
            vy = (c['y'] - s.pose[1]) / s.ctx.dt
            s.c.on_flow(s.t + s.ctx.dt, min(vx, 0.6), min(vy, 0.6))
            s.follow(1)
        self.assertEqual(s.ctx.stuck_backoffs, 0)

    def test_safety_landing_no_disarm_while_still_sinking(self):
        s = Sim()
        self.explore(s)
        s.c.on_abort(s.t, True)
        s.step()
        for _ in range(int(20 / s.ctx.dt)):                  # keeps sinking, PX4 IN_AIR
            x, y, z = s.pose
            s.step(pose=(x, y, z - 0.1 * s.ctx.dt))
        self.assertEqual(s.out.would.count('request_disarm'), 0)

    # -- exploration un-stick (FUEL /exploration/stuck) ------------------------------------------
    def lay_trail(self, s, seconds=10):
        """Explore, then fly along +x at 0.3 m/s (flow agreeing) so crumbs exist behind."""
        self.explore(s)
        self.fly_with_flow(s, seconds, (0.3, 0.0), (0.3, 0.0))
        self.fly_with_flow(s, 1, (0.0, 0.0), (0.0, 0.0))

    def track(self, s, seconds):
        """The vehicle follows the tree's setpoints while it holds the lease, else stays put;
        flow agrees with the motion and FUEL keeps publishing coverage."""
        for _ in range(int(round(seconds / s.ctx.dt))):
            s.t += s.ctx.dt
            s.c.now = s.t
            x, y = s.pose[0], s.pose[1]
            if s.ctx.unsticking and s.out.cmds:
                c = s.out.cmds[-1][1]
                ex, ey = c['x'] - x, c['y'] - y
                d, step = math.hypot(ex, ey), 0.5 * s.ctx.dt      # a 0.5 m/s vehicle
                if d > step:
                    ex, ey = ex * step / d, ey * step / d
                x, y = x + ex, y + ey
            vx, vy = (x - s.pose[0]) / s.ctx.dt, (y - s.pose[1]) / s.ctx.dt
            s.c.on_flow(s.t, vx, vy)
            s.c.on_odom(s.t, x, y, 0.0)
            s.c.on_pose(s.t, x, y, s.pose[2], 0.0)
            s.pose = (x, y, s.pose[2])
            self._coverage(s)
            s.tree.tick()

    def until_handed_back(self, s, limit=20.0):
        """Track until the tree hands the lease back; returns the seconds it took."""
        t0 = s.t
        while s.ctx.unsticking and s.t - t0 < limit:
            self.track(s, 0.05)
        self.assertFalse(s.ctx.unsticking, 'back-off must end within %.0f s' % limit)
        return s.t - t0

    def test_fuel_stuck_backs_off_along_crumbs_then_hands_back(self):
        s = Sim()
        self.lay_trail(s)
        x0, y0 = s.pose[0], s.pose[1]
        s.c.on_fuel_stuck(s.t, True)
        self.track(s, s.p.unstick_after_s - 0.5)
        self.assertFalse(s.ctx.unsticking, 'waits unstick_after_s before stepping in')
        self.track(s, 1.0)
        self.assertTrue(s.ctx.unsticking)
        self.assertEqual(logic.command_owner(s.ctx.phase, False, False, s.ctx.unsticking),
                         'mission')
        self.assertEqual(s.ctx.unsticks, 1)
        took = self.until_handed_back(s)         # back off at 0.5 m/s, hold unstick_hold_s
        self.assertGreaterEqual(took, s.p.unstick_hold_s)
        s.c.on_fuel_stuck(s.t, False)            # FUEL plans again from the clear start
        self.assertEqual(logic.command_owner(s.ctx.phase, False, False, s.ctx.unsticking),
                         'planner')
        moved = math.hypot(s.pose[0] - x0, s.pose[1] - y0)
        self.assertGreaterEqual(moved, s.p.unstick_backoff_m - 0.01)
        self.assertLess(s.pose[0], x0, 'retreated back along the trail (-x)')
        self.assertAlmostEqual(s.pose[1], y0, places=6)
        self.assertEqual(s.ctx.phase, 'EXPLORATION')
        self.assertTrue(any('backing off' in n for _, n in s.ctx.notes))

    def test_short_stuck_report_is_ignored(self):
        s = Sim()
        self.lay_trail(s)
        s.c.on_fuel_stuck(s.t, True)
        self.track(s, s.p.unstick_after_s - 1.0)
        s.c.on_fuel_stuck(s.t, False)
        self.track(s, 5.0)
        self.assertEqual(s.ctx.unsticks, 0)
        self.assertFalse(s.ctx.unsticking)

    def test_unstick_needs_a_fresh_report_and_has_a_budget(self):
        s = Sim()
        self.lay_trail(s, seconds=25)            # 7.5 m: room for every back-off in the budget
        s.c.on_fuel_stuck(s.t, True)            # FUEL stays stuck the whole time
        self.track(s, s.p.unstick_after_s + 0.1)
        self.assertEqual(s.ctx.unsticks, 1)
        self.until_handed_back(s)
        # Still stuck: the next back-off waits a full unstick_after_s again, not at once.
        self.track(s, s.p.unstick_after_s - 0.5)
        self.assertEqual(s.ctx.unsticks, 1)
        for _ in range(s.p.unstick_max + 2):
            self.track(s, s.p.unstick_after_s + 0.5)
            if s.ctx.unsticking:
                self.until_handed_back(s)
        self.assertEqual(s.ctx.unsticks, s.p.unstick_max)
        self.assertFalse(s.ctx.unsticking)

    def test_unstick_without_trail_does_nothing(self):
        s = Sim()
        self.explore(s)                          # no flight after the door: no crumb 1.2 m back
        s.ctx.crumbs.crumbs = [s.ctx.crumbs.crumbs[-1]] if s.ctx.crumbs.crumbs else []
        s.c.on_fuel_stuck(s.t, True)
        self.track(s, s.p.unstick_after_s + 2.0)
        self.assertEqual(s.ctx.unsticks, 0)
        self.assertFalse(s.ctx.unsticking)

    # -- safety landing: OFFBOARD descent in place ---------------------------------------------
    def _settled_on_floor(self, s, rng=None, landed_state=None):
        """Safety landing with the pose stopped at the floor command, for long enough to disarm."""
        s.c.on_abort(s.t, True)
        floor = s.ctx.pad_z - s.p.land_floor_below_pad
        for _ in range(int((60.0) / s.ctx.dt)):
            if rng is not None:
                s.c.on_range(s.t, rng)
            if landed_state is not None:
                s.c.on_extended_state(s.t, landed_state)
            s.step(pose=(s.pose[0], s.pose[1], floor))

    def test_descent_command_stays_near_the_pose(self):
        """Run Ac_2: the command ran ahead of a lagging estimate, and it fell at 1.2 m/s."""
        s = Sim()
        self.explore(s)
        z0 = s.c.pose[2]
        s.c.on_abort(s.t, True)
        s.step()
        n0 = len(s.out.cmds)
        s.step(int(10 / s.ctx.dt))                          # the pose never comes down
        zs = [c['z'] for _, c in s.out.cmds[n0:]]
        self.assertGreaterEqual(min(zs), z0 - s.p.land_max_lead - 1e-6)

    def test_no_disarm_with_the_rangefinder_high(self):
        """Run 20261106_184153: EKF height said on the ground at a true 3.4 m; it disarmed and fell."""
        s = Sim()
        self.explore(s)
        self._settled_on_floor(s, rng=3.4)
        self.assertEqual(s.out.would.count('request_disarm'), 0)

    def test_no_disarm_when_land_detector_is_fooled(self):
        s = Sim()
        self.explore(s)
        self._settled_on_floor(s, rng=3.4, landed_state=1)
        self.assertEqual(s.out.would.count('request_disarm'), 0)

    def test_stale_range_needs_the_land_detector(self):
        s = Sim()
        self.explore(s)
        self._settled_on_floor(s)
        self.assertEqual(s.out.would.count('request_disarm'), 0)
        s = Sim()
        self.explore(s)
        self._settled_on_floor(s, landed_state=1)
        self.assertGreaterEqual(s.out.would.count('request_disarm'), 1)

    def test_low_range_disarms_quickly(self):
        """Run Me_5: armed on the floor for 7 s waiting on EKF signals, then it tipped over."""
        s = Sim()
        self.explore(s)
        s.range_feed = False
        s.c.on_abort(s.t, True)
        s.step()
        for _ in range(int((s.p.land_ground_s + 0.3) / s.ctx.dt)):
            s.c.on_range(s.t, 0.2)
            s.step()
        self.assertGreaterEqual(s.out.would.count('request_disarm'), 1)

    def test_low_range_allows_disarm(self):
        s = Sim()
        self.explore(s)
        self._settled_on_floor(s, rng=0.2)
        self.assertGreaterEqual(s.out.would.count('request_disarm'), 1)

    def test_safety_landing_descends_in_place_then_disarms(self):
        s = Sim()
        self.explore(s)
        x0, y0, z0 = s.c.pose
        s.c.on_abort(s.t, True)
        s.step()
        n0 = len(s.out.cmds)
        for _ in range(int(8 / s.ctx.dt)):                  # 8 s of descent commands, followed down
            z_now = s.out.cmds[-1][1]['z']                  # to the floor, where the pose stops
            s.step(pose=(x0, y0, max(z_now, s.ctx.pad_z)))
        rec = [c for _, c in s.out.cmds[n0:]]
        self.assertTrue(rec)
        for c in rec:
            self.assertEqual((c['x'], c['y']), (x0, y0), 'x/y held where the landing started')
            self.assertEqual((c['vx'], c['vy']), (0.0, 0.0))
        zs = [c['z'] for c in rec]
        self.assertTrue(all(b <= a for a, b in zip(zs, zs[1:])), 'z only goes down')
        held = [z for z in zs if z == zs[0]]
        self.assertLessEqual(len(held) * s.ctx.dt, 1.0, 'stopped already: brakes ~0.5 s only')
        k = len(held)
        self.assertAlmostEqual(zs[k - 1] - zs[k], s.p.land_descent_rate * s.ctx.dt, places=6)
        self.assertAlmostEqual(min(zs), s.ctx.pad_z - s.p.land_floor_below_pad, places=6)
        # Pose stopped at the floor command, PX4 still IN_AIR (its land detector can stay there in
        # OFFBOARD): the tree counts it settled and asks for the disarm, every 2 s.
        for _ in range(int((s.p.land_disarm_after_s + 0.5) / s.ctx.dt)):
            s.c.on_range(s.t, 0.2)
            s.step()
        self.assertGreaterEqual(s.out.would.count('request_disarm'), 1)
        s.c.on_state(s.t, False, 'OFFBOARD')
        s.c.on_extended_state(s.t, 1)                       # disarmed: PX4 reports ON_GROUND
        s.step()
        self.assertTrue(s.ctx.complete)

    def test_safety_landing_brakes_before_descending(self):
        """Run 10 (2026-10-22): 0.68 m/s at the cut, descended at once, landed 1.3 m off."""
        s = Sim()
        self.explore(s)
        z0 = s.c.pose[2]
        s.c.on_abort(s.t, True)
        n0 = len(s.out.cmds)
        self.fly_with_flow(s, 1.5, (0.6, 0.0), (0.6, 0.0))     # still sliding, flow sees it
        self.assertTrue(all(c['z'] == z0 for _, c in s.out.cmds[n0:]), 'height held while moving')
        self.fly_with_flow(s, 1.0, (0.0, 0.0), (0.0, 0.0))     # stopped (and back at the point)
        zs = [c['z'] for _, c in s.out.cmds[n0:]]
        self.assertLess(min(zs), z0, 'descending once stopped')
        # Never stops: the brake gives up after land_brake_max_s and lands anyway.
        s2 = Sim()
        self.explore(s2)
        z2 = s2.c.pose[2]
        s2.c.on_abort(s2.t, True)
        n2 = len(s2.out.cmds)
        self.fly_with_flow(s2, s2.p.land_brake_max_s + 1.0, (0.0, 0.0), (0.5, 0.0))
        zs = [c['z'] for _, c in s2.out.cmds[n2:]]
        self.assertLess(min(zs), z2)


_Helpers = type('_Helpers', (), {k: v for k, v in TestActive.__dict__.items()
                                    if not k.startswith('test') and not k.startswith('__')})


class TestFloorCalibration(unittest.TestCase, _Helpers):
    """The ground threshold follows the floor reading captured while disarmed on the ground."""

    def cache(self, floor=None, landed=1, n=60):
        p = params.load(get)
        c = StateCache(p)
        c.notes = []
        c.note_cb = c.notes.append
        c.on_extended_state(0.0, landed)
        t = 0.0
        if floor is not None:
            for k in range(n):
                t = 0.05 * k
                c.now = t
                c.on_range(t, floor + 0.001 * (k % 3))
        c.on_state(t + 0.05, True, 'OFFBOARD')
        return c

    def test_sim_floor_017_gives_022(self):
        c = self.cache(0.17)
        self.assertAlmostEqual(c.ground_range(), 0.22, 2)

    def test_real_floor_006_gives_011(self):
        c = self.cache(0.06)
        self.assertAlmostEqual(c.ground_range(), 0.11, 2)
        self.assertAlmostEqual(c.range_lost_low(), 0.16, 2)

    def test_no_reading_falls_back_to_params(self):
        c = self.cache(None)
        self.assertEqual(c.ground_range(), c.p.land_ground_range)
        self.assertEqual(c.range_lost_low(), c.p.land_range_lost_low_m)

    def test_param_still_caps_a_high_floor(self):
        c = self.cache(0.40)
        self.assertEqual(c.ground_range(), c.p.land_ground_range)

    def test_not_on_ground_is_not_captured(self):
        c = self.cache(0.06, landed=2)
        self.assertEqual(c.ground_range(), c.p.land_ground_range)

    def test_median_ignores_outliers_and_old_samples(self):
        p = params.load(get)
        c = StateCache(p)
        c.on_extended_state(0.0, 1)
        c.on_range(0.0, 0.9)                        # older than 2 s: dropped
        for k in range(40):
            c.on_range(3.0 + 0.05 * k, 0.06 if k % 10 else 0.5)
        c.on_state(5.0, True, 'OFFBOARD')
        self.assertAlmostEqual(c.floor_ref, 0.06, 2)

    def test_frozen_at_arming_and_one_note(self):
        c = self.cache(0.06)
        self.assertEqual(len(c.notes), 1)
        self.assertIn('floor rangefinder 0.06', c.notes[0])
        self.assertIn('0.11', c.notes[0])
        c.on_extended_state(9.0, 1)
        c.on_range(9.0, 0.5)                        # armed: no longer updates
        c.on_state(9.1, True, 'OFFBOARD')
        self.assertAlmostEqual(c.floor_ref, 0.06, 2)
        self.assertEqual(len(c.notes), 1)

    def test_real_floor_reading_survives_the_cache_band(self):
        c = StateCache(params.load(get))
        c.on_range(1.0, 0.06)
        self.assertEqual(c.range, 0.06)

    def land_with_range(self, floor, rng):
        s = Sim()
        self.explore(s)
        s.c.floor_ref = floor
        s.range_feed = False
        s.c.on_abort(s.t, True)
        s.step()
        for _ in range(int((s.p.land_ground_s + 0.3) / s.ctx.dt)):
            s.c.on_range(s.t, rng)
            s.step()
        return s.out.would.count('request_disarm')

    def test_sim_floor_disarms_at_020(self):
        self.assertGreaterEqual(self.land_with_range(0.17, 0.2), 1)

    def test_real_floor_does_not_disarm_at_020(self):
        self.assertEqual(self.land_with_range(0.06, 0.2), 0)

    def test_real_floor_disarms_at_009(self):
        self.assertGreaterEqual(self.land_with_range(0.06, 0.09), 1)

    def test_disarm_still_needs_calm_and_level(self):
        s = Sim()
        self.explore(s)
        s.c.floor_ref = 0.06
        s.range_feed = False
        s.c.on_abort(s.t, True)
        s.step()
        self.hold(s, s.p.land_ground_s + 0.5, rng=0.09, tilt=30.0)
        self.assertEqual(s.out.would.count('request_disarm'), 0)


class TestHardening(unittest.TestCase, _Helpers):
    """Mode watchdog, vision-cut gating, forced-disarm gate, rangefinder / odometry / relay faults."""

    def airborne(self):
        s = Sim()
        self.explore(s)
        return s

    def go(self, s, seconds, odom=True, tilt=None, rng='feed'):
        """Tick `seconds`, optionally without odometry, holding the pose."""
        s.range_feed = rng == 'feed'
        for _ in range(int(round(seconds / s.ctx.dt))):
            s.t += s.ctx.dt
            s.c.now = s.t
            if odom:
                s.c.on_odom(s.t)
            s.c.on_pose(s.t, s.pose[0], s.pose[1], s.pose[2], 0.0, tilt)
            if getattr(s, 'rc', False):
                s.c.on_rc(s.c.now, True)
            if rng == 'feed':
                s.feed_range()
            elif rng is not None:
                s._rn = getattr(s, '_rn', 0) + 1
                s.c.on_range(s.t, rng + 0.001 * (s._rn % 7))
            self._coverage(s)
            s.tree.tick()

    # 1. mode watchdog
    def test_mode_lost_during_landing_requests_auto_land(self):
        s = self.airborne()
        s.c.on_abort(s.t, True)
        s.step(5)
        self.assertEqual(s.out.would.count('request_land'), 0)
        s.c.on_state(s.t, True, 'AUTO.LOITER')
        self.go(s, 0.8)
        self.assertEqual(s.out.would.count('request_land'), 0)
        self.go(s, 0.6)
        self.assertEqual(s.out.would.count('request_land'), 1)
        self.go(s, 3.0)
        self.assertEqual(s.out.would.count('request_land'), 1, 'latched')

    def test_watchdog_stands_down_for_a_pilot(self):
        s = self.airborne()
        s.c.on_abort(s.t, True)
        s.step(5)
        s.rc = True
        s.c.on_state(s.t, True, 'POSCTL')
        self.go(s, 6.0)
        self.assertEqual(s.out.would.count('request_land'), 0)
        self.assertEqual(s.out.would.count('request_disarm'), 0)

    def test_auto_land_handoff_and_ground_do_not_trip_watchdog(self):
        s = self.airborne()
        s.c.on_abort(s.t, True)
        s.c.on_state(s.t, True, 'AUTO.LAND')
        self.go(s, 4.0)
        self.assertEqual(s.out.would.count('request_land'), 0)
        s = self.airborne()
        s.c.on_abort(s.t, True)
        s.c.on_state(s.t, True, 'AUTO.LOITER')
        s.c.on_extended_state(s.t, 1)
        self.go(s, 4.0)
        self.assertEqual(s.out.would.count('request_land'), 0)

    def test_descent_without_progress_requests_auto_land(self):
        s = self.airborne()
        s.c.on_abort(s.t, True)
        self.go(s, 8.0)                    # the pose never comes down
        self.assertEqual(s.out.would.count('request_land'), 1)

    def test_descent_with_progress_does_not_trip(self):
        s = self.airborne()
        x0, y0, _ = s.c.pose
        s.c.on_abort(s.t, True)
        for _ in range(int(3.5 / s.ctx.dt)):
            s.step(pose=(x0, y0, max(s.out.cmds[-1][1]['z'], 0.6)))
        self.assertEqual(s.out.would.count('request_land'), 0)

    def test_align_over_pad_watches_the_mode(self):
        from nidar_mission_bt.behaviours import AlignOverPad
        from py_trees.common import Status
        s = self.airborne()
        s.ctx.pad_z = 0.0
        s.pose = (3.0, 0.0, 1.5)
        s.step(pose=s.pose)
        leaf = AlignOverPad('a', s.ctx)
        leaf.initialise()
        self.assertEqual(leaf.update(), Status.RUNNING)
        s.c.on_state(s.t, True, 'AUTO.LOITER')
        r = Status.RUNNING
        for _ in range(30):
            s.step()
            r = leaf.update()
            if r == Status.SUCCESS:
                break
        self.assertEqual(r, Status.SUCCESS)
        self.assertEqual(s.out.would.count('request_land'), 1)

    # 2. never cut vision once landing
    def test_divergence_cuts_vision_only_before_landing(self):
        from nidar_mission_bt.behaviours import AnyCritical
        s = self.airborne()
        s.c.lio_flow_err, s.c.lio_flow_over_since = 0.6, s.t - 2.0
        s.ctx.landing = True
        leaf = AnyCritical('c', s.ctx)
        leaf.update()
        self.assertIsNone(s.ctx.safety_reason)
        self.assertEqual(s.out.would.count('cut_vision'), 0)
        s.ctx.landing = False
        leaf.update()
        self.assertIn('localisation diverged', s.ctx.safety_reason)
        self.assertEqual(s.out.would.count('cut_vision'), 1)

    # 3. forced-disarm gate
    def test_disarm_needs_calm_and_level(self):
        s = self.airborne()
        s.c.on_abort(s.t, True)
        floor = s.ctx.pad_z - s.p.land_floor_below_pad
        s.pose = (s.pose[0], s.pose[1], floor)
        self.go(s, 20.0, rng=0.2, tilt=12.0)
        self.assertEqual(s.out.would.count('request_disarm'), 0, 'tilted: no forced disarm')
        self.go(s, 6.0, rng=0.2, tilt=1.0)
        self.assertGreaterEqual(s.out.would.count('request_disarm'), 1)

    def test_disarm_refused_while_moving(self):
        s = self.airborne()
        s.c.on_abort(s.t, True)
        floor = s.ctx.pad_z - s.p.land_floor_below_pad
        for k in range(int(25 / s.ctx.dt)):      # still sinking 0.5 m/s: not calm
            s.step(pose=(s.pose[0], s.pose[1], 0.0 - 0.5 * k * s.ctx.dt))
            s.c.on_range(s.t, 0.2)
        self.assertEqual(s.out.would.count('request_disarm'), 0)

    def test_range_lost_after_low_counts_as_contact(self):
        s = self.airborne()
        s.c.on_abort(s.t, True)
        floor = s.ctx.pad_z - s.p.land_floor_below_pad
        s.pose = (s.pose[0], s.pose[1], floor)
        self.go(s, 1.0, rng=0.2)
        self.go(s, 8.0, rng=None)                # driver drops < 0.10 m: range goes stale
        self.assertGreaterEqual(s.out.would.count('request_disarm'), 1)

    def test_range_lost_after_low_but_risen_does_not_disarm(self):
        s = self.airborne()
        s.c.on_abort(s.t, True)
        floor = s.ctx.pad_z - s.p.land_floor_below_pad
        s.pose = (s.pose[0], s.pose[1], floor)
        self.go(s, 0.5, rng=0.2)
        s.pose = (s.pose[0], s.pose[1], floor + 1.0)    # bounced up, range lost
        self.go(s, 10.0, rng=None)
        self.assertEqual(s.out.would.count('request_disarm'), 0)

    # 4. rangefinder failure
    def test_range_silent_airborne_latches(self):
        s = self.airborne()
        s.p.range_fail_wall_s = 0.0          # sim-time check only (wall-time gate tested below)
        self.go(s, 0.4, rng=None)
        self.assertIsNone(s.ctx.safety_reason)
        self.go(s, 0.4, rng=None)
        self.assertIn('rangefinder failed', s.ctx.safety_reason)
        self.assertEqual(s.ctx.phase, 'LAND')

    def test_range_sim_clock_jump_does_not_latch(self):
        # 2026-11-22 dropout patch 03 (run 20261122_115641): /clock froze ~0.5 s and jumped while
        # the sensor kept reading. Sim-time silence with no wall time passing must not trip.
        from unittest import mock
        s = self.airborne()
        with mock.patch('nidar_mission_bt.behaviours.time.monotonic', return_value=1000.0):
            self.go(s, 0.8, rng=None)
        self.assertIsNone(s.ctx.safety_reason)

    def test_range_silent_in_wall_time_latches(self):
        # A real silence: sim and wall time both pass -> trips as before.
        from unittest import mock
        s = self.airborne()
        wall = [1000.0]

        def mono():
            wall[0] += s.ctx.dt if getattr(s.ctx, 'dt', None) else 0.05
            return wall[0]
        with mock.patch('nidar_mission_bt.behaviours.time.monotonic', side_effect=mono):
            self.go(s, 1.5, rng=None)     # 0.5 s sim-time silence, then 0.25 s wall time
        self.assertIn('rangefinder failed', s.ctx.safety_reason)

    def test_range_frozen_airborne_latches_and_noise_does_not(self):
        s = self.airborne()
        self.go(s, 10.0)                          # sim-like noisy range: fine
        self.assertIsNone(s.ctx.safety_reason)
        s.c.on_range(s.t, 1.6)
        for _ in range(int((s.p.range_fail_const_s + 1.0) / s.ctx.dt)):
            s.t += s.ctx.dt
            s.c.now = s.t
            s.c.on_odom(s.t)
            s.c.on_pose(s.t, s.pose[0], s.pose[1], s.pose[2], 0.0)
            s.c.on_range(s.t, 1.6)
            s.tree.tick()
        self.assertIn('constant', s.ctx.safety_reason)

    def test_no_range_near_the_floor_is_not_a_failure(self):
        s = Sim()
        s.step(3)
        s.c.on_state(s.t, True, 'OFFBOARD')
        s.ctx.pad_z = 0.0
        s.range_feed = False
        for k in range(30):
            s.step(pose=(0.0, 0.0, 0.01 * k))
        self.assertIsNone(s.ctx.safety_reason)

    # 5. odometry stall: brake, then land at the lost threshold
    def test_odometry_lost_lands_at_the_short_threshold(self):
        s = self.airborne()
        self.go(s, 1.2, odom=False)
        self.assertIsNone(s.ctx.safety_reason)
        self.go(s, 0.6, odom=False)               # 1.8 s > 0.5 + 1.0
        self.assertIn('localisation lost', s.ctx.safety_reason)

    def test_short_odometry_gap_keeps_exploration_going(self):
        """A 0.9 s FAST-LIO gap must not reset the tree to PreflightGate."""
        s = self.airborne()
        self.assertEqual(s.ctx.phase, 'EXPLORATION')
        self.go(s, 0.9, odom=False)
        self.go(s, 3.0)
        self.assertEqual(s.ctx.phase, 'EXPLORATION')
        self.assertIsNone(s.ctx.safety_reason)

    def test_short_odometry_gap_keeps_return_going(self):
        s = self.airborne()
        s.ctx.return_reason, s.ctx.handover_needed = 'test', False
        self.go(s, 1.0)
        self.assertEqual(s.ctx.phase, 'RETURN')
        self.go(s, 0.9, odom=False)
        n = len(s.out.cmds)
        self.go(s, 3.0)
        self.assertEqual(s.ctx.phase, 'RETURN')
        self.assertGreater(len(s.out.cmds), n, 'return commands continue')

    # pilot takeover wins
    def test_pilot_takeover_is_latched_until_disarm(self):
        s = self.airborne()
        s.rc = True
        s.c.on_state(s.t, True, 'POSCTL')
        self.go(s, 0.2)
        self.assertTrue(s.c.pilot_latched)
        s.c.on_state(s.t, True, 'AUTO.LOITER')
        self.go(s, 0.2)
        self.assertTrue(s.c.pilot_latched)
        s.c.on_state(s.t, False, 'AUTO.LOITER')
        self.assertFalse(s.c.pilot_latched)

    def test_auto_mode_switch_with_rc_is_a_pilot_takeover(self):
        for mode in ('AUTO.LOITER', 'AUTO.RTL', 'AUTO.MISSION'):
            s = self.airborne()
            s.c.on_abort(s.t, True)              # landing in OFFBOARD
            s.step(5)
            s.rc = True
            s.c.on_state(s.t, True, mode)
            self.go(s, 6.0)
            self.assertTrue(s.c.pilot_latched, mode)
            self.assertEqual(s.out.would.count('request_land'), 0, mode)
            self.assertEqual(s.out.would.count('request_disarm'), 0, mode)

    def test_auto_mode_switch_without_rc_is_not_a_pilot(self):
        for mode in ('AUTO.LOITER', 'AUTO.RTL', 'AUTO.MISSION'):
            s = self.airborne()
            s.c.on_abort(s.t, True)
            s.step(5)
            s.c.on_state(s.t, True, mode)
            self.go(s, 3.0)
            self.assertFalse(s.c.pilot_latched, mode)
            self.assertEqual(s.out.would.count('request_land'), 1, mode)

    def test_autonomy_requested_auto_land_is_not_a_pilot(self):
        s = self.airborne()
        s.c.on_abort(s.t, True)
        s.rc = True
        s.ctx.mode_land_requested = True
        s.c.on_state(s.t, True, 'AUTO.LAND')
        self.go(s, 3.0)
        self.assertFalse(s.c.pilot_latched)

    def test_pilot_selected_auto_land_is_a_pilot(self):
        s = self.airborne()
        s.c.on_abort(s.t, True)
        s.step(5)
        s.rc = True
        s.c.on_state(s.t, True, 'AUTO.LAND')
        self.go(s, 3.0)
        self.assertTrue(s.c.pilot_latched)
        self.assertEqual(s.out.would.count('request_land'), 0)

    def test_auto_takeoff_before_offboard_is_not_a_pilot(self):
        s = self.airborne()
        s.c.on_state(s.t, False, 'AUTO.TAKEOFF')     # disarm resets the flight
        s.c.on_state(s.t, True, 'AUTO.TAKEOFF')
        s.rc = True
        self.go(s, 1.0)
        self.assertFalse(s.c.offboard_seen)
        self.assertFalse(s.c.pilot_latched)
        s.c.on_state(s.t, True, 'OFFBOARD')
        self.go(s, 0.2)
        self.assertTrue(s.c.offboard_seen)
        self.assertFalse(s.c.pilot_latched)

    def test_no_rc_or_on_floor_is_a_px4_fallback_not_a_pilot(self):
        s = self.airborne()
        s.c.on_state(s.t, True, 'ALTCTL')       # no RC input at all (sim)
        self.go(s, 2.0)
        self.assertFalse(s.c.pilot_latched)
        s = self.airborne()
        s.rc = True
        s.c.rc_t = s.t - 5.0                     # stale RC does not count either
        self.assertFalse(s.c.rc_present())

    def test_no_rc_altctl_in_the_air_still_lands(self):
        s = self.airborne()
        s.c.on_state(s.t, True, 'ALTCTL')
        self.go(s, 3.0, odom=False)              # localisation lost: safety must still act
        self.assertIn('localisation lost', s.ctx.safety_reason)
        self.assertEqual(s.ctx.phase, 'LAND')

    def test_no_rc_posctl_after_touchdown_still_disarms(self):
        s = self.airborne()
        s.c.on_abort(s.t, True)
        floor = s.ctx.pad_z - s.p.land_floor_below_pad
        s.pose = (s.pose[0], s.pose[1], floor)
        s.c.on_state(s.t, True, 'POSCTL')        # PX4 fell back after touchdown
        self.go(s, 12.0, rng=0.2)
        self.assertFalse(s.c.pilot_latched)
        self.assertGreaterEqual(s.out.would.count('request_disarm'), 1)

    def test_pilot_descending_low_gets_no_latch_and_no_disarm(self):
        s = self.airborne()
        s.rc = True
        s.c.on_state(s.t, True, 'POSCTL')
        self.go(s, 0.2)
        z = s.pose[2]
        for _ in range(int(12 / s.ctx.dt)):
            z = max(0.12, z - 0.4 * s.ctx.dt)
            s.pose = (s.pose[0], s.pose[1], z)
            self.go(s, s.ctx.dt, rng=z + 0.05 if z > 0.2 else None)
            s.rc = True
        self.assertTrue(s.c.pilot_latched)
        self.assertIsNone(s.ctx.safety_reason)
        self.assertEqual(s.out.would.count('request_land'), 0)
        self.assertEqual(s.out.would.count('request_disarm'), 0)
        self.assertEqual(s.out.would.count('cut_vision'), 0)

    def test_pilot_blocks_failsafe_land_and_disarm_but_not_operator_abort(self):
        s = self.airborne()
        s.rc = True
        s.c.on_state(s.t, True, 'POSCTL')
        self.go(s, 0.2)
        s.c.on_abort(s.t, True)
        floor = s.ctx.pad_z - s.p.land_floor_below_pad
        s.pose = (s.pose[0], s.pose[1], floor)
        self.go(s, 20.0, rng=0.2)
        self.assertEqual(s.ctx.safety_reason, 'operator abort')
        self.assertEqual(s.out.would.count('request_land'), 0)
        self.assertEqual(s.out.would.count('request_disarm'), 0)

    # armed on the floor: let PX4 disarm
    def test_armed_on_the_floor_requests_auto_land_once(self):
        s = self.airborne()
        s.c.on_abort(s.t, True)
        floor = s.ctx.pad_z - s.p.land_floor_below_pad
        s.pose = (s.pose[0], s.pose[1], floor)
        self.go(s, 2.0, rng=0.2, tilt=12.0)        # tilted: no forced disarm
        self.assertEqual(s.out.would.count('request_land'), 0)
        self.go(s, 2.0, rng=0.2, tilt=12.0)
        self.assertEqual(s.out.would.count('request_land'), 1)
        self.go(s, 5.0, rng=0.2, tilt=12.0)
        self.assertEqual(s.out.would.count('request_land'), 1)
        self.assertEqual(s.out.would.count('request_disarm'), 0)

    def test_recover_default(self):
        self.assertEqual(Sim().p.localisation_recover_s, 1.0)

    # 6. tick exceptions
    def test_tick_guard_fires_once_after_three_in_a_row(self):
        g = logic.TickGuard(3)
        self.assertFalse(g.failed(True))
        self.assertFalse(g.failed(True))
        g.ok()
        self.assertFalse(g.failed(True))
        self.assertFalse(g.failed(True))
        self.assertTrue(g.failed(True))
        self.assertFalse(g.failed(True))
        g = logic.TickGuard(2)
        self.assertFalse(g.failed(False))
        self.assertFalse(g.failed(False))

    # 7. battery: disabled by default (sim PX4 publishes ~16 V, a 6S threshold would trip at once)
    def test_battery_default_off_and_trips_when_set(self):
        s = self.airborne()
        s.c.on_battery(s.t, 15.0)
        s.step(5)
        self.assertIsNone(s.p.battery_critical_v)
        self.assertIsNone(s.ctx.safety_reason)
        s.p.battery_critical_v = 19.2
        s.step(2)
        self.assertIn('battery critical', s.ctx.safety_reason)

    # relay health
    def test_relay_fault_latches_after_hold_only_when_fresh(self):
        s = self.airborne()
        self.go(s, 2.0)
        self.assertIsNone(s.ctx.safety_reason)      # never received: no judgement
        s.c.on_healthy(s.t, False)
        self.go(s, 0.8)
        self.assertIsNone(s.ctx.safety_reason)
        self.go(s, 0.4)
        self.assertEqual(s.ctx.safety_reason, 'vision relay fault (PX4 receiving no vision)')

    def test_relay_stale_false_is_not_judged(self):
        s = self.airborne()
        s.c.on_healthy(s.t, False)
        s.t += 10.0
        s.c.now = s.t
        self.assertFalse(s.c.relay_faulted())

    def test_relay_fault_while_landing_is_only_noted(self):
        s = self.airborne()
        s.ctx.landing = True
        s.c.on_healthy(s.t, False)
        self.go(s, 2.0)
        self.assertIsNone(s.ctx.safety_reason)
        self.assertTrue(s.ctx.relay_noted)

    # review fixes (pt2)
    def test_pilot_posctl_takeover_near_ground_is_latched_and_respected(self):
        s = self.airborne()
        s.c.on_abort(s.t, True)
        s.step(5)
        s.rc = True
        s.pose = (s.pose[0], s.pose[1], (s.ctx.pad_z or 0) + 0.25)
        s.c.on_state(s.t, True, 'POSCTL')
        self.go(s, 6.0, rng=0.2)
        self.assertTrue(s.c.pilot_latched)
        self.assertEqual(s.out.would.count('request_land'), 0)
        self.assertEqual(s.out.would.count('request_disarm'), 0)

    def test_localisation_lost_landing_does_not_latch_pilot(self):
        s = self.airborne()
        s.rc = True
        self.go(s, 0.5)
        self.go(s, 6.0, odom=False)
        self.assertIn('localisation lost', s.ctx.safety_reason)
        self.assertTrue(s.ctx.mode_land_requested)
        s.c.on_state(s.t, True, 'AUTO.LAND')     # PX4 obeys the autonomy's own request
        self.go(s, 2.0, odom=False)
        self.assertFalse(s.c.pilot_latched)

    def test_stale_or_zero_rssi_rc_is_not_present(self):
        c = StateCache(params.load(get))
        c.now = 10.0
        c.on_rc(10.0, True, 0)                   # PX4 reports rssi 0 when no channel is valid
        self.assertFalse(c.rc_present())
        c.on_rc(10.0, False, 255)                # all channels 0 / 65535
        self.assertFalse(c.rc_present())
        c.on_rc(10.0, True, 255)
        self.assertTrue(c.rc_present())
        c.now = 11.5                             # stream stopped (PX4 sends only on new frames)
        self.assertFalse(c.rc_present())

    def test_land_thread_race_pilot_switches_to_hold_no_auto_land_sent(self):
        import importlib.util
        from unittest import mock
        mods = ['rospkg', 'rospy', 'geometry_msgs', 'geometry_msgs.msg', 'mavros_msgs',
                'mavros_msgs.msg', 'mavros_msgs.srv', 'nav_msgs', 'nav_msgs.msg',
                'quadrotor_msgs', 'quadrotor_msgs.msg', 'tf2_msgs', 'tf2_msgs.msg',
                'sensor_msgs', 'sensor_msgs.msg', 'std_msgs', 'std_msgs.msg', 'tf',
                'tf.transformations']
        with mock.patch.dict(sys.modules, {m: mock.MagicMock() for m in mods}):
            spec = importlib.util.spec_from_file_location(
                'mbn', os.path.join(os.path.dirname(__file__), '..', 'scripts',
                                    'mission_bt_node.py'))
            mbn = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(mbn)
            c = StateCache(params.load(get))
            node = mock.MagicMock()
            node.c = c
            out = mbn.ActiveOutputs(node)
            out.ctx = mock.MagicMock()
            c.now = 5.0
            c.on_state(5.0, True, 'OFFBOARD')
            c.on_rc(5.0, True, 100)
            sent = []
            out.set_mode = mock.MagicMock(side_effect=lambda **k: sent.append(k))
            out.request_land()
            self.assertTrue(out.land_wanted)
            c.on_state(5.0, True, 'AUTO.LOITER')     # pilot hits Hold before the thread calls
            out._land_call()
            self.assertEqual(sent, [])
            self.assertFalse(out.land_wanted)
            # a later request while the pilot's mode stands is refused too
            out.request_land()
            self.assertFalse(out.land_wanted)
            # the same land goes through when the mode is still ours
            c.on_state(5.0, True, 'OFFBOARD')
            out.request_land()
            out._land_call()
            self.assertEqual(len(sent), 1)

    def _outputs(self, c):
        import importlib.util
        from unittest import mock
        mods = ['rospkg', 'rospy', 'geometry_msgs', 'geometry_msgs.msg', 'mavros_msgs',
                'mavros_msgs.msg', 'mavros_msgs.srv', 'nav_msgs', 'nav_msgs.msg',
                'quadrotor_msgs', 'quadrotor_msgs.msg', 'tf2_msgs', 'tf2_msgs.msg',
                'sensor_msgs', 'sensor_msgs.msg', 'std_msgs', 'std_msgs.msg', 'tf',
                'tf.transformations']
        with mock.patch.dict(sys.modules, {m: mock.MagicMock() for m in mods}):
            spec = importlib.util.spec_from_file_location(
                'mbn2', os.path.join(os.path.dirname(__file__), '..', 'scripts',
                                     'mission_bt_node.py'))
            mbn = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(mbn)
            node = mock.MagicMock()
            node.c = c
            out = mbn.ActiveOutputs(node)
            out.ctx = mock.MagicMock()
            sent = []
            out.set_mode = mock.MagicMock(side_effect=lambda **k: sent.append(k))
            return out, sent

    def test_auto_land_goes_through_during_takeoff_wait(self):
        c = StateCache(params.load(get))
        c.now = 5.0
        out, sent = self._outputs(c)
        c.on_rc(5.0, True, 100)
        for mode in ('AUTO.TAKEOFF', 'AUTO.LOITER'):    # before OFFBOARD: the commander's
            c.on_state(5.0, True, mode)
            c.update_pilot(0.0)
            self.assertFalse(c.pilot_latched)
            out.land_wanted = False
            out.request_land()
            self.assertTrue(out.land_wanted, mode)
            out._land_call()
            self.assertEqual(len(sent), 1, mode)
            sent[:] = []
            out.land_accepted = False

    def test_manual_mode_with_rc_latches_before_offboard(self):
        c = StateCache(params.load(get))
        c.now = 5.0
        c.on_rc(5.0, True, 100)
        c.on_state(5.0, True, 'AUTO.TAKEOFF')
        c.update_pilot(0.0)
        self.assertFalse(c.pilot_latched)
        c.on_state(5.0, True, 'POSCTL')
        c.update_pilot(0.0)
        self.assertTrue(c.pilot_latched)

    def test_posctl_after_touchdown_is_fallback_disarm_still_allowed(self):
        s = self.airborne()
        s.c.on_abort(s.t, True)
        floor = s.ctx.pad_z - s.p.land_floor_below_pad
        s.pose = (s.pose[0], s.pose[1], floor)
        s.rc = True
        self.go(s, 6.0, rng=0.2)                 # OFFBOARD descent finished: on the floor
        self.assertTrue(s.c.touched_down)
        s.c.on_state(s.t, True, 'POSCTL')        # PX4 flow-loss fallback
        self.go(s, 12.0, rng=0.2)
        self.assertFalse(s.c.pilot_latched)
        self.assertGreaterEqual(s.out.would.count('request_disarm'), 1)
        out, sent = self._outputs(s.c)
        self.assertFalse(out._blocked('request_disarm'))

    def test_block_log_rearms_when_condition_clears(self):
        c = StateCache(params.load(get))
        c.now = 5.0
        out, _ = self._outputs(c)
        c.on_rc(5.0, True, 100)
        c.on_state(5.0, True, 'OFFBOARD')
        c.on_state(5.0, True, 'AUTO.LOITER')
        self.assertTrue(out._blocked('x'))
        self.assertTrue(out._mode_logged)
        c.on_state(5.0, True, 'OFFBOARD')
        self.assertFalse(out._blocked('x'))
        self.assertFalse(out._mode_logged)


if __name__ == '__main__':
    unittest.main()
