#!/usr/bin/env python3
"""4 Dec 2026 fence clamp (batch 21 run 6, 20261204_085141: landed 0.45 m off the pad).

The pad sits 0.047 m inside the guard's effective world x_min. AlignOverPad setpoints just past it
were rejected (OUT_OF_BOUNDS_X_MIN) for 10 s and the guard's fallback hover let the vehicle drift.
Batch 22 run 7 (20261204_121111): the same rejection hit a DWELL back-off in EXPLORATION and the drift
ended in a wall (motor cut). In every phase but LAND / IDLE the tree keeps its own x/y setpoints
fence_clamp_inset_m inside the guard's fence, read from the guard's own parameters and transform."""
import os
import sys
import unittest

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src'))

from nidar_mission_bt import params                                         # noqa: E402
from nidar_mission_bt.behaviours import MissionContext, NullOutputs         # noqa: E402
from nidar_mission_bt.cache import StateCache                               # noqa: E402

CFG = os.path.join(HERE, '..', '..', 'nidar_config', 'config')
YAML = yaml.safe_load(open(os.path.join(CFG, 'mission_config.yaml')))['nidar']
GUARD = yaml.safe_load(open(os.path.join(CFG, 'flight_envelope_guard.yaml')))[
    'flight_envelope_guard']
GUARD_AM2 = dict(GUARD)
GUARD_AM2.update(yaml.safe_load(open(os.path.join(
    CFG, 'flight_envelope_guard_airmouse2_mid360.yaml')))['flight_envelope_guard'])


def getter(guard=GUARD_AM2, bt_over=None):
    root = {'nidar': dict(YAML), 'flight_envelope_guard': guard}
    if bt_over is not None:
        root['nidar']['mission_bt'] = dict(YAML['mission_bt'], **bt_over)

    def get(key, default):
        node = root
        for part in key.strip('/').split('/'):
            if not isinstance(node, dict) or part not in node:
                return default
            node = node[part]
        return node
    return get


class Out(NullOutputs):
    def __init__(self):
        super(Out, self).__init__()
        self.sent = []

    def pos_cmd(self, cmd):
        self.sent.append(cmd)


def ctx_for(p, phase):
    c = StateCache(p)
    ctx = MissionContext(p, c, outputs=Out(), motion=object())
    ctx.active = True
    ctx.phase = phase
    return ctx


def cmd(x, y, vx=0.0, vy=0.0):
    return {'x': x, 'y': y, 'z': 1.42, 'vx': vx, 'vy': vy, 'yaw': 0.0, 'traj': 4}


class TestFenceClamp(unittest.TestCase):
    def test_box_from_the_guard_params(self):
        f = params.guard_fence_camera_init(getter())
        sx, sy, m = GUARD_AM2['spawn_world_x'], GUARD_AM2['spawn_world_y'], GUARD['boundary_margin']
        self.assertAlmostEqual(f[3], sx - (GUARD['world_x_min'] + m))      # yc max
        self.assertAlmostEqual(f[2], sx - (GUARD['world_x_max'] - m))      # yc min
        self.assertAlmostEqual(f[0], (GUARD['world_y_min'] + m) - sy)      # xc min
        self.assertAlmostEqual(f[1], (GUARD['world_y_max'] - m) - sy)      # xc max
        self.assertAlmostEqual(f[3], 0.0467, places=3)   # the pad is only 0.047 m inside (run 6)

    def test_run6_rejected_setpoints_now_land_inside(self):
        """Run 6 guard rows: camera_init y 0.051-0.103 were rejected (world x < -7.0)."""
        p = params.load(getter())
        self.assertTrue(p.fence_clamp)
        ctx = ctx_for(p, 'DESCEND')
        for y in (0.051, 0.067, 0.082, 0.096, 0.103):
            ctx.cmd(cmd(-0.08, y, vy=0.05))
            s = ctx.out.sent[-1]
            xw = GUARD_AM2['spawn_world_x'] - s['y']          # guard camera_to_world
            self.assertGreater(xw, GUARD['world_x_min'] + GUARD['boundary_margin'])
            self.assertAlmostEqual(s['y'], p.guard_fence_ci[3] - p.fence_clamp_inset_m)
            self.assertEqual(s['vy'], 0.0)                    # outward feed-forward removed
            self.assertEqual(s['x'], -0.08)
        self.assertEqual(len([n for _, n in ctx.notes if 'outside the guard fence' in n]), 1)
        self.assertEqual(ctx.fence_clamps['DESCEND'], 5)

    def test_inside_setpoints_unchanged(self):
        p = params.load(getter())
        ctx = ctx_for(p, 'DESCEND')
        c0 = cmd(0.0, 0.0, vx=0.1, vy=0.1)
        ctx.cmd(c0)
        self.assertIs(ctx.out.sent[-1], c0)

    def test_inward_feed_forward_kept(self):
        p = params.load(getter())
        ctx = ctx_for(p, 'DESCEND')
        ctx.cmd(cmd(0.0, 0.2, vy=-0.1))                       # outside, moving back in
        self.assertEqual(ctx.out.sent[-1]['vy'], -0.1)

    def test_every_flying_phase_but_land_is_clamped(self):
        """Batch 22 run 7: the clamp covers every phase the tree flies itself, not just DESCEND."""
        p = params.load(getter())
        for phase in ('TAKEOFF', 'ENTRY_SEARCH', 'ENTRY_CONFIRMATION', 'EXPLORATION', 'RETURN',
                      'DESCEND'):
            ctx = ctx_for(p, phase)
            ctx.cmd(cmd(-0.08, 0.2))
            self.assertAlmostEqual(ctx.out.sent[-1]['y'], p.guard_fence_ci[3] - p.fence_clamp_inset_m,
                                   msg=phase)
            self.assertEqual(ctx.fence_clamps[phase], 1)
        for phase in ('LAND', 'IDLE'):
            ctx = ctx_for(p, phase)
            c0 = cmd(-0.08, 0.2)
            ctx.cmd(c0)
            self.assertIs(ctx.out.sent[-1], c0, phase)

    def test_batch22_run7_dwell_backoff_crumb_now_accepted(self):
        """Run 7 guard rows 878-885 s: the DWELL back-off sent (13.65, -13.97), world x 7.017 >
        eff x_max 7.0, OUT_OF_BOUNDS_X_MAX for 7 s; the fallback hold let it drift into a wall.
        Clamped, the guard's own check passes and the crumb stays 'reached' (< 0.15 m)."""
        p = params.load(getter())
        ctx = ctx_for(p, 'EXPLORATION')
        for x, y in ((13.88, -13.84), (13.75, -13.95), (13.65, -13.97), (13.67, -13.97)):
            ctx.cmd(cmd(x, y, vy=-0.1))
            s = ctx.out.sent[-1]
            xw = GUARD_AM2['spawn_world_x'] - s['y']          # guard camera_to_world
            self.assertLess(xw, GUARD['world_x_max'] - GUARD['boundary_margin'])
            self.assertEqual(s['x'], x)
            self.assertLess(abs(s['y'] - y), 0.15)
        self.assertEqual(ctx.out.sent[0]['vy'], -0.1)         # (13.88, -13.84) was inside
        self.assertEqual(ctx.out.sent[-1]['vy'], 0.0)         # outward feed-forward removed
        self.assertEqual(ctx.fence_clamps['EXPLORATION'], 3)
        self.assertEqual(len([n for _, n in ctx.notes if 'EXPLORATION setpoint' in n]), 1)

    def test_off_or_no_guard_params_means_no_clamp(self):
        p = params.load(getter(bt_over={'fence_clamp': False}))
        self.assertIsNone(p.guard_fence_ci)
        p = params.load(getter(guard={}))
        self.assertTrue(p.fence_clamp)
        self.assertIsNone(p.guard_fence_ci)
        ctx = ctx_for(p, 'DESCEND')
        c0 = cmd(-0.08, 0.2)
        ctx.cmd(c0)
        self.assertIs(ctx.out.sent[-1], c0)
        self.assertTrue([n for _, n in ctx.notes if 'were not found' in n])

    def test_land_in_place_is_never_moved(self):
        """Opus review: a failsafe land-in-place outside the fence must come straight down (the
        guard accepts an in-place descent there), not slide into the fence."""
        p = params.load(getter())
        ctx = ctx_for(p, 'LAND')
        c0 = cmd(-0.3, 0.4)
        ctx.cmd(c0)
        self.assertIs(ctx.out.sent[-1], c0)
        self.assertNotIn('LAND', ctx.fence_clamps)

    def test_note_again_on_a_new_entry(self):
        p = params.load(getter())
        ctx = ctx_for(p, 'DESCEND')
        ctx.cmd(cmd(0.0, 0.2))
        ctx.cmd(cmd(0.0, 0.2))
        ctx.set_phase('RETURN')
        ctx.set_phase('DESCEND')
        ctx.cmd(cmd(0.0, 0.2))
        self.assertEqual(len([n for _, n in ctx.notes if 'outside the guard fence' in n]), 2)

    def test_clamp_count_is_logged(self):
        """Opus review M1: after the first note the clamps are counted in the log, every
        FENCE_CLAMP_NOTE_EVERY and when the phase ends (EXPLORATION is one phase all flight)."""
        p = params.load(getter())
        ctx = ctx_for(p, 'EXPLORATION')
        every = ctx.FENCE_CLAMP_NOTE_EVERY
        for _ in range(every + 5):
            ctx.cmd(cmd(13.65, -13.97))
        counts = [n for _, n in ctx.notes if n.startswith('fence clamp:')]
        self.assertEqual(len(counts), 1)
        self.assertIn('%d EXPLORATION setpoints' % every, counts[0])
        ctx.set_phase('RETURN')
        counts = [n for _, n in ctx.notes if n.startswith('fence clamp:')]
        self.assertEqual(len(counts), 2)
        self.assertIn('%d EXPLORATION setpoint(s)' % (every + 5), counts[1])
        ctx.set_phase('DESCEND')                    # RETURN had no clamp: no count note
        self.assertEqual(len([n for _, n in ctx.notes if n.startswith('fence clamp:')]), 2)

    def test_default_off(self):
        self.assertFalse(params.MissionParams().fence_clamp)
        self.assertIsNone(params.MissionParams().guard_fence_ci)

    def test_degenerate_box_is_none(self):
        g = dict(GUARD_AM2, world_x_min=1.0, world_x_max=1.1)
        self.assertIsNone(params.guard_fence_camera_init(getter(guard=g)))

    def test_every_vehicle_pad_is_inside_its_fence(self):
        """The pad (camera_init origin) must lie inside the clamped box for every guard profile,
        or a DESCEND to the pad could never be reached."""
        for fn in sorted(os.listdir(CFG)):
            if not (fn.startswith('flight_envelope_guard') and fn.endswith('.yaml')):
                continue
            g = dict(GUARD)
            g.update(yaml.safe_load(open(os.path.join(CFG, fn)))['flight_envelope_guard'])
            f = params.guard_fence_camera_init(getter(guard=g))
            self.assertIsNotNone(f, fn)
            k = 0.02
            self.assertTrue(f[0] + k < 0.0 < f[1] - k and f[2] + k < 0.0 < f[3] - k, (fn, f))


if __name__ == '__main__':
    unittest.main()
