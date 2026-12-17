#!/usr/bin/env python3
"""Unit tests for the camera coverage tracker's ROS-free core (scripts/camera_coverage_tracker.py).

Run (no simulator; numpy only, the survivor_detector cross-check needs a sourced ROS environment):
    python3 -m unittest discover -s catkin_ws/src/nidar_perception/test -v
"""
import math
import os
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'scripts'))

import camera_coverage_tracker as cc  # noqa: E402

K = cc.Intrinsics.from_fov(640, 480, 1.4137)          # the sim A8 mini: f = 374.7 px
P = dict(cc.DEFAULTS)
PITCH25 = math.radians(25.0)


def open_grid(size=20.0, res=0.05, origin=-10.0):
    n = int(round(size / res))
    return cc.OccGrid(np.full((n, n), cc.FREE, np.uint8), res, origin, origin)


def put(grid, x0, x1, y0, y1, value):
    """Set a world-aligned rectangle of the grid to `value`."""
    j0, j1 = int((x0 - grid.ox) / grid.res), int(math.ceil((x1 - grid.ox) / grid.res))
    i0, i1 = int((y0 - grid.oy) / grid.res), int(math.ceil((y1 - grid.oy) / grid.res))
    st = grid.state.copy()
    st[i0:i1, j0:j1] = value
    return cc.OccGrid(st, grid.res, grid.ox, grid.oy)


def study_framed(cam, yaw, pitch, X, Y, p=P, k=K):
    """Independent re-implementation of survivor_rca/survivor_vis.project + camera_coverage's image
    test (body FRD / NED frames, level body, no line of sight)."""
    out = []
    for x, y in zip(X, Y):
        dx, dy = x - cam[0], y - cam[1]
        r = math.hypot(dx, dy)
        if r > p['max_range_m'] or r < p['min_range_m']:
            out.append(False)
            continue
        ux, uy = -dy / r, dx / r
        pts = [(x, y, p['target_z_min_m']), (x, y, p['target_z_max_m']),
               (x + ux * p['target_half_width_m'], y + uy * p['target_half_width_m'], 0.5 * (p['target_z_min_m'] + p['target_z_max_m'])),
               (x - ux * p['target_half_width_m'], y - uy * p['target_half_width_m'], 0.5 * (p['target_z_min_m'] + p['target_z_max_m']))]
        uv = []
        ok = True
        for px, py, pz in pts:
            # ENU -> body FRD for a level body with ENU heading yaw
            e, n, u = px - cam[0], py - cam[1], pz - cam[2]
            fwd_b = e * math.cos(yaw) + n * math.sin(yaw)
            rgt_b = e * math.sin(yaw) - n * math.cos(yaw)
            dwn_b = -u
            c, s = math.cos(pitch), math.sin(pitch)
            fwd = fwd_b * c + dwn_b * s
            dwn = -fwd_b * s + dwn_b * c
            if fwd <= 0.05:
                ok = False
                break
            uu, vv = k.cx + k.fx * rgt_b / fwd, k.cy + k.fy * dwn / fwd
            m = p['margin_px']
            ok &= (m <= uu < k.w - m) and (m <= vv < k.h - m)
            uv.append((uu, vv))
        if ok:
            ok = abs(uv[0][1] - uv[1][1]) >= p['min_box_px']
        out.append(bool(ok))
    return np.array(out)


class Geometry(unittest.TestCase):
    def test_pitch_25_look_direction(self):
        R = cc.camera_rotation(0.0, PITCH25)
        np.testing.assert_allclose(R[:, 0], [math.cos(PITCH25), 0.0, -math.sin(PITCH25)], atol=1e-12)

    def test_project_signs(self):
        R = np.eye(3)
        u, v, f = cc.project(R, np.zeros(3), np.array([[2.0, 0, 0], [2.0, -0.5, 0], [2.0, 0, -0.5]]), K)
        np.testing.assert_allclose([u[0], v[0], f[0]], [K.cx, K.cy, 2.0])
        self.assertGreater(u[1], K.cx)     # camera -y = image right
        self.assertGreater(v[2], K.cy)     # camera -z = image down

    def test_matches_survivor_detector_ray_model(self):
        try:
            import survivor_detector as sd
        except Exception as e:  # pragma: no cover - needs a sourced ROS env
            self.skipTest('survivor_detector not importable: %s' % e)
        Km = np.array([[K.fx, 0, K.cx], [0, K.fy, K.cy], [0, 0, 1.0]])
        for (uu, vv) in ((100.0, 50.0), (500.0, 400.0), (320.0, 240.0)):
            ray = np.asarray(sd.pixel_ray_camera_link(uu, vv, Km), float)
            u, v, _ = cc.project(np.eye(3), np.zeros(3), (3.0 * ray / ray[0])[None, :], K)
            np.testing.assert_allclose([u[0], v[0]], [uu, vv], atol=1e-6)

    def test_quat_identity_and_yaw(self):
        np.testing.assert_allclose(cc.quat_to_R(0, 0, 0, 1), np.eye(3))
        s = math.sin(math.pi / 4)
        np.testing.assert_allclose(cc.quat_to_R(0, 0, s, s).dot([1, 0, 0]), [0, 1, 0], atol=1e-12)


class FramedTest(unittest.TestCase):
    def setUp(self):
        self.g = open_grid()
        self.cam = (0.0, 0.0, 1.5)

    def framed(self, X, Y, yaw=0.0, pitch=PITCH25, g=None):
        R = cc.camera_rotation(yaw, pitch)
        return cc.framed_cells(g or self.g, R, self.cam, np.asarray(X, float), np.asarray(Y, float), K, P)

    def test_ahead_framed_behind_and_close_not(self):
        f = self.framed([3.0, -3.0, 0.5, 9.0], [0.0, 0.0, 0.0, 0.0])
        self.assertEqual(list(f), [True, False, False, False])

    def test_matches_study_projection_open_field(self):
        rng = np.random.RandomState(1)
        X, Y = rng.uniform(-8, 8, 600), rng.uniform(-8, 8, 600)
        for yaw, pitch in ((0.3, math.radians(15.0)), (-2.0, PITCH25), (1.2, math.radians(35.0))):
            mine = self.framed(X, Y, yaw=yaw, pitch=pitch)
            ref = study_framed(self.cam, yaw, pitch, X, Y)
            self.assertGreater(ref.sum(), 10)
            np.testing.assert_array_equal(mine, ref)

    def test_steeper_pitch_frames_closer(self):
        # 25 deg down frames a seated person closer to the drone than 15 deg did
        xs = np.arange(0.5, 4.0, 0.05)
        f15 = self.framed(xs, np.zeros_like(xs), pitch=math.radians(15.0))
        f25 = self.framed(xs, np.zeros_like(xs), pitch=PITCH25)
        self.assertLess(xs[f25.argmax()], xs[f15.argmax()])

    def test_wall_blocks(self):
        g = put(self.g, 1.5, 1.55, -2.0, 2.0, cc.OCC)
        self.assertEqual(list(self.framed([3.0], [0.0], g=g)), [False])

    def test_unknown_blocks(self):
        g = put(self.g, 1.5, 1.8, -2.0, 2.0, cc.UNKNOWN)
        self.assertEqual(list(self.framed([3.0], [0.0], g=g)), [False])

    def test_edge_occlusion_blocks(self):
        # a thin post hides the left body edge only -> not fully framed
        g = put(self.g, 1.5, 1.55, 0.10, 0.2, cc.OCC)
        self.assertEqual(list(self.framed([3.0], [0.0], g=g)), [False])

    def test_one_cell_wall_is_not_stepped_over(self):
        # los_step_m 0.05 on a 0.05 m grid could hop a one-cell wall at an oblique angle;
        # the step is capped at half a cell
        st = np.full((200, 200), cc.FREE, np.uint8)
        st[:, 100] = cc.OCC                      # one cell thick, x in [5.00, 5.05)
        g = cc.OccGrid(st, 0.05, 0.0, 0.0)
        bx = np.array([9.0, 9.0, 4.9])
        by = np.array([3.3, 1.7, 7.0])
        self.assertEqual(list(cc.los_free(g, 1.0, 1.0, bx, by, 0.05, 0.0)), [False, False, True])

    def test_max_los_keeps_nearest(self):
        X = np.array([5.0, 2.5, 3.5])
        R = cc.camera_rotation(0.0, PITCH25)
        f = cc.framed_cells(self.g, R, self.cam, X, np.zeros(3), K, P, max_los=1)
        self.assertEqual(list(f), [False, True, False])


class Core(unittest.TestCase):
    def test_from_values_thresholds(self):
        g = cc.OccGrid.from_values([-1, 0, 25, 26, 50, 100], 6, 1, 0.1, 0, 0)
        self.assertEqual(list(g.state[0]), [cc.UNKNOWN, cc.FREE, cc.FREE, cc.UNKNOWN, cc.OCC, cc.OCC])

    def test_candidates_respect_clearance_and_unknown(self):
        g = put(open_grid(), 0.0, 0.05, -10, 10, cc.OCC)
        g = put(g, -10, -5, -10, 10, cc.UNKNOWN)
        X, Y, keys = cc.candidate_cells(g, 0.25, 0.45)
        self.assertTrue(X.size > 0)
        self.assertFalse(((X > -0.45) & (X < 0.5)).any())
        self.assertFalse((X < -5).any())
        np.testing.assert_allclose((X / 0.25 - 0.5), keys[:, 0])

    def test_min_ticks_and_status(self):
        core = cc.CoverageCore()
        core.set_grid(open_grid(10.0, 0.05, -5.0))
        R = cc.camera_rotation(0.0, PITCH25)
        c = (0.0, 0.0, 1.5)
        for k in range(3):
            self.assertEqual(core.status()['framed_cells'], 0)
            core.tick(R, c, K)
        st = core.status((0.0, 0.0))
        self.assertGreater(st['framed_cells'], 20)
        self.assertEqual(st['free_cells'], core.X.size)
        self.assertAlmostEqual(st['framed_pct'], round(100.0 * st['framed_cells'] / st['free_cells'], 2))
        self.assertEqual(st['reachable_unframed'], st['free_cells'] - st['framed_cells'])

    def test_counts_survive_map_update(self):
        core = cc.CoverageCore()
        g = open_grid(10.0, 0.05, -5.0)
        core.set_grid(g)
        R = cc.camera_rotation(0.0, PITCH25)
        for _ in range(3):
            core.tick(R, (0.0, 0.0, 1.5), K)
        before = core.status()['framed_cells']
        core.set_grid(put(g, -5, -4, -5, 5, cc.UNKNOWN))     # map changes behind the drone
        self.assertEqual(core.status()['framed_cells'], before)

    def test_reachable_stops_at_walls(self):
        g = put(open_grid(10.0, 0.05, -5.0), 1.0, 1.05, -5, 5, cc.OCC)
        core = cc.CoverageCore()
        core.set_grid(g)
        reach = core.reachable((-2.0, 0.0))
        self.assertTrue(reach[core.X < 0.5].all())
        self.assertFalse(reach[core.X > 1.5].any())
        self.assertEqual(core.status((-2.0, 0.0))['reachable_unframed'], int(reach.sum()))

    def test_reachable_through_a_door(self):
        g = put(open_grid(10.0, 0.05, -5.0), 1.0, 1.05, -5, 5, cc.OCC)
        g = put(g, 1.0, 1.05, -0.5, 0.5, cc.FREE)          # 1.0 m door
        core = cc.CoverageCore()
        core.set_grid(g)
        reach = core.reachable((-2.0, 0.0))
        self.assertTrue(reach[core.X > 1.5].all())

    def test_thin_wall_separates_even_without_clearance(self):
        # with reach_clearance_m 0 lattice nodes sit right next to the wall on both sides and are
        # 8-neighbours; the centre-to-centre segment check must keep them apart
        g = put(open_grid(10.0, 0.05, -5.0), 1.0, 1.05, -5, 5, cc.OCC)
        core = cc.CoverageCore(dict(reach_clearance_m=0.0, cell_clearance_m=0.0))
        core.set_grid(g)
        self.assertTrue((np.abs(core.X - 0.875) < 1e-9).any() and (np.abs(core.X - 1.125) < 1e-9).any())
        reach = core.reachable((-2.0, 0.0))
        self.assertTrue(reach[core.X < 0.9].all())
        self.assertFalse(reach[core.X > 1.1].any())

    def test_goals_face_target_and_vanish_when_framed(self):
        g = open_grid(10.0, 0.05, -5.0)
        core = cc.CoverageCore(dict(max_gain_evals=400))
        core.set_grid(g)
        goals = core.goals((0.0, 0.0), 1.5, PITCH25, K)
        self.assertTrue(goals)
        gains = [b[3] for b in goals]
        self.assertEqual(gains, sorted(gains, reverse=True))
        for (x, y, yaw, gain, tx, ty) in goals:
            self.assertGreater(gain, 0)
            self.assertAlmostEqual(yaw, math.atan2(ty - y, tx - x), places=9)
            self.assertTrue(g.is_free(np.array([x]), np.array([y]))[0])
            d = math.hypot(tx - x, ty - y)
            self.assertTrue(P['goal_radius_min_m'] - 1e-6 <= d <= P['goal_radius_max_m'] + 1e-6)
            # the target cell itself is framed from the proposed viewpoint
            R = cc.camera_rotation(yaw, PITCH25)
            self.assertTrue(cc.framed_cells(g, R, (x, y, 1.5), np.array([tx]), np.array([ty]), K, P)[0])
        core.count[:] = P['min_ticks']
        self.assertEqual(core.goals((0.0, 0.0), 1.5, PITCH25, K), [])

    def test_transform_goals(self):
        out = cc.transform_goals([(1.0, 0.0, 0.0, 5, 2.0, 0.0)], 10.0, 0.0, math.pi / 2)
        self.assertEqual(set(out[0]), {'x', 'y', 'yaw', 'gain', 'tx', 'ty'})
        self.assertAlmostEqual(out[0]['x'], 10.0)
        self.assertAlmostEqual(out[0]['y'], 1.0)
        self.assertAlmostEqual(out[0]['yaw'], round(math.pi / 2, 4))
        self.assertAlmostEqual(out[0]['ty'], 2.0)
        self.assertEqual(out[0]['gain'], 5)


if __name__ == '__main__':
    unittest.main()
