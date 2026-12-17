#!/usr/bin/env python3
"""Unit tests for scripts/clearance.py (pure numpy, no ROS). Run with:
    python3 test_clearance.py
"""
import math
import os
import sys
import time
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
import clearance as clr  # noqa: E402


def wall_x(dist, half=1.5, n=121):
    """Flat wall at body x = dist, spanning y in [-half, half]."""
    ys = np.linspace(-half, half, n)
    return np.stack([np.full_like(ys, dist), ys], axis=1)


class CropScanTest(unittest.TestCase):
    def test_keeps_wall_drops_body_floor_far_and_nan(self):
        xyz = np.array([
            [0.80, 0.0, 0.00],      # wall return: kept
            [0.80, 0.0, 0.40],      # above the z band
            [0.80, 0.0, -0.40],     # below the -0.30 band (floor)
            [0.15, 0.10, 0.0],      # r 0.18 < r_min 0.20: dropped
            [0.05, 0.05, 0.0],      # inside the body box (and < r_min)
            [2.50, 0.0, 0.0],       # beyond 2 m
            [np.nan, 0.0, 0.0],
            [0.0, -0.45, 0.14],     # kept, just inside the band
            [0.31, 0.0, 0.0],       # just outside the box: kept
        ])
        out = clr.crop_scan(xyz)
        self.assertEqual(out.shape, (3, 2))
        np.testing.assert_allclose(sorted(map(tuple, out.tolist())),
                                   sorted([(0.80, 0.0), (0.0, -0.45), (0.31, 0.0)]))

    def test_sees_point_at_018_to_025(self):
        xyz = np.array([[0.0, 0.22, 0.0], [0.25, 0.0, 0.0], [0.15, 0.15, 0.0], [0.18, 0.0, 0.0]])
        out = clr.crop_scan(xyz)
        self.assertEqual(out.shape, (3, 2))                 # 0.18 m is below FAST-LIO's 0.2 m
        out2 = clr.crop_scan(np.array([[0.18, 0.0, 0.0]]), r_min_m=0.10)
        self.assertEqual(out2.shape, (1, 2))                # no longer blinded by a 0.30 box

    def test_empty(self):
        self.assertEqual(clr.crop_scan(np.zeros((0, 3))).shape, (0, 2))

    def test_asymmetric_band_sees_rotor_height(self):
        xyz = np.array([[0.8, 0.0, -0.25], [0.8, 0.0, -0.35], [0.8, 0.0, 0.10], [0.8, 0.0, 0.20]])
        out = clr.crop_scan(xyz)
        self.assertEqual(out.shape, (2, 2))                 # -0.25 and +0.10 kept
        self.assertEqual(clr.crop_scan(xyz, z_min_m=-0.1).shape, (1, 2))   # only +0.10

    def test_effective_z_min_low_altitude(self):
        self.assertEqual(clr.effective_z_min(-0.30, 1.5), -0.30)
        self.assertEqual(clr.effective_z_min(-0.30, 0.60), -0.30)
        self.assertEqual(clr.effective_z_min(-0.30, None), -0.30)
        self.assertAlmostEqual(clr.effective_z_min(-0.30, 0.30), -0.20)
        self.assertAlmostEqual(clr.effective_z_min(-0.30, 0.0), 0.10)
        self.assertAlmostEqual(clr.effective_z_min(-0.30, 0.50), -0.30)   # -(0.40) < -0.30


class NearestObstacleTest(unittest.TestCase):
    def test_wall_normal_points_away(self):
        d, n = clr.nearest_obstacle(wall_x(0.5))
        self.assertAlmostEqual(d, 0.5)
        self.assertAlmostEqual(n[0], -1.0, places=2)      # wall ahead -> away is -x
        self.assertAlmostEqual(n[1], 0.0, places=2)

    def test_empty_scan(self):
        d, n = clr.nearest_obstacle(np.zeros((0, 2)))
        self.assertTrue(math.isinf(d))
        self.assertIsNone(n)


class ClampSegmentTest(unittest.TestCase):
    def test_clear_path_unchanged(self):
        (x, y), clamped = clr.clamp_segment(wall_x(2.0), (0.5, 0.0), 0.32)
        self.assertFalse(clamped)
        self.assertEqual((x, y), (0.5, 0.0))

    def test_stops_at_hard_radius(self):
        (x, y), clamped = clr.clamp_segment(wall_x(0.70), (0.6, 0.0), 0.32)
        self.assertTrue(clamped)
        self.assertLessEqual(x, 0.70 - 0.32 + 1e-9)
        self.assertGreater(x, 0.70 - 0.32 - 0.06)         # within one 0.05 m sample
        self.assertAlmostEqual(y, 0.0)

    def test_motion_along_wall_is_untouched(self):
        (x, y), clamped = clr.clamp_segment(wall_x(0.60), (0.0, 0.5), 0.32)
        self.assertFalse(clamped)

    def test_oblique_segment_keeps_direction(self):
        (x, y), clamped = clr.clamp_segment(wall_x(0.70), (0.5, 0.5), 0.32)
        self.assertTrue(clamped)
        self.assertAlmostEqual(x, y, places=6)

    def test_far_points_prefiltered_same_result(self):
        pts = np.vstack([wall_x(0.70), np.array([[5.0, 0.0], [-3.0, 2.0]])])
        a = clr.clamp_segment(pts, (0.6, 0.0), 0.32)
        b = clr.clamp_segment(wall_x(0.70), (0.6, 0.0), 0.32)
        self.assertEqual(a, b)
        # only far points: nothing to hit
        self.assertEqual(clr.clamp_segment(np.array([[5.0, 0.0]]), (0.6, 0.0), 0.32),
                         ((0.6, 0.0), False))

    def test_empty_scan(self):
        self.assertEqual(clr.clamp_segment(np.zeros((0, 2)), (1.0, 0.0), 0.32),
                         ((1.0, 0.0), False))


class CapVelocityTest(unittest.TestCase):
    n = (-1.0, 0.0)       # wall ahead

    def test_values_from_the_proposal(self):
        for d, cap in ((0.32, 0.0), (0.46, 0.168), (0.60, 0.336)):
            vx, vy = clr.cap_velocity((1.0, 0.0), d - 1e-9 if d >= 0.60 else d, self.n,
                                      0.32, 0.60, 1.2)
            self.assertAlmostEqual(vx, cap, places=2)
            self.assertAlmostEqual(vy, 0.0)

    def test_beyond_slow_radius_untouched(self):
        self.assertEqual(clr.cap_velocity((1.0, 0.3), 0.61, self.n, 0.32, 0.60, 1.2), (1.0, 0.3))

    def test_away_and_along_untouched(self):
        self.assertEqual(clr.cap_velocity((-0.5, 0.4), 0.35, self.n, 0.32, 0.60, 1.2), (-0.5, 0.4))
        vx, vy = clr.cap_velocity((0.0, 0.7), 0.35, self.n, 0.32, 0.60, 1.2)
        self.assertAlmostEqual(vx, 0.0)
        self.assertAlmostEqual(vy, 0.7)

    def test_only_normal_component_is_capped(self):
        vx, vy = clr.cap_velocity((1.0, 0.7), 0.32, self.n, 0.32, 0.60, 1.2)
        self.assertAlmostEqual(vx, 0.0)
        self.assertAlmostEqual(vy, 0.7)

    def test_below_hard_radius_no_motion_toward(self):
        vx, _ = clr.cap_velocity((0.3, 0.0), 0.25, self.n, 0.32, 0.60, 1.2)
        self.assertAlmostEqual(vx, 0.0)


class ApplyClearanceTest(unittest.TestCase):
    def test_clear_returns_none_code(self):
        cmd, vel, code = clr.apply_clearance(wall_x(2.0), (0.4, 0.0), (0.3, 0.0))
        self.assertIsNone(code)
        self.assertEqual(cmd, (0.4, 0.0))
        self.assertEqual(vel, (0.3, 0.0))

    def test_clamp(self):
        cmd, vel, code = clr.apply_clearance(wall_x(0.55), (0.5, 0.0), (0.5, 0.0))
        self.assertEqual(code, clr.CODE_CLAMP)
        self.assertLessEqual(cmd[0], 0.55 - 0.32 + 1e-9)
        self.assertLess(vel[0], 0.5)

    def test_push_out_when_inside_hard_radius(self):
        cmd, vel, code = clr.apply_clearance(wall_x(0.25 + 0.05), (0.3, 0.0), (0.4, 0.0))
        self.assertEqual(code, clr.CODE_PUSH)
        # command (0.3, 0) moves toward the wall: the missing outward part is added, so the
        # result is cmd + (push - cmd.n) n = (0.3,0) + (0.02 + 0.3) * (-1,0), then clamped
        self.assertAlmostEqual(cmd[0], 0.3 - (0.02 + 0.3), places=2)
        self.assertAlmostEqual(cmd[1], 0.0, places=2)
        self.assertAlmostEqual(vel[0], 0.0, places=6)               # no motion toward it

    def test_push_keeps_outward_command_unchanged(self):
        # wall ahead at 0.30; the planner already steers away by more than the push needs
        cmd, vel, code = clr.apply_clearance(wall_x(0.30), (-0.2, 0.1), (-0.3, 0.0))
        self.assertEqual(code, clr.CODE_PUSH)
        self.assertAlmostEqual(cmd[0], -0.2, places=6)
        self.assertAlmostEqual(cmd[1], 0.1, places=6)
        self.assertAlmostEqual(vel[0], -0.3, places=6)      # velocity away from wall untouched

    def test_push_adds_only_missing_component(self):
        # outward 0.005 of the 0.02 needed, plus a free lateral component that must survive
        cmd, _, code = clr.apply_clearance(wall_x(0.30), (-0.005, 0.15), (0.0, 0.2))
        self.assertEqual(code, clr.CODE_PUSH)
        self.assertAlmostEqual(cmd[0], -0.02, places=6)
        self.assertAlmostEqual(cmd[1], 0.15, places=6)

    def test_cap_velocity_only_wall_normal(self):
        vx, vy = clr.cap_velocity((0.4, 0.3), 0.25, (-1.0, 0.0), 0.32, 0.60, 1.2)
        self.assertAlmostEqual(vx, 0.0)
        self.assertAlmostEqual(vy, 0.3)                     # along-wall untouched

    def test_cap_accel(self):
        n = (-1.0, 0.0)
        self.assertEqual(clr.cap_accel((0.5, 0.2), 0.5, n, 0.6), (0.0, 0.2))
        self.assertEqual(clr.cap_accel((-0.5, 0.2), 0.5, n, 0.6), (-0.5, 0.2))   # away: kept
        self.assertEqual(clr.cap_accel((0.5, 0.2), 0.9, n, 0.6), (0.5, 0.2))     # beyond slow_m
        self.assertEqual(clr.cap_accel((0.5, 0.2), float('inf'), None, 0.6), (0.5, 0.2))

    def test_push_corner_falls_back_to_clamped_push(self):
        # walls at x=0.25 (ahead) and x=-0.33 (behind): push 0.07 would cross toward the rear wall
        pts = np.concatenate([wall_x(0.25), wall_x(-0.33)])
        cmd, _, code = clr.apply_clearance(pts, (0.3, 0.0), (0.0, 0.0))
        self.assertEqual(code, clr.CODE_PUSH)
        self.assertLessEqual(cmd[0], 0.0)                   # moves away from the near wall
        self.assertGreater(cmd[0], -0.07 - 1e-9)
        self.assertGreater(0.33 + cmd[0], 0.25 - 0.01)      # not closer to the rear wall than now

    def test_sector_caps_see_both_walls(self):
        pts = np.concatenate([wall_x(0.45), np.stack([np.linspace(-1, 1, 81),
                                                      np.full(81, 0.40)], axis=1)])
        sec = clr.sector_obstacles(pts, 0.60)
        near = clr.nearest_obstacle(pts)                    # nearest is the side wall (0.40)
        v_near = clr.cap_velocity_sectors((0.6, 0.6), [near], 0.32, 0.60, 1.2)
        v_all = clr.cap_velocity_sectors((0.6, 0.6), sec, 0.32, 0.60, 1.2)
        self.assertGreater(v_near[0], 0.3)                  # nearest-only misses the front wall
        self.assertLess(v_all[0], 0.2)
        self.assertLess(v_all[1], 0.2)
        a = clr.cap_accel_sectors((0.5, 0.5), sec, 0.60)
        self.assertLess(a[0], 0.05)
        self.assertLess(a[1], 0.05)

    def test_sector_cost(self):
        rng = np.random.RandomState(0)
        pts = rng.uniform(-2.0, 2.0, size=(3000, 2))
        pts = pts[np.hypot(pts[:, 0], pts[:, 1]) > 0.4]
        sec = clr.sector_obstacles(pts, 0.6)
        t0 = time.perf_counter()
        for _ in range(100):
            clr.apply_clearance(pts, (0.5, 0.1), (0.4, 0.0), sectors=sec,
                                near=clr.nearest_obstacle(pts))
        self.assertLess((time.perf_counter() - t0) / 100, 0.005)

    def test_push_out_is_directional(self):
        pts = np.array([[0.0, 0.31], [0.05, 0.31], [-0.05, 0.31]])  # wall on the left
        cmd, _, code = clr.apply_clearance(pts, (0.0, 0.3), (0.0, 0.0))
        self.assertEqual(code, clr.CODE_PUSH)
        self.assertLess(cmd[1], 0.0)

    def test_precomputed_near_matches(self):
        pts = wall_x(0.45)
        a = clr.apply_clearance(pts, (0.4, 0.0), (0.5, 0.0))
        b = clr.apply_clearance(pts, (0.4, 0.0), (0.5, 0.0), near=clr.nearest_obstacle(pts))
        self.assertEqual(a, b)

    def test_cost_is_small(self):
        rng = np.random.RandomState(0)
        pts = rng.uniform(-2.0, 2.0, size=(3000, 2))
        pts = pts[np.hypot(pts[:, 0], pts[:, 1]) > 0.8]
        near = clr.nearest_obstacle(pts)
        t0 = time.perf_counter()
        for _ in range(100):
            clr.apply_clearance(pts, (0.5, 0.1), (0.4, 0.0), near=near)
        per_call = (time.perf_counter() - t0) / 100
        self.assertLess(per_call, 0.005)

    def test_scan_is_fresh(self):
        self.assertTrue(clr.scan_is_fresh(0.1, 0.3))
        self.assertFalse(clr.scan_is_fresh(0.31, 0.3))
        self.assertFalse(clr.scan_is_fresh(None, 0.3))


class WallContactFixesTest(unittest.TestCase):
    """Issue-2 fixes (2026-11-12): braking accel, predictive cap, hysteresis, scan memory."""
    N_AWAY = (-1.0, 0.0)            # wall ahead at body +x

    def test_brake_magnitude_and_direction(self):
        # v_n = 0.5 toward a wall 0.55 m away, hard 0.32: a = 0.25 / (2 * 0.23)
        a = clr.brake_accel((0.0, 0.0), (0.5, 0.0), [(0.55, self.N_AWAY)], 0.32, 2.0)
        self.assertAlmostEqual(a[0], -0.25 / 0.46, places=6)       # away from the wall
        self.assertAlmostEqual(a[1], 0.0, places=9)

    def test_brake_only_toward_and_above_deadband(self):
        sec = [(0.55, self.N_AWAY)]
        self.assertEqual(clr.brake_accel((0, 0), (-0.5, 0.0), sec, 0.32, 2.0), (0.0, 0.0))   # away
        self.assertEqual(clr.brake_accel((0, 0), (0.0, 0.6), sec, 0.32, 2.0), (0.0, 0.0))    # along
        self.assertEqual(clr.brake_accel((0, 0), (0.04, 0.0), sec, 0.32, 2.0), (0.0, 0.0))   # dead band
        self.assertEqual(clr.brake_accel((0, 0), None, sec, 0.32, 2.0), (0.0, 0.0))          # no velocity

    def test_brake_capped_and_eps_at_hard_radius(self):
        a = clr.brake_accel((0, 0), (0.8, 0.0), [(0.32, self.N_AWAY)], 0.32, 2.0)   # d == hard: eps
        self.assertAlmostEqual(math.hypot(*a), 2.0, places=9)                       # 0.64/0.1 -> cap
        a = clr.brake_accel((0, 0), (0.8, 0.0), [(0.32, self.N_AWAY)], 0.32, 1.0)
        self.assertAlmostEqual(math.hypot(*a), 1.0, places=9)
        self.assertEqual(clr.brake_accel((0, 0), (0.8, 0.0), [(0.4, self.N_AWAY)], 0.32, 0.0), (0.0, 0.0))

    def test_brake_counts_existing_away_accel(self):
        a = clr.brake_accel((-0.3, 0.0), (0.5, 0.0), [(0.55, self.N_AWAY)], 0.32, 2.0)
        self.assertAlmostEqual(a[0], -(0.25 / 0.46 - 0.3), places=6)
        a = clr.brake_accel((-5.0, 0.0), (0.5, 0.0), [(0.55, self.N_AWAY)], 0.32, 2.0)
        self.assertEqual(a, (0.0, 0.0))

    def test_brake_each_sector_and_diagonal_wall(self):
        n2 = (0.0, -1.0)            # second wall to the left
        a = clr.brake_accel((0, 0), (0.5, 0.5), [(0.55, self.N_AWAY), (0.55, n2)], 0.32, 5.0)
        self.assertAlmostEqual(a[0], -0.25 / 0.46, places=6)
        self.assertAlmostEqual(a[1], -0.25 / 0.46, places=6)

    def test_max_toward_speed(self):
        sec = [(0.5, self.N_AWAY), (0.5, (0.0, -1.0))]
        self.assertAlmostEqual(clr.max_toward_speed((0.4, 0.7), sec), 0.7)
        self.assertEqual(clr.max_toward_speed((-0.4, -0.7), sec), 0.0)

    def test_predictive_cap_uses_predicted_distance(self):
        sec = [(0.55, self.N_AWAY)]
        pred = clr.predict_sectors(sec, (0.5, 0.0), 0.3)
        self.assertAlmostEqual(pred[0][0], 0.40)
        # cap 1.2 * (0.55 - 0.32) = 0.276 plain, 1.2 * (0.40 - 0.32) = 0.096 predicted
        v0 = clr.cap_velocity_sectors((0.8, 0.0), sec, 0.32, 0.85, 1.2)
        v1 = clr.cap_velocity_sectors((0.8, 0.0), pred, 0.32, 0.85, 1.2)
        self.assertAlmostEqual(v0[0], 0.276, places=6)
        self.assertAlmostEqual(v1[0], 0.096, places=6)
        self.assertEqual(clr.predict_sectors(sec, (0.5, 0.0), 0.0), sec)          # disabled
        self.assertEqual(clr.predict_sectors(sec, (-0.5, 0.0), 0.3), sec)         # moving away

    def test_hysteresis_push_releases_above_hard_plus_release(self):
        pts = wall_x(0.35)                                   # d 0.35, hard 0.32, release 0.05
        _, _, code = clr.apply_clearance(pts, (0.0, 0.0), (0.0, 0.0), 0.32, 0.6, 1.2,
                                         release_m=0.05, latched=False)
        self.assertIsNone(code)
        cmd, _, code = clr.apply_clearance(pts, (0.0, 0.0), (0.0, 0.0), 0.32, 0.6, 1.2,
                                           release_m=0.05, latched=True)
        self.assertEqual(code, clr.CODE_PUSH)                # still latched: pushes out to 0.37
        self.assertAlmostEqual(cmd[0], -0.02, places=6)
        _, _, code = clr.apply_clearance(wall_x(0.38), (0.0, 0.0), (0.0, 0.0), 0.32, 0.6, 1.2,
                                         release_m=0.05, latched=True)
        self.assertIsNone(code)                              # d > hard + release: released

    def test_hysteresis_keeps_velocity_cap_at_hard(self):
        _, vel, _ = clr.apply_clearance(wall_x(0.50), (0.0, 0.0), (0.8, 0.0), 0.32, 0.85, 1.2,
                                        release_m=0.05, latched=True)
        self.assertAlmostEqual(vel[0], 1.2 * (0.50 - 0.32), places=6)

    def test_transform_points(self):
        out = clr.transform_points([[1.0, 0.0]], (0.0, 0.0, 0.0), (0.0, 0.0, math.pi / 2))
        np.testing.assert_allclose(out, [[0.0, -1.0]], atol=1e-9)
        out = clr.transform_points([[-0.5, 0.0]], (0.0, 0.0, 0.0), (0.2, 0.0, 0.0))   # drove 0.2 fwd
        np.testing.assert_allclose(out, [[-0.7, 0.0]], atol=1e-9)
        out = clr.transform_points([[1.0, 0.0]], (3.0, 4.0, math.pi / 2), (3.0, 4.0, math.pi / 2))
        np.testing.assert_allclose(out, [[1.0, 0.0]], atol=1e-9)

    def test_merge_memory_age_cap_and_disable(self):
        live = np.array([[1.5, 0.0]])
        mem = [(10.0, np.array([[-0.5, 0.0]]), (0.0, 0.0, 0.0)),
               (8.5, np.array([[-0.4, 0.3]]), (0.0, 0.0, 0.0))]          # 1.5 s old: dropped
        out = clr.merge_memory(live, mem, 10.4, (0.2, 0.0, 0.0), 1.0)
        np.testing.assert_allclose(out, [[1.5, 0.0], [-0.7, 0.0]], atol=1e-9)
        self.assertIs(clr.merge_memory(live, mem, 10.4, (0.2, 0.0, 0.0), 0.0), live)
        self.assertIs(clr.merge_memory(live, mem, 10.4, None, 1.0), live)
        big = [(10.0, np.tile([[-0.5, 0.2]], (2000, 1)), (0.0, 0.0, 0.0))]
        out = clr.merge_memory(live, big, 10.1, (0.0, 0.0, 0.0), 1.0, per_sector=50)
        self.assertEqual(out.shape[0], 51)                  # live + 50 in the single sector
        # the vehicle's own body box is dropped from remembered points
        out = clr.merge_memory(live, [(10.0, np.array([[0.1, 0.0]]), (0.0, 0.0, 0.0))], 10.1,
                               (0.0, 0.0, 0.0), 1.0, body_half_m=0.12)
        self.assertEqual(out.shape[0], 1)


    def test_memory_only_fills_sectors_without_live_coverage(self):
        live = np.array([[0.0, 0.5]] * 5)                            # live wall to the left (sector 3 of 12)
        mem = [(10.0, np.array([[0.0, 0.6]] * 4 + [[-0.6, 0.0]]), (0.0, 0.0, 0.0))]
        out = clr.merge_memory(live, mem, 10.1, (0.0, 0.0, 0.0), 1.0)
        self.assertEqual(out.shape[0], 6)                            # left points dropped, rear one kept
        np.testing.assert_allclose(out[-1], [-0.6, 0.0], atol=1e-9)
        sparse = np.array([[0.0, 0.5]] * 2)                          # below live_min_pts=3: memory fills
        out = clr.merge_memory(sparse, mem, 10.1, (0.0, 0.0, 0.0), 1.0)
        self.assertEqual(out.shape[0], 7)

    def _door(self, x0, off=0.0, n=21):
        xs = np.linspace(-0.1, 0.1, n) + x0
        return np.concatenate([np.stack([xs, np.full_like(xs, 0.415 - off)], 1),
                               np.stack([xs, np.full_like(xs, -0.415 - off)], 1)])

    def test_door_centre_passes_without_permanent_clamp_or_push(self):
        # 0.95 m door, jambs 0.415 m from the centre line; command 1.0 m through it from 0.5 m
        # before the door, velocity 0.5 m/s, release hysteresis on, memory on.
        x_door, x, latched, mem = 0.5, 0.0, False, []
        for step in range(40):
            live = self._door(x_door - x)                             # door in the body frame
            pts = clr.merge_memory(live, mem, step * 0.1, (x, 0.0, 0.0), 1.0) if mem else live
            mem = (mem + [(step * 0.1, live, (x, 0.0, 0.0))])[-10:]
            near = clr.nearest_obstacle(pts)
            sec = clr.sector_obstacles(pts, 0.85)
            cmd, vel, code = clr.apply_clearance(pts, (1.0, 0.0), (0.5, 0.0), 0.40, 0.85, 1.2,
                                                 near=near, sectors=sec, release_m=0.05, latched=latched)
            latched = code == clr.CODE_PUSH
            self.assertNotEqual(code, clr.CODE_PUSH, f"step {step}")
            self.assertGreater(cmd[0], 0.0, f"step {step}: stalled")
            x += min(0.15, cmd[0])                                    # fly (up to) 15 cm per call
        self.assertGreater(x, x_door + 0.5)                           # well through the door

    def test_clamp_never_uses_release_margin(self):
        pts = self._door(0.0)
        _, _, code = clr.apply_clearance(pts, (0.6, 0.0), (0.0, 0.0), 0.40, 0.85, 1.2,
                                         release_m=0.05, latched=False)
        self.assertIsNone(code)
        cmd, _, code = clr.apply_clearance(wall_x(0.50), (0.05, 0.0), (0.0, 0.0), 0.40, 0.85, 1.2,
                                           release_m=0.05, latched=True)
        self.assertIsNone(code)                                       # 0.5 > 0.45 and clamp radius is 0.40


# 2026-11-17 smooth B: production values (mission_config.yaml nidar.guard.clearance)
H, SLOW, AMAX = 0.40, 0.85, 2.0
BRAKE = dict(a_on=0.6, a_full=1.2, t_lag=0.10, v_dead=0.15, dead_s_m=0.15, cos0=0.17, cos1=0.5,
             urgent_ttc=0.35)
AWAY = (-1.0, 0.0)          # wall straight ahead (body +x): n_away points back


class SmoothBrakeTest(unittest.TestCase):
    """2026-11-17 smooth B: clr.brake_accel_smooth."""

    def brake(self, v, d, n=AWAY, acc=(0.0, 0.0)):
        bx, by, urgent = clr.brake_accel_smooth(acc, v, [(d, n)], H, AMAX, **BRAKE)
        return bx, by, urgent

    def test_dead_band_and_comfortable_approach_give_no_brake(self):
        self.assertEqual(self.brake((0.14, 0.0), 0.80)[:2], (0.0, 0.0))     # below v_dead 0.15
        # 0.4 m/s at 0.80 m: stopping decel 0.16 / (2 * 0.36) = 0.22 < a_on: nothing
        self.assertEqual(self.brake((0.4, 0.0), 0.80)[:2], (0.0, 0.0))

    def test_continuous_in_speed_and_distance(self):
        """No on/off step: small changes of v or d give small changes of the brake."""
        prev = None
        for i in range(400):
            v = 0.15 + i * 0.0025                     # 0.15 .. 1.15 m/s
            b = -self.brake((v, 0.0), 0.75)[0]
            if prev is not None:
                self.assertLess(abs(b - prev), 0.06, msg='v=%.3f' % v)
            prev = b
        prev = None
        for i in range(300):                          # 0.85 -> 0.55 m at 0.6 m/s (outside dead_s_m)
            d = 0.85 - i * 0.001
            b = -self.brake((0.6, 0.0), d)[0]
            if prev is not None:
                self.assertLess(abs(b - prev), 0.06, msg='d=%.3f' % d)
            prev = b

    def test_bounded_by_a_max_even_at_the_hard_limit(self):
        for d in (0.40, 0.401, 0.42, 0.30):
            bx, by, _ = self.brake((1.0, 0.0), d)
            self.assertLessEqual(math.hypot(bx, by), AMAX + 1e-9)
        self.assertAlmostEqual(-self.brake((1.0, 0.0), 0.41)[0], AMAX)

    def test_full_brake_is_the_stopping_decel(self):
        # a_req >= a_full: brake = v^2 / (2 (d - hard - v t_lag))
        v, d = 0.8, 0.62
        a_req = v * v / (2 * (d - H - v * 0.10))
        self.assertGreater(a_req, 1.2)
        self.assertAlmostEqual(-self.brake((v, 0.0), d)[0], min(AMAX, a_req), places=9)

    def speed_at_hard(self, v0, d0, dt=0.0005, t_max=40.0):
        """Brake realised exactly, continuous measurement, nothing else acting (no PX4 velocity
        loop, no velocity cap): speed when the vehicle reaches hard_m (0.0 = never reached)."""
        d, v, t = d0, v0, 0.0
        while t < t_max and v > 1e-4:
            v = max(0.0, v + self.brake((v, 0.0), d)[0] * dt)
            d -= v * dt
            t += dt
            if d <= H:
                return v
        return 0.0

    def test_ideal_stop_before_hard_from_1mps(self):
        """The law brakes to stop AT hard_m (like the old v^2/2(d-hard)): from 1.0 m/s (and
        0.3..1.2) entering the slow zone at 0.85 m, the vehicle is down to creep speed
        (< 0.02 m/s, which the velocity cap / push then hold) by the time it reaches hard_m.
        The old law, same model: 0.20 m/s at hard_m from 1.0 m/s (it saturates at a_max)."""
        for v0 in (0.3, 0.5, 0.8, 1.0, 1.1, 1.2):
            self.assertLess(self.speed_at_hard(v0, SLOW), 0.02, msg='v0=%.1f' % v0)
        d, v, dt = SLOW, 1.0, 0.0005
        while d > H and v > 0.0:
            v += clr.brake_accel((0, 0), (v, 0.0), [(d, AWAY)], H, AMAX)[0] * dt
            d -= v * dt
        self.assertGreater(v, 0.15)                                # the old law, for reference

    def test_creep_cannot_coast_into_hard_zone(self):
        """Inside the last dead_s_m the brake is the exact stopping decel: a 0.12 m/s creep that
        the dead band ignores farther out is slowed to < 0.02 m/s before hard_m."""
        self.assertEqual(self.brake((0.12, 0.0), 0.60)[:2], (0.0, 0.0))
        self.assertLess(self.speed_at_hard(0.12, 0.60), 0.02)
        self.assertLess(self.speed_at_hard(0.05, 0.50), 0.02)

    def test_urgent_flag(self):
        self.assertTrue(self.brake((1.0, 0.0), 0.60)[2])     # 0.20 / 1.0 = 0.2 s < 0.35 s
        self.assertTrue(self.brake((0.3, 0.0), 0.38)[2])     # inside hard_m
        self.assertFalse(self.brake((0.6, 0.0), 0.70)[2])    # 0.5 s
        self.assertTrue(self.brake((0.05, 0.0), 0.38)[2])    # inside hard_m: no dead band, urgent
        self.assertFalse(self.brake((-0.3, 0.0), 0.38)[2])   # inside, moving away: nothing

    def test_side_wall_weighted_down_unless_urgent(self):
        # moving 0.9 m/s along the wall with 0.25 m/s toward it (cos 0.27), wall at 0.62 m
        v = (0.9, 0.25)
        side = (0.0, -1.0)                            # wall on the left (+y): n_away = -y
        b_side = self.brake(v, 0.62, n=side)
        b_ahead = self.brake((0.25, 0.0), 0.62)       # same toward speed, wall straight ahead
        self.assertLessEqual(abs(b_side[1]), abs(b_ahead[0]) + 1e-12)
        # within urgent_ttc the weight is 1: same as straight ahead
        b_side = self.brake((0.9, 0.5), 0.55, n=side)
        b_ahead = self.brake((0.5, 0.0), 0.55)
        self.assertTrue(b_side[2])
        self.assertAlmostEqual(-b_side[1], -b_ahead[0], places=9)

    def test_planner_accel_away_counts(self):
        full = -self.brake((0.8, 0.0), 0.62)[0]
        part = -self.brake((0.8, 0.0), 0.62, acc=(-0.5, 0.0))[0]
        self.assertAlmostEqual(full - part, 0.5, places=9)

    def test_no_velocity_or_disabled(self):
        self.assertEqual(clr.brake_accel_smooth((0, 0), None, [(0.5, AWAY)], H, AMAX, 0.6, 1.2),
                         (0.0, 0.0, False))
        self.assertEqual(clr.brake_accel_smooth((0, 0), (1, 0), [(0.5, AWAY)], H, 0.0, 0.6, 1.2),
                         (0.0, 0.0, False))


class SmoothFiltersTest(unittest.TestCase):
    """2026-11-17 smooth B: VectorSmoother, limit_toward, cap_accel ramp, filter_sectors,
    cap_displacement_sectors."""

    def test_vector_smoother_rate_limits(self):
        sm = clr.VectorSmoother(tau_s=0.0, rate_on=5.0, rate_off=3.0)
        out = [sm.step((2.0, 0.0), 0.01)[0] for _ in range(100)]
        steps = np.diff([0.0] + out)
        self.assertLessEqual(steps.max(), 5.0 * 0.01 + 1e-12)      # onset jerk 5 m/s^3
        self.assertAlmostEqual(out[39], 2.0)                       # 2.0 reached after 0.4 s
        out = [sm.step((0.0, 0.0), 0.01)[0] for _ in range(100)]
        self.assertLessEqual(-np.diff([2.0] + out).min(), 3.0 * 0.01 + 1e-12)   # release 3 m/s^3
        self.assertAlmostEqual(sm.reset((1.0, 1.0))[0], 1.0)       # reset = at once

    def test_vector_smoother_low_pass(self):
        sm = clr.VectorSmoother(tau_s=0.08)
        v = [sm.step((1.0, 0.0), 0.01)[0] for _ in range(8)]
        self.assertAlmostEqual(v[-1], 1.0 - (0.08 / 0.09) ** 8, places=9)
        sm0 = clr.VectorSmoother()                                 # all off: pass through
        self.assertEqual(sm0.step((0.3, -0.2), 0.01), (0.3, -0.2))

    def test_limit_toward_keeps_protective_changes(self):
        walls = [(0.6, AWAY)]                                      # wall ahead
        # rate-limited output still 0.5 toward the wall, new command only 0.1: the command
        self.assertEqual(clr.limit_toward((0.5, 0.2), (0.1, 0.3), walls), (0.1, 0.3))
        # flat wall seen in three sectors (oblique normals): no over-correction, no sideways part
        flat = [(0.55, AWAY), (0.65, (-0.85, 0.53)), (0.65, (-0.85, -0.53))]
        self.assertEqual(clr.limit_toward((0.585, 0.0), (0.18, 0.0), flat), (0.18, 0.0))
        # moving toward less than the command: unchanged (only into-wall motion is limited)
        self.assertEqual(clr.limit_toward((0.05, 0.0), (0.3, 0.0), walls), (0.05, 0.0))
        # brake onset (command more away): passes at once
        self.assertEqual(clr.limit_toward((0.0, 0.0), (-1.5, 0.0), walls), (-1.5, 0.0))

    def test_cap_accel_ramp(self):
        a = (1.0, 0.0)                                             # toward the wall ahead
        self.assertEqual(clr.cap_accel(a, 0.70, AWAY, SLOW), (0.0, 0.0))        # old: cut
        ax, _ = clr.cap_accel(a, 0.70, AWAY, SLOW, H)
        self.assertAlmostEqual(ax, (0.70 - H) / (SLOW - H), places=9)          # ramp
        self.assertAlmostEqual(clr.cap_accel(a, 0.849, AWAY, SLOW, H)[0], 0.449 / 0.45, places=6)
        self.assertEqual(clr.cap_accel(a, 0.40, AWAY, SLOW, H), (0.0, 0.0))     # zero at hard_m
        self.assertEqual(clr.cap_accel(a, 0.30, AWAY, SLOW, H), (0.0, 0.0))
        self.assertEqual(clr.cap_accel((-1.0, 0.3), 0.5, AWAY, SLOW, H), (-1.0, 0.3))  # away: kept

    def test_filter_sectors_down_at_once_up_slowly(self):
        prev = [(0.60, AWAY)]
        out = clr.filter_sectors([(0.55, AWAY)], prev, SLOW, 0.05, 0.3, 0.5, 0.1)
        self.assertAlmostEqual(out[0][0], 0.55)                    # closer: immediate
        out = clr.filter_sectors([(0.62, AWAY)], prev, SLOW, 0.05, 0.3, 0.5, 0.1)
        self.assertAlmostEqual(out[0][0], 0.606)                   # 0.6 + 0.3 * 0.02
        out = clr.filter_sectors([(0.80, AWAY)], prev, SLOW, 0.05, 0.3, 0.5, 0.1)
        self.assertAlmostEqual(out[0][0], 0.65)                    # rise capped 0.5 m/s * 0.1 s

    def test_filter_sectors_hysteresis(self):
        new = clr.filter_sectors([(0.87, AWAY)], None, SLOW, 0.05)
        self.assertEqual(new, [])                                  # not engaged: needs < 0.85
        kept = clr.filter_sectors([(0.87, AWAY)], [(0.84, AWAY)], SLOW, 0.05)
        self.assertEqual(len(kept), 1)                             # engaged: kept to 0.90
        gone = clr.filter_sectors([(0.91, AWAY)], [(0.84, AWAY)], SLOW, 0.05)
        self.assertEqual(gone, [])

    def test_filter_sectors_noise_does_not_flicker_cap(self):
        rng = np.random.default_rng(0)
        prev, raw_caps, f_caps = None, [], []
        for _ in range(100):
            d = 0.60 + rng.uniform(-0.02, 0.02)
            prev = clr.filter_sectors([(d, AWAY)], prev, SLOW, 0.05, 0.3, 0.5, 0.1)
            raw_caps.append(1.2 * (d - H))
            f_caps.append(1.2 * (prev[0][0] - H))
        self.assertLess(np.std(np.diff(f_caps)), 0.6 * np.std(np.diff(raw_caps)))
        self.assertLessEqual(max(f_caps), max(raw_caps) + 1e-12)   # never above the raw caps
        self.assertGreaterEqual(min(f_caps), min(raw_caps) - 1e-12)

    def test_transform_sectors_moves_with_vehicle(self):
        out = clr.transform_sectors([(0.6, AWAY)], (0.0, 0.0, 0.0), (0.1, 0.0, 0.0))
        self.assertAlmostEqual(out[0][0], 0.5)
        self.assertAlmostEqual(out[0][1][0], -1.0)

    def test_cap_displacement_only_where_velocity_cap_binds(self):
        sec = [(0.60, AWAY)]                                       # cap 1.2 * 0.2 = 0.24 m/s
        # 0.5 m/s toward: binds; displacement 0.4 ahead -> 0.24 * 0.1 = 0.024
        x, y = clr.cap_displacement_sectors((0.4, 0.3), (0.5, 0.0), sec, H, SLOW, 1.2, 0.1)
        self.assertAlmostEqual(x, 0.024)
        self.assertAlmostEqual(y, 0.3)                             # along the wall untouched
        # 0.2 m/s toward: does not bind, unchanged
        self.assertEqual(clr.cap_displacement_sectors((0.4, 0.3), (0.2, 0.0), sec, H, SLOW, 1.2,
                                                      0.1), (0.4, 0.3))


class RearBlindSpotTest(unittest.TestCase):
    """2026-11-18 rear: crop_scan_rear, RearMemory, rear_cap_sectors."""

    @staticmethod
    def wall_x(x, y0=-1.0, y1=1.0, n=81):
        y = np.linspace(y0, y1, n)
        return np.stack([np.full_like(y, x), y], axis=1)

    def test_crop_scan_rear_raises_band_only_behind(self):
        pts = np.array([[-0.7, 0.0, 0.20],     # behind, above 0.15: kept with rear top 0.30
                        [0.7, 0.0, 0.20],      # ahead, above 0.15: dropped
                        [-0.7, 0.0, 0.32],     # behind, above 0.30: dropped
                        [-0.3, -0.6, 0.20],    # 117 deg off the nose: rear
                        [-0.1, 0.6, 0.20],     # 99 deg: not rear
                        [-0.7, 0.0, 0.0]])     # in the normal band
        out = clr.crop_scan_rear(pts, math.radians(110), 0.30)
        self.assertEqual(sorted(map(tuple, np.round(out, 3))),
                         sorted([(-0.7, 0.0), (-0.3, -0.6), (-0.7, 0.0)]))
        # neutral: identical to crop_scan
        np.testing.assert_array_equal(clr.crop_scan_rear(pts, math.radians(110), 0.15),
                                      clr.crop_scan(pts))
        self.assertEqual(clr.crop_scan_rear(np.zeros((0, 3)), 2.0, 0.3).shape, (0, 2))

    def test_memory_holds_wall_seen_ahead_once_behind(self):
        m = clr.RearMemory(keep_s=20.0)
        m.update(self.wall_x(0.8), (0.0, 0.0, 0.0), 0.0)        # wall 0.8 m ahead (world x 0.8)
        self.assertGreater(m.size(), 20)
        # turned around (yaw pi): the wall is 0.8 m behind; live scan sees nothing there
        live = self.wall_x(1.5)[:0]
        pts = m.points_body((0.0, 0.0, math.pi), live, 1.0)
        self.assertGreater(pts.shape[0], 20)
        d, n = clr.nearest_obstacle(pts)
        self.assertAlmostEqual(d, 0.8, delta=0.03)
        self.assertGreater(n[0], 0.9)                             # push away = forward
        # not facing it: nothing from memory ahead (only the rear cone is served)
        self.assertEqual(m.points_body((0.0, 0.0, 0.0), live, 1.0).shape[0], 0)

    def test_memory_never_overrides_live_bins(self):
        m = clr.RearMemory(keep_s=20.0)
        m.update(self.wall_x(0.8), (0.0, 0.0, 0.0), 0.0)
        live = -self.wall_x(0.8)               # live sees the same wall behind: memory not needed
        self.assertEqual(m.points_body((0.0, 0.0, math.pi), live, 1.0).shape[0], 0)

    def test_memory_expires(self):
        m = clr.RearMemory(keep_s=20.0)
        m.update(self.wall_x(0.8), (0.0, 0.0, 0.0), 0.0)
        empty = np.zeros((0, 2))
        self.assertGreater(m.points_body((0.0, 0.0, math.pi), empty, 19.9).shape[0], 0)
        self.assertEqual(m.points_body((0.0, 0.0, math.pi), empty, 20.1).shape[0], 0)
        m.update(empty, (0.0, 0.0, math.pi), 20.1)
        self.assertEqual(m.size(), 0)

    def test_memory_cleared_when_seen_through(self):
        m = clr.RearMemory(keep_s=20.0)
        m.update(self.wall_x(0.8, -0.2, 0.2, 17), (0.0, 0.0, 0.0), 0.0)
        n0 = m.size()
        # the same bearings now return 1.6 m: the 0.8 m cells are free
        m.update(self.wall_x(1.6, -0.4, 0.4, 33), (0.0, 0.0, 0.0), 0.1)
        self.assertGreater(m.n_cleared, 0.8 * n0)
        far = m.xy[:, 0] > 1.2
        self.assertEqual(int((~far).sum()), 0)
        # a nearer live return (occluder) does not clear what is behind it
        m.update(self.wall_x(0.5, -0.4, 0.4, 33), (0.0, 0.0, 0.0), 0.2)
        self.assertGreater(int((m.xy[:, 0] > 1.2).sum()), 0)

    def test_memory_bounded_radius_and_size(self):
        m = clr.RearMemory(keep_s=20.0, radius_m=2.0, max_voxels=50)
        m.update(self.wall_x(1.0, -1.5, 1.5, 301), (0.0, 0.0, 0.0), 0.0)
        self.assertLessEqual(m.size(), 50)
        m = clr.RearMemory(keep_s=20.0, radius_m=2.0)
        m.update(self.wall_x(1.0), (0.0, 0.0, 0.0), 0.0)
        m.update(np.zeros((0, 2)), (-3.0, 0.0, 0.0), 0.1)          # moved 3 m away
        self.assertEqual(m.size(), 0)

    def test_memory_one_point_per_voxel(self):
        m = clr.RearMemory(keep_s=20.0, voxel_m=0.05)
        w = self.wall_x(0.8, -0.5, 0.5, 1001)                        # 1 mm spacing
        m.update(w, (0.0, 0.0, 0.0), 0.0)
        self.assertLessEqual(m.size(), 22)
        m.update(w, (0.0, 0.0, 0.0), 0.1)                           # re-observed: no growth
        self.assertLessEqual(m.size(), 22)
        self.assertTrue(np.all(m.t == 0.1))

    def test_memory_reset_and_off(self):
        m = clr.RearMemory(keep_s=20.0)
        m.update(self.wall_x(0.8), (0.0, 0.0, 0.0), 0.0)
        m.reset()
        self.assertEqual(m.size(), 0)
        m.keep_s = 0.0
        m.update(self.wall_x(0.8), (0.0, 0.0, 0.0), 0.0)
        self.assertEqual(m.size(), 0)
        m.keep_s = 20.0
        m.update(self.wall_x(0.8), None, 0.0)
        self.assertEqual(m.size(), 0)

    COS110 = math.cos(math.radians(110))

    def cap(self, vel, live=np.zeros((0, 2)), mem=np.zeros((0, 2))):
        return clr.rear_cap_sectors(vel, live, mem, 0.40, 0.85, 1.2, 0.25, self.COS110)

    def test_rear_cap_blind_backward_only(self):
        r = self.cap((-0.6, 0.0))
        self.assertEqual(len(r), 1)
        v = clr.cap_velocity_sectors((-0.6, 0.0), r, 0.40, 0.85, 1.2)
        self.assertAlmostEqual(v[0], -0.25, places=6)
        self.assertAlmostEqual(v[1], 0.0, places=6)
        v = clr.cap_velocity_sectors((-0.6, 0.3), self.cap((-0.6, 0.3)), 0.40, 0.85, 1.2)
        self.assertAlmostEqual(math.hypot(*v), 0.25, places=6)   # along the command direction
        self.assertEqual(self.cap((0.6, 0.0)), [])                # forward
        self.assertEqual(self.cap((0.0, 0.6)), [])                # sideways (90 deg)
        self.assertEqual(self.cap((-0.2, 0.6)), [])               # 108 deg: below the threshold
        self.assertEqual(self.cap((-0.2, 0.0)), [])               # already slow
        self.assertEqual(clr.rear_cap_sectors((-0.6, 0), [], [], 0.4, 0.85, 1.2, 0.0,
                                              self.COS110), [])    # off

    def test_rear_cap_not_when_seen_or_confirmed(self):
        behind = -self.wall_x(1.2, -0.2, 0.2, 9)                     # live in-band points 1.2 m behind
        self.assertEqual(self.cap((-0.6, 0.0), live=behind), [])
        mem_far = -self.wall_x(1.2, -0.2, 0.2, 9)
        self.assertEqual(self.cap((-0.6, 0.0), mem=mem_far), [])     # memory: wall beyond slow
        mem_near = -self.wall_x(0.7, -0.2, 0.2, 9)
        self.assertEqual(len(self.cap((-0.6, 0.0), mem=mem_near)), 1)
        # live points in another (side) sector do not count
        side = np.array([[0.0, 0.5], [0.05, 0.5], [0.1, 0.5]])
        self.assertEqual(len(self.cap((-0.6, 0.0), live=side)), 1)



class Ws2MechanismTest(unittest.TestCase):
    """2026-11-20 WS-2: wall-normal-only limits, C1 cap, normal-only PUSH/CLAMP, MAJOR-5 helpers."""
    H, SLOW, G = 0.40, 0.85, 1.2

    @staticmethod
    def wall_y(dist, half=1.5, n=121):
        """Flat wall at body y = -dist (right side), spanning x in [-half, half]."""
        xs = np.linspace(-half, half, n)
        return np.stack([xs, np.full_like(xs, -dist)], axis=1)

    # --- wall_normal_sectors -------------------------------------------------------------
    def test_wall_normal_sectors_flat_wall_gives_one_normal_entry(self):
        sec_old = clr.sector_obstacles(wall_x(0.55), self.SLOW)
        self.assertGreaterEqual(len(sec_old), 3)            # oblique radial entries
        sec = clr.wall_normal_sectors(wall_x(0.55), self.SLOW)
        self.assertEqual(len(sec), 1)
        d, n = sec[0]
        self.assertAlmostEqual(d, 0.55, places=6)
        self.assertAlmostEqual(n[0], -1.0, places=6)
        self.assertAlmostEqual(n[1], 0.0, places=6)

    def test_wall_normal_sectors_noisy_wall_never_farther_than_points(self):
        for seed in range(5):
            rng = np.random.default_rng(seed)
            pts = wall_x(0.55) + rng.uniform(-0.02, 0.02, (121, 2))
            sec = clr.wall_normal_sectors(pts, self.SLOW)
            dmin = float(np.hypot(pts[:, 0], pts[:, 1]).min())
            self.assertEqual(len(sec), 1, msg='seed %d' % seed)
            self.assertLessEqual(sec[0][0], dmin + 1e-9)
            self.assertGreater(-sec[0][1][0], math.cos(math.radians(3.0)))

    def test_wall_normal_sectors_corner_two_walls(self):
        xs = np.linspace(-1.5, 1.5, 121)
        pts = np.concatenate([wall_x(0.55), np.stack([xs, np.full_like(xs, 0.6)], axis=1)])
        sec = sorted(clr.wall_normal_sectors(pts, self.SLOW))
        self.assertEqual(len(sec), 2)
        self.assertAlmostEqual(sec[0][0], 0.55, places=6)
        np.testing.assert_allclose(sec[0][1], (-1.0, 0.0), atol=1e-6)
        self.assertAlmostEqual(sec[1][0], 0.60, places=6)
        np.testing.assert_allclose(sec[1][1], (0.0, -1.0), atol=1e-6)

    def test_wall_normal_sectors_keeps_wall_end_and_pillar_radial(self):
        # Wall end: the wall at x = 0.55 only for y > 0.3; the foot (0.55, 0) has no point, so
        # the entries stay radial, exactly as sector_obstacles gives them.
        we = wall_x(0.55)
        we = we[we[:, 1] > 0.3]
        self.assertEqual(clr.wall_normal_sectors(we, self.SLOW), clr.sector_obstacles(we, self.SLOW))
        # A small pillar next to a wall is kept as its own radial entry.
        pil = np.array([[0.30, -0.45], [0.31, -0.46], [0.30, -0.46]])
        sec = clr.wall_normal_sectors(np.concatenate([wall_x(0.55), pil]), self.SLOW)
        dp, npil = clr.nearest_obstacle(pil)
        self.assertTrue(any(abs(d - dp) < 1e-9 and np.allclose(n, npil) for d, n in sec))

    def test_wall_normal_sectors_fit_off_is_sector_obstacles(self):
        pts = wall_x(0.55)
        self.assertEqual(clr.wall_normal_sectors(pts, self.SLOW, fit_r=0.0),
                         clr.sector_obstacles(pts, self.SLOW))

    def test_transform_sectors_as_lines_keeps_wall_normal_when_flying_along(self):
        sec = [(0.55, (-1.0, 0.0))]                          # wall ahead (body x)
        moved = clr.transform_sectors(sec, (0.0, 0.0, 0.0), (0.0, 0.3, 0.0), as_lines=True)
        self.assertAlmostEqual(moved[0][0], 0.55, places=9)
        np.testing.assert_allclose(moved[0][1], (-1.0, 0.0), atol=1e-9)
        closer = clr.transform_sectors(sec, (0.0, 0.0, 0.0), (0.1, 0.0, 0.0), as_lines=True)
        self.assertAlmostEqual(closer[0][0], 0.45, places=9)
        turned = clr.transform_sectors(sec, (0.0, 0.0, 0.0), (0.0, 0.0, math.pi / 2), as_lines=True)
        np.testing.assert_allclose(turned[0][1], (0.0, 1.0), atol=1e-9)
        # The point model tilts the normal (the old behaviour, unchanged without as_lines).
        old = clr.transform_sectors(sec, (0.0, 0.0, 0.0), (0.0, 0.3, 0.0))
        self.assertGreater(abs(old[0][1][1]), 0.4)

    # --- C1 cap ----------------------------------------------------------------------------
    def test_cap_speed_is_c1_and_never_above_old_cap_inside_blend(self):
        H, S, G = self.H, self.SLOW, self.G
        f = lambda d: clr.cap_speed(d, H, S, G, 0.05, 0.20)
        self.assertEqual(f(0.40), 0.0)
        self.assertEqual(f(0.30), 0.0)
        self.assertEqual(f(0.85), float('inf'))
        ds = np.linspace(0.40, 0.849, 4000)
        v = np.array([f(d) for d in ds])
        dv = np.diff(v) / np.diff(ds)
        self.assertTrue(np.all(dv >= -1e-9))                  # monotone
        # C1 at the joints (hard_m, knee, start of the outer rise): left and right slopes agree
        h = 1e-6
        for d in (0.40, 0.45, 0.65):
            left = (f(d) - f(d - h)) / h
            right = (f(d + h) - f(d)) / h
            self.assertAlmostEqual(left, right, delta=1e-3, msg='d=%.2f' % d)
        self.assertAlmostEqual((f(0.40 + h) - f(0.40)) / h, 0.0, delta=1e-3)
        for d in (0.45, 0.5, 0.55, 0.6, 0.65):                # at or below slow_m - blend_m
            self.assertLessEqual(f(d), G * (d - H) + 1e-12)
        self.assertGreater(f(0.849), 10.0)                     # released before slow_m

    def test_cap_speed_blend_off_is_old_linear(self):
        for d in (0.41, 0.5, 0.7, 0.84):
            self.assertAlmostEqual(clr.cap_speed(d, self.H, self.SLOW, self.G, 0.0, 0.0),
                                   self.G * (d - self.H), places=12)

    def test_soft_limit_c1_bounded_monotone(self):
        cap, w = 0.3, 0.05
        vs = np.linspace(0.0, 0.6, 6001)
        out = np.array([clr.soft_limit(v, cap, w) for v in vs])
        self.assertTrue(np.all(out <= cap + 1e-12))
        self.assertTrue(np.all(out <= vs + 1e-12))
        self.assertTrue(np.all(np.diff(out) >= -1e-12))
        sl = np.diff(out) / np.diff(vs)
        self.assertLess(float(np.abs(np.diff(sl)).max()), 0.01)    # no slope jump
        self.assertEqual(clr.soft_limit(0.2, cap, w), 0.2)
        self.assertEqual(clr.soft_limit(0.4, cap, w), cap)
        self.assertEqual(clr.soft_limit(0.5, float('inf'), w), 0.5)
        self.assertEqual(clr.soft_limit(0.5, cap, 0.0), cap)

    def test_cap_velocity_smooth_only_wall_normal_component(self):
        n = (-1.0, 0.0)                                         # wall ahead at 0.5 m
        v = clr.cap_velocity_smooth((0.6, 0.45), 0.5, n, self.H, self.SLOW, self.G)
        self.assertAlmostEqual(v[1], 0.45, places=12)           # tangential untouched
        self.assertLessEqual(v[0], clr.cap_speed(0.5, self.H, self.SLOW, self.G) + 1e-12)
        self.assertEqual(clr.cap_velocity_smooth((-0.3, 0.2), 0.45, n, self.H, self.SLOW, self.G),
                         (-0.3, 0.2))                           # away: untouched

    def test_cap_velocity_smooth_continuous_across_slow_m(self):
        n = (-1.0, 0.0)
        prev = None
        for d in np.linspace(0.70, 0.90, 401):
            v = clr.cap_velocity_smooth((0.8, 0.0), d, n, self.H, self.SLOW, self.G)
            if prev is not None:
                self.assertLess(abs(v[0] - prev), 0.02, msg='d=%.4f' % d)
            prev = v[0]
        self.assertEqual(prev, 0.8)

    def test_flat_wall_tangential_flight_passes_with_normal_sectors(self):
        pts = wall_x(0.55)
        v = (0.0, 0.6)                                          # along the wall
        old = clr.cap_velocity_sectors(v, clr.sector_obstacles(pts, self.SLOW), self.H,
                                       self.SLOW, self.G)
        self.assertNotEqual(old, v)                             # old: oblique sectors limit it
        new = clr.cap_velocity_sectors_smooth(v, clr.wall_normal_sectors(pts, self.SLOW), self.H,
                                              self.SLOW, self.G)
        self.assertEqual(new, v)

    def test_cap_displacement_shape_continuous_and_full_when_unlimited(self):
        sec = [(0.55, (-1.0, 0.0))]
        shape = (0.05, 0.20, 0.05)
        cap = clr.cap_speed(0.55, self.H, self.SLOW, self.G, 0.05, 0.20)
        # well below the cap: displacement untouched
        self.assertEqual(clr.cap_displacement_sectors((0.3, 0.1), (cap - 0.06, 0.0), sec, self.H,
                                                      self.SLOW, self.G, 0.1, cap_shape=shape),
                         (0.3, 0.1))
        xs = [clr.cap_displacement_sectors((0.3, 0.1), (tw, 0.0), sec, self.H, self.SLOW, self.G,
                                           0.1, cap_shape=shape)
              for tw in np.linspace(cap - 0.06, cap + 0.3, 721)]
        x = np.array([p[0] for p in xs])
        self.assertLess(float(np.abs(np.diff(x)).max()), 0.005)   # no jump
        self.assertTrue(all(abs(p[1] - 0.1) < 1e-12 for p in xs))  # tangential kept
        self.assertLess(x[-1], 0.3)

    # --- normal-only PUSH / CLAMP -----------------------------------------------------------
    def test_clamp_normal_only_keeps_along_wall_part(self):
        pts = wall_x(0.60)
        walls = clr.wall_normal_sectors(pts, self.SLOW)
        old, _, c_old = clr.apply_clearance(pts, (0.4, 0.3), (0.0, 0.0), self.H, self.SLOW, self.G)
        new, _, c_new = clr.apply_clearance(pts, (0.4, 0.3), (0.0, 0.0), self.H, self.SLOW, self.G,
                                            walls=walls)
        self.assertEqual(c_old, clr.CODE_CLAMP)
        self.assertEqual(c_new, clr.CODE_CLAMP)
        self.assertLess(old[1], 0.3 - 0.05)                    # old: shortened, tangential lost
        self.assertAlmostEqual(new[1], 0.3, places=9)          # new: tangential kept
        self.assertLessEqual(new[0], 0.60 - self.H + 1e-9)
        _, cut = clr.clamp_segment(pts, new, self.H)
        self.assertFalse(cut)

    def test_push_normal_only_keeps_tangential_in_corner(self):
        # wall ahead at 0.35 (inside hard_m) and a left wall at 0.60: the old corner fallback is
        # the pure push (FUEL's along-wall part dropped); WS-2 keeps the part along the front wall.
        xs = np.linspace(-1.5, 1.5, 121)
        pts = np.concatenate([wall_x(0.35), np.stack([xs, np.full_like(xs, 0.60)], axis=1)])
        walls = clr.wall_normal_sectors(pts, self.SLOW)
        cmd = (0.2, 0.15)
        new, _, code = clr.apply_clearance(pts, cmd, (0.0, 0.0), self.H, self.SLOW, self.G,
                                           walls=walls)
        self.assertEqual(code, clr.CODE_PUSH)
        self.assertLessEqual(new[0], -(self.H - 0.35) + 1e-9)  # pushed out by >= hard - d
        self.assertAlmostEqual(new[1], 0.15, places=9)         # along-wall part kept
        self.assertLessEqual(new[1], 0.60 - self.H + 1e-9)     # within the left wall's clamp

    def test_push_normal_falls_back_when_segment_check_cuts(self):
        # A point right on the planner's path that no sector represents: the backstop rejects
        # the normal-only result and the old push is used.
        pts = np.concatenate([wall_x(0.35), np.array([[-0.05, 0.25]])])
        cmd = (0.0, 0.4)
        new, _, code = clr.apply_clearance(pts, cmd, (0.0, 0.0), self.H, self.SLOW, self.G,
                                           walls=[(0.35, (-1.0, 0.0))])
        old, _, _ = clr.apply_clearance(pts, cmd, (0.0, 0.0), self.H, self.SLOW, self.G)
        self.assertEqual(code, clr.CODE_PUSH)
        np.testing.assert_allclose(new, old)

    def test_limit_normal_and_push_normal_units(self):
        walls = [(0.6, (-1.0, 0.0)), (0.5, (0.0, -1.0))]       # front 0.6, left 0.5
        x, y = clr.limit_normal((0.5, 0.5), walls, 0.4)
        self.assertAlmostEqual(x, 0.2, places=12)
        self.assertAlmostEqual(y, 0.1, places=12)
        x, y = clr.limit_normal((-0.3, 0.05), walls, 0.4)      # away / within: unchanged
        self.assertEqual((x, y), (-0.3, 0.05))
        x, y = clr.push_normal((0.1, 0.3), [(0.35, (-1.0, 0.0)), (0.5, (0.0, -1.0))], 0.4, 0.4)
        self.assertAlmostEqual(x, -0.05, places=12)
        self.assertAlmostEqual(y, 0.1, places=12)

    def test_apply_clearance_ws2_off_is_unchanged(self):
        pts = np.concatenate([wall_x(0.35), self.wall_y(0.6)])
        for cmd in ((0.2, 0.15), (0.4, -0.3), (-0.2, 0.0)):
            a = clr.apply_clearance(pts, cmd, (0.5, 0.2), self.H, self.SLOW, self.G)
            b = clr.apply_clearance(pts, cmd, (0.5, 0.2), self.H, self.SLOW, self.G,
                                    cap_shape=None, walls=None)
            self.assertEqual(a, b)

    # --- brake inside hard_m ---------------------------------------------------------------
    def test_brake_in_stop_floor_only_inside_hard(self):
        sec = [(0.395, (-1.0, 0.0))]
        args = dict(t_lag=0.1, v_dead=0.15, dead_s_m=0.15, urgent_ttc=0.35)
        b0 = clr.brake_accel_smooth((0.0, 0.0), (0.004, 0.0), sec, 0.40, 2.0, 0.6, 1.2, **args)
        b1 = clr.brake_accel_smooth((0.0, 0.0), (0.004, 0.0), sec, 0.40, 2.0, 0.6, 1.2,
                                    in_stop_s=0.2, **args)
        self.assertLess(abs(b0[0]), 0.002)                      # mm/s creep: almost no brake
        self.assertAlmostEqual(b1[0], -0.004 / 0.2, places=9)
        out = [(0.45, (-1.0, 0.0))]                             # outside hard_m: unchanged
        self.assertEqual(
            clr.brake_accel_smooth((0.0, 0.0), (0.3, 0.0), out, 0.40, 2.0, 0.6, 1.2, **args),
            clr.brake_accel_smooth((0.0, 0.0), (0.3, 0.0), out, 0.40, 2.0, 0.6, 1.2,
                                   in_stop_s=0.2, **args))

    # --- MAJOR-5 helpers --------------------------------------------------------------------
    def test_unseen_dirs(self):
        self.assertEqual(len(clr.unseen_dirs(np.zeros((0, 2)))), 12)
        u = clr.unseen_dirs(wall_x(0.8, half=0.2, n=21))       # only the front bins seen
        self.assertEqual(len(u), 10)
        self.assertTrue(all(ux < 0.97 for ux, _ in u))         # no front direction listed
        self.assertTrue(any(ux < -0.95 for ux, _ in u))        # the rear is unseen

    def test_restrict_deviation(self):
        wall = [(-1.0, 0.0)]                                    # wall ahead (n_away = -x)
        self.assertEqual(clr.restrict_deviation((0.1, 0.2), wall, []), (0.0, 0.2))
        self.assertEqual(clr.restrict_deviation((-0.1, 0.2), wall, []), (-0.1, 0.2))
        rear = [(-1.0, 0.0)]                                     # unseen bin behind
        self.assertEqual(clr.restrict_deviation((-0.1, 0.2), [], rear), (0.0, 0.2))
        self.assertEqual(clr.restrict_deviation((0.1, -0.2), [], rear), (0.1, -0.2))
        # Unsatisfiable mix (every direction forbidden): the deviation is dropped.
        allu = clr.unseen_dirs(np.zeros((0, 2)))
        self.assertEqual(clr.restrict_deviation((0.1, 0.05), [], allu), (0.0, 0.0))
        # Property: the result never has a positive part toward a wall or unseen bin.
        rng = np.random.default_rng(4)
        for _ in range(300):
            dev = tuple(rng.uniform(-0.3, 0.3, 2))
            walls = [tuple(v / np.linalg.norm(v)) for v in rng.normal(size=(2, 2))]
            uns = [tuple(v / np.linalg.norm(v)) for v in rng.normal(size=(3, 2))]
            x, y = clr.restrict_deviation(dev, walls, uns)
            for n in walls:
                self.assertGreaterEqual(x * n[0] + y * n[1], -1e-9)
            for u in uns:
                self.assertLessEqual(x * u[0] + y * u[1], 1e-9)

    def test_blend_protective(self):
        n = [(-1.0, 0.0)]                                        # wall ahead
        # target further out (more -x): taken at once along the normal; tangential smoothed
        o = clr.blend_protective((0.0, 0.0), (-0.2, 0.2), 0.1, n)
        self.assertAlmostEqual(o[0], -0.2, places=12)
        self.assertAlmostEqual(o[1], 0.02, places=12)
        # release toward the wall: smoothed
        o = clr.blend_protective((-0.2, 0.0), (0.0, 0.0), 0.1, n)
        self.assertAlmostEqual(o[0], -0.18, places=12)
        # rate limit on the non-protective step
        o = clr.blend_protective((0.0, 0.0), (0.0, 1.0), 0.5, n, rate_max=0.01)
        self.assertAlmostEqual(math.hypot(*o), 0.01, places=12)


    # --- 2026-11-20 follow-up: fit margin --------------------------------------------------
    def test_wall_normal_sectors_fitted_flag(self):
        sec = clr.wall_normal_sectors(wall_x(0.55), self.SLOW, with_fitted=True)
        self.assertEqual(len(sec), 1)
        self.assertIs(sec[0][2], True)
        we = wall_x(0.55)
        we = we[we[:, 1] > 0.3]                                  # wall end: radial, not fitted
        self.assertTrue(all(f is False for _, _, f in
                            clr.wall_normal_sectors(we, self.SLOW, with_fitted=True)))
        self.assertTrue(all(f is False for _, _, f in
                            clr.wall_normal_sectors(wall_x(0.55), self.SLOW, fit_r=0.0,
                                                    with_fitted=True)))
        # the plain call is unchanged
        self.assertEqual(clr.wall_normal_sectors(wall_x(0.55), self.SLOW),
                         [(d, n) for d, n, _ in sec])

    BRAKE = dict(t_lag=0.1, v_dead=0.15, dead_s_m=0.15, cos0=0.17, cos1=0.5, urgent_ttc=0.35,
                 in_stop_s=0.2)

    def _brake(self, d_true, vn, m):
        sec = [(d_true - m, (-1.0, 0.0))]
        return clr.brake_accel_smooth((0.0, 0.0), (vn, 0.0), sec, self.H, 2.0, 0.6, 1.2,
                                      margins=[m], **self.BRAKE)

    def test_brake_margin_zero_or_none_is_unchanged(self):
        for d in (0.35, 0.42, 0.5, 0.7):
            for vn in (0.05, 0.3, 0.8):
                ref = clr.brake_accel_smooth((0.0, 0.0), (vn, 0.0), [(d, (-1.0, 0.0))], self.H,
                                             2.0, 0.6, 1.2, **self.BRAKE)
                self.assertEqual(ref, self._brake(d, vn, 0.0))
                self.assertEqual(ref, clr.brake_accel_smooth(
                    (0.0, 0.0), (vn, 0.0), [(d, (-1.0, 0.0))], self.H, 2.0, 0.6, 1.2,
                    margins=None, **self.BRAKE))

    def test_brake_margin_continuous_and_no_noise_brake_in_band(self):
        m = 0.12
        prev = None
        for d in np.linspace(0.45, 0.65, 401):                  # across hard_m + m = 0.52
            bx = self._brake(d, 0.35, m)[0]
            if prev is not None:
                self.assertLess(abs(bx - prev), 0.05, msg='d=%.4f' % d)
            prev = bx
        # in the margin band a noise-sized speed does not brake (true-distance dead band)
        self.assertEqual(self._brake(0.50, 0.05, m)[:2], (0.0, 0.0))
        # never weaker than the exact stop at the true hard_m
        for d in (0.43, 0.47, 0.51, 0.6):
            ref = clr.brake_accel_smooth((0.0, 0.0), (0.6, 0.0), [(d, (-1.0, 0.0))], self.H,
                                         2.0, 0.6, 1.2, **self.BRAKE)
            self.assertLessEqual(self._brake(d, 0.6, m)[0], ref[0] + 1e-12)
        # inside the true hard_m: the normal law on the true distance
        ref = clr.brake_accel_smooth((0.0, 0.0), (0.2, 0.0), [(0.38, (-1.0, 0.0))], self.H,
                                     2.0, 0.6, 1.2, **self.BRAKE)
        self.assertEqual(self._brake(0.38, 0.2, m), ref)


    # --- 2026-11-20 follow-up 2: round-B brake reach (shipped parameters) ------------------
    RB = dict(t_lag=0.10, v_dead=0.15, dead_s_m=0.15, cos0=0.17, cos1=0.5, urgent_ttc=0.35)

    def _rb(self, d, v, **kw):
        return clr.brake_accel_smooth((0.0, 0.0), v, [(d, (-1.0, 0.0))], self.H, 2.0, 0.6, 1.2,
                                      **dict(self.RB, **kw))

    def test_round_b_brake_off_far_from_walls(self):
        """Head-on (worst direction), round-B reach: no brake at d >= 0.70 m for v_n <= 0.50 m/s,
        at d >= 0.71 m for v_n <= 0.55 m/s and at d >= 0.76 m for v_n <= 0.60 m/s (the ramp
        starts at a stopping decel v^2 / 2 (d - hard - v t_lag) of a_on = 0.6 m/s^2)."""
        for d0, vmax in ((0.70, 0.50), (0.71, 0.55), (0.76, 0.60)):
            for d in np.arange(d0, 1.20, 0.005):
                for vn in np.linspace(0.0, vmax, 12):
                    self.assertEqual(self._rb(d, (vn, 0.0))[:2], (0.0, 0.0),
                                     msg='d=%.3f v=%.3f' % (d, vn))
        self.assertLess(self._rb(0.70, (0.6, 0.0))[0], 0.0)       # and it does act closer in

    def test_in_stop_floor_never_acts_outside_hard(self):
        for d in np.arange(0.401, 1.0, 0.01):
            for vn in (0.01, 0.05, 0.2, 0.6, 1.0):
                for vt in (0.0, 0.4):
                    self.assertEqual(self._rb(d, (vn, vt)), self._rb(d, (vn, vt), in_stop_s=0.2))


class BrakeTminTest(unittest.TestCase):
    """2026-11-21 jerk fix: stopping-distance floor v_n * t_min in clr.brake_accel_smooth."""
    ARGS = dict(BRAKE, in_stop_s=0.2)

    def b(self, d, v, acc=(0.0, 0.0), sectors=None, **kw):
        args = dict(self.ARGS)
        args.update(kw)
        sec = sectors if sectors is not None else [(d, AWAY)]
        return clr.brake_accel_smooth(acc, v, sec, H, AMAX, **args)

    def test_t_min_zero_is_the_old_law(self):
        for d in np.arange(0.30, 1.0, 0.007):
            for vn in (0.0, 0.02, 0.08, 0.15, 0.3, 0.6, 1.0):
                for vt in (0.0, 0.3):
                    self.assertEqual(self.b(d, (vn, vt)), self.b(d, (vn, vt), t_min=0.0),
                                     msg='d=%.3f v=%.2f' % (d, vn))

    def test_creep_at_the_hard_line_is_not_singular(self):
        """0.15 m/s 1.5 cm outside hard_m: the old law asks a_max (v^2 / 2 eps); with t_min 0.1
        at most v_n / (2 t_min) = 0.75 m/s^2, and still urgent (filter bypass kept)."""
        old = self.b(H + 0.015, (0.15, 0.0))
        new = self.b(H + 0.015, (0.15, 0.0), t_min=0.1)
        self.assertAlmostEqual(-old[0], AMAX, places=6)
        self.assertTrue(old[2] and new[2])
        self.assertAlmostEqual(-new[0], 0.15 / (2 * 0.1), places=6)

    def test_fast_approach_keeps_full_authority(self):
        """v_n >= 2 a_max t_min (0.4 m/s at t_min 0.1): unchanged, a_max near the hard line."""
        for vn in (0.4, 0.5, 0.8):
            for d in (H + 0.005, H + 0.03, H + 0.06, H - 0.02):
                old = self.b(d, (vn, 0.0))
                new = self.b(d, (vn, 0.0), t_min=0.1)
                self.assertAlmostEqual(old[0], new[0], places=9, msg='d=%.3f v=%.2f' % (d, vn))
                self.assertEqual(old[2], new[2])

    def test_never_more_than_old_and_bounded(self):
        """The floor only lowers a_req: brake(t_min) <= brake(0), and the toward-wall brake is
        <= max(v_n / 2 t_min, v_n / in_stop_s) wherever the floor binds."""
        for d in np.arange(0.30, 0.90, 0.005):
            for vn in np.linspace(0.01, 1.0, 34):
                old = -self.b(d, (vn, 0.0))[0]
                new = -self.b(d, (vn, 0.0), t_min=0.1)[0]
                self.assertLessEqual(new, old + 1e-12, msg='d=%.3f v=%.3f' % (d, vn))
                s = d - H
                if s - vn * BRAKE['t_lag'] <= vn * 0.1:
                    # v_n / (2 t_min) and v_n / in_stop_s are both 5 v_n here
                    self.assertLessEqual(new, vn / (2 * 0.1) + 1e-9)

    def test_inside_hard_in_stop_floor_unchanged(self):
        """Inside hard_m the in_stop_s floor (v_n / 0.2) still applies in full."""
        for d in (H - 0.01, H - 0.04):
            for vn in (0.02, 0.1, 0.2):
                new = -self.b(d, (vn, 0.0), t_min=0.1)[0]
                self.assertGreaterEqual(new, min(AMAX, vn / 0.2) - 1e-9)

    def test_stop_distance_bound(self):
        """Open-loop extra travel past the old law's stop point is <= 1 cm for t_min 0.1: the
        floored law stops a creep within v_n t_min, the old one within v_n^2 / 2 a_max."""
        worst = 0.0
        for vn in np.linspace(0.01, 0.6, 60):
            a_new = min(AMAX, vn / (2 * 0.1))
            extra = vn * vn / (2 * a_new) - vn * vn / (2 * AMAX)
            worst = max(worst, extra)
        self.assertLessEqual(worst, 0.0101)

    def test_continuous_in_distance_at_the_floor(self):
        prev = None
        for d in np.arange(H + 0.10, H - 0.05, -0.0005):
            b = -self.b(d, (0.15, 0.0), t_min=0.1)[0]
            if prev is not None:
                self.assertLess(abs(b - prev), 0.05, msg='d=%.4f' % d)
            prev = b



class StopFixTest(unittest.TestCase):
    """2026-11-22 stop fix: cap_displacement_stop (every wall < slow_m, stopping distance from the
    measured / feed-forward toward speed) and push_velocity (outward FF + damping on a PUSH)."""
    H, S, A, L = 0.40, 0.85, 0.5, 0.3
    FRONT = (1.0, 0.0)      # displacement / velocity straight ahead (body x)
    WALL_AHEAD = (-1.0, 0.0)   # n_away of a wall ahead

    def cap(self, cmd, sectors, vm=None, vff=(0.0, 0.0), margin=0.0):
        return clr.cap_displacement_stop(cmd, sectors, vm, vff, self.H, self.S, self.A, self.L,
                                         margin)

    def test_stop_distance(self):
        self.assertEqual(clr.stop_distance(0.0, 0.5, 0.3), 0.0)
        self.assertAlmostEqual(clr.stop_distance(0.2, 0.5, 0.3), 0.06 + 0.04)
        self.assertAlmostEqual(clr.stop_distance(-0.3, 0.5, 0.3), 0.0)    # moving away
        self.assertAlmostEqual(clr.stop_distance(0.2, 0.0, 0.3), 0.06)    # no decel term

    def test_zero_feed_forward_still_limited(self):
        """The 22 Nov gap: FUEL hover point 0.9 m ahead, zero velocity, wall ahead at 0.67 m.
        cap_displacement_sectors leaves it alone (only the clamp binds, at hard_m); the stop cap
        limits it by the measured approach speed."""
        sec = [(0.67, self.WALL_AHEAD)]
        old = clr.cap_displacement_sectors((0.9, 0.0), (0.0, 0.0), sec, self.H, self.S, 1.2, 0.1,
                                           cap_shape=(0.05, 0.2, 0.05))
        self.assertAlmostEqual(old[0], 0.9)                          # untouched before
        at_rest = self.cap((0.9, 0.0), sec, vm=(0.0, 0.0))
        self.assertAlmostEqual(at_rest[0], 0.67 - self.H)            # = the clamp, at hard_m
        moving = self.cap((0.9, 0.0), sec, vm=(0.25, 0.0))
        self.assertAlmostEqual(moving[0], 0.67 - self.H - (0.25 * 0.3 + 0.25 ** 2 / 1.0))
        fast = self.cap((0.9, 0.0), sec, vm=(0.6, 0.0))
        self.assertAlmostEqual(fast[0], 0.0)                         # no toward displacement

    def test_feed_forward_speed_counts_too(self):
        sec = [(0.67, self.WALL_AHEAD)]
        a = self.cap((0.9, 0.0), sec, vm=(0.0, 0.0), vff=(0.25, 0.0))
        b = self.cap((0.9, 0.0), sec, vm=(0.25, 0.0))
        self.assertAlmostEqual(a[0], b[0])
        c = self.cap((0.9, 0.0), sec, vm=None, vff=(0.0, 0.0))       # measured unknown
        self.assertAlmostEqual(c[0], 0.67 - self.H)

    def test_every_sector_not_only_the_nearest(self):
        """Corner of run 20261122_172240: nearest wall on the side (0.58 m), the wall that is hit
        ahead (0.67 m). The wall ahead is limited although it is not the nearest."""
        sec = [(0.58, (0.0, -1.0)), (0.67, self.WALL_AHEAD)]
        out = self.cap((0.9, 0.0), sec, vm=(0.2, 0.0))
        self.assertAlmostEqual(out[0], 0.67 - self.H - (0.2 * 0.3 + 0.04))
        self.assertAlmostEqual(out[1], 0.0)
        # into the corner: both walls limited
        out = self.cap((0.9, 0.5), sec, vm=(0.0, 0.0))
        self.assertLessEqual(out[0], 0.67 - self.H + 1e-9)
        self.assertLessEqual(out[1], 0.58 - self.H + 1e-9)

    def test_along_and_away_untouched_and_far_walls_ignored(self):
        sec = [(0.50, (0.0, -1.0))]                                   # wall on the left
        self.assertEqual(self.cap((0.4, 0.0), sec, vm=(0.5, 0.0)), (0.4, 0.0))   # along
        self.assertEqual(self.cap((0.0, -0.3), sec, vm=(0.0, 0.3)), (0.0, -0.3))  # away
        self.assertEqual(self.cap((0.9, 0.0), [(0.86, self.WALL_AHEAD)], vm=(0.5, 0.0)),
                         (0.9, 0.0))                                  # beyond slow_m
        self.assertEqual(self.cap((0.9, 0.0), [(0.6, None)], vm=(0.5, 0.0)), (0.9, 0.0))

    def test_door_jambs_do_not_block_passage(self):
        """1.0 m door, centred: jambs 0.5 m each side. Motion through the door is along both jamb
        normals, so neither the through-displacement nor the speed changes it."""
        sec = [(0.5, (0.0, -1.0)), (0.5, (0.0, 1.0))]
        self.assertEqual(self.cap((0.5, 0.0), sec, vm=(0.5, 0.0)), (0.5, 0.0))
        # 3 cm off centre, drifting 0.05 m/s toward one jamb: only a small lateral limit
        sec = [(0.47, (0.0, -1.0)), (0.53, (0.0, 1.0))]
        out = self.cap((0.5, 0.1), sec, vm=(0.5, 0.05))
        self.assertAlmostEqual(out[0], 0.5)
        self.assertAlmostEqual(out[1], 0.47 - self.H - (0.05 * 0.3 + 0.0025))

    def test_margin(self):
        out = self.cap((0.9, 0.0), [(0.67, self.WALL_AHEAD)], vm=(0.0, 0.0), margin=0.05)
        self.assertAlmostEqual(out[0], 0.67 - self.H - 0.05)

    def test_push_velocity_outward_and_damping(self):
        n = (-1.0, 0.0)                                               # wall ahead, inside hard_m
        v = clr.push_velocity((0.0, 0.0), [(0.30, n)], 0.40, 1.2, 0.5, 0.3, (0.1, 0.0))
        self.assertAlmostEqual(v[0], -(1.2 * 0.10 + 0.5 * 0.1))      # outward 0.17 m/s
        self.assertAlmostEqual(v[1], 0.0)
        v = clr.push_velocity((0.0, 0.0), [(0.10, n)], 0.40, 1.2, 0.5, 0.3, (0.3, 0.0))
        self.assertAlmostEqual(v[0], -0.3)                           # capped
        # along-wall FF kept, larger outward FF kept, walls outside r_push ignored
        v = clr.push_velocity((0.0, 0.4), [(0.30, n)], 0.40, 1.2, 0.5, 0.3, None)
        self.assertAlmostEqual(v[1], 0.4)
        self.assertAlmostEqual(v[0], -0.12)
        self.assertEqual(clr.push_velocity((-0.5, 0.0), [(0.30, n)], 0.40, 1.2, 0.5, 0.3, None),
                         (-0.5, 0.0))
        self.assertEqual(clr.push_velocity((0.2, 0.0), [(0.45, n)], 0.40, 1.2, 0.5, 0.3, None),
                         (0.2, 0.0))
        # continuous at r_push (no step when the push starts)
        v = clr.push_velocity((0.0, 0.0), [(0.3999, n)], 0.40, 1.2, 0.5, 0.3, None)
        self.assertLess(abs(v[0]), 1e-3)

    def test_push_velocity_corner(self):
        walls = [(0.30, (-1.0, 0.0)), (0.35, (0.0, -1.0))]
        v = clr.push_velocity((0.0, 0.0), walls, 0.40, 1.2, 0.5, 0.3, None)
        self.assertAlmostEqual(v[0], -0.12)
        self.assertAlmostEqual(v[1], -0.06)

class CenterOnBaseGeometryTest(unittest.TestCase):
    """2026-11-25 centre (flight_envelope_guard clearance_center_on_base): the guard adds the
    horizontal body offset b (odometry body in base_link, same axes) to body-frame points, so the
    helpers here measure from base_link. Pure geometry checks of that shift."""
    B = np.array([0.08, 0.0])

    @staticmethod
    def line(kind, d):
        s = np.linspace(-1.0, 1.0, 81)
        if kind == 'front':
            return np.stack([np.full_like(s, d), s], 1)
        if kind == 'rear':
            return np.stack([np.full_like(s, -d), s], 1)
        return np.stack([s, np.full_like(s, d)], 1)

    def test_rear_closer_front_farther_side_same(self):
        d, n = clr.nearest_obstacle(self.line('rear', 0.40) + self.B)
        self.assertAlmostEqual(d, 0.32, places=6)
        self.assertAlmostEqual(n[0], 1.0, places=6)
        self.assertAlmostEqual(clr.nearest_obstacle(self.line('front', 0.40) + self.B)[0], 0.48, places=6)
        self.assertAlmostEqual(clr.nearest_obstacle(self.line('left', 0.40) + self.B)[0], 0.40, places=3)

    def test_rear_wall_pushes_after_shift_only(self):
        pts = self.line('rear', 0.40)
        _, _, code = clr.apply_clearance(pts, (0.0, 0.0), (0.0, 0.0), r_hard=0.40, r_slow=0.85)
        self.assertIsNone(code)
        cmd, _, code = clr.apply_clearance(pts + self.B, (0.0, 0.0), (0.0, 0.0), r_hard=0.40, r_slow=0.85)
        self.assertEqual(code, clr.CODE_PUSH)
        self.assertGreater(cmd[0], 0.0)

    def test_sectors_shift_with_the_origin(self):
        sec = clr.sector_obstacles(np.concatenate([self.line('rear', 0.5), self.line('front', 0.7)]) + self.B, 0.85)
        rear = [d for d, n in sec if n[0] > 0.0]          # n_away forward = wall behind
        front = [d for d, n in sec if n[0] < 0.0]
        self.assertAlmostEqual(min(rear), 0.42, places=3)  # 0.50 - 0.08
        self.assertAlmostEqual(min(front), 0.78, places=3)  # 0.70 + 0.08

    def test_base_pose_carries_shifted_points_like_body_pose(self):
        # Points carried between two scans (transform_points / transform_sectors) in the shifted
        # frame need the base_link pose: body pose - R(yaw) b (the guard's _clr_pose_c).
        b = np.array([0.08014, 0.02329])

        def base(p):
            c, s = math.cos(p[2]), math.sin(p[2])
            return (p[0] - (c * b[0] - s * b[1]), p[1] - (s * b[0] + c * b[1]), p[2])
        p0, p1 = (0.3, -0.2, 0.4), (0.5, 0.1, 0.9)
        pts = np.array([[-0.4, 0.1], [0.6, -0.3], [0.0, 0.5]])
        body_then_shift = clr.transform_points(pts, p0, p1) + b
        shift_then_base = clr.transform_points(pts + b, base(p0), base(p1))
        np.testing.assert_allclose(shift_then_base, body_then_shift, atol=1e-12)
        # the body pose would be wrong by |b| x yaw change
        wrong = clr.transform_points(pts + b, p0, p1)
        self.assertGreater(float(np.abs(wrong - body_then_shift).max()), 0.01)


class ScanClosureTest(unittest.TestCase):
    """2026-11-28 strike fix F3: scanned closing rate per wall and the push / brake helpers."""
    N_W = (1.0, 0.0)                    # wall on the world -x side: away = +x

    def feed(self, trk, ds, t0=0.0, dt=0.1, n=None):
        for i, d in enumerate(ds):
            trk.update(t0 + i * dt, [(d, n or self.N_W)])

    def test_rate_of_linear_closing(self):
        trk = clr.ClosureTracker(window_s=0.5)
        self.feed(trk, [0.40 - 0.2 * 0.1 * i for i in range(8)])   # closing at 0.2 m/s
        self.assertAlmostEqual(trk.closing_rate(self.N_W), 0.2, places=6)
        trk2 = clr.ClosureTracker(window_s=0.5)
        self.feed(trk2, [0.30 + 0.1 * 0.1 * i for i in range(8)])  # opening at 0.1 m/s
        self.assertAlmostEqual(trk2.closing_rate(self.N_W), -0.1, places=6)

    def test_fresh_track_not_trusted(self):
        trk = clr.ClosureTracker(window_s=0.5, min_n=4)
        self.feed(trk, [0.40, 0.39, 0.38])                          # 3 samples, 0.2 s
        self.assertIsNone(trk.closing_rate(self.N_W))
        trk.update(0.3, [(0.37, self.N_W)])                          # 4 samples spanning 0.3 s
        self.assertAlmostEqual(trk.closing_rate(self.N_W), 0.1, places=6)
        self.assertIsNone(trk.closing_rate((-1.0, 0.0)))             # no track that way
        self.assertIsNone(trk.rate_of(None))

    def test_same_stamp_deduped_and_window_trimmed(self):
        trk = clr.ClosureTracker(window_s=0.5)
        self.feed(trk, [0.40 - 0.01 * i for i in range(10)])
        n = len(trk.tracks[0]['samples'])
        trk.update(0.9, [(0.10, self.N_W)])                          # same stamp again: ignored
        self.assertEqual(len(trk.tracks[0]['samples']), n)
        self.assertLessEqual(trk.tracks[0]['samples'][-1][0] - trk.tracks[0]['samples'][0][0],
                             0.5 + 1e-9)

    def test_jump_restarts_track_and_drops_escalation(self):
        trk = clr.ClosureTracker(window_s=0.5, jump_m=0.08)
        self.feed(trk, [0.40, 0.39, 0.38, 0.37, 0.36])
        trk.tracks[0]['esc'] = 0.2
        trk.update(0.5, [(0.60, self.N_W)])                          # another wall took the sector
        self.assertEqual(len(trk.tracks[0]['samples']), 1)
        self.assertEqual(trk.tracks[0]['esc'], 0.0)
        self.assertIsNone(trk.closing_rate(self.N_W))

    def test_lost_track_dropped_and_reset(self):
        trk = clr.ClosureTracker(window_s=0.5, lost_s=0.35)
        self.feed(trk, [0.40, 0.39, 0.38, 0.37, 0.36])
        trk.update(0.9, [(0.80, (0.0, 1.0))])                        # x wall unseen for 0.5 s
        self.assertIsNone(trk.track_for(self.N_W))
        self.assertIsNotNone(trk.track_for((0.0, 1.0)))
        trk.reset()
        self.assertEqual(trk.tracks, [])
        self.assertIsNone(trk.last_t)

    def test_one_wall_from_several_entries_uses_min_and_matches_normals(self):
        trk = clr.ClosureTracker(window_s=0.5, match_cos=0.866)
        c30 = (math.cos(math.radians(20)), math.sin(math.radians(20)))
        for i in range(6):
            d = 0.40 - 0.03 * i
            trk.update(0.1 * i, [(d + 0.05, c30), (d, self.N_W), (0.9, (0.0, -1.0)),
                                 (0.5, None), (float('inf'), (-1.0, 0.0))])
        self.assertEqual(len(trk.tracks), 2)                         # x wall (2 entries) + y wall
        self.assertAlmostEqual(trk.tracks[0]['samples'][-1][1], 0.25, places=9)
        self.assertAlmostEqual(trk.closing_rate(c30), 0.3, places=6)   # 20 deg off: same track

    def test_push_velocity_scan_opposing_walls_no_push_toward_nearer(self):
        A, B = (0.35, (1.0, 0.0)), (0.38, (-1.0, 0.0))
        for walls, esc in (([A, B], [0.6, 0.6]), ([B, A], [0.6, 0.6])):
            out = clr.push_velocity_scan((0.0, 0.0), walls, 0.45, 1.2, 0.5, 0.3, None,
                                         [None, None], esc, 0.6)
            self.assertGreaterEqual(out[0], 0.0)
        # single wall unchanged: need = min(0.3, 1.2*0.10) + 0.6 capped at 0.6 -> scaled by 1
        out = clr.push_velocity_scan((0.0, 0.0), [A], 0.45, 1.2, 0.5, 0.3, None, [None], [0.6], 0.6)
        self.assertAlmostEqual(out[0], 0.6, places=9)

    def test_push_velocity_scan_escalation_fades_to_zero_at_r_push(self):
        n = (1.0, 0.0)
        o = [clr.push_velocity_scan((0.0, 0.0), [(d, n)], 0.45, 1.2, 0.5, 0.3, None, [None],
                                    [0.3], 0.6)[0] for d in (0.449, 0.43, 0.40)]
        self.assertLess(o[0], 1.2 * 0.001 + 0.01)
        self.assertLess(o[0], o[1])
        self.assertLess(o[1], o[2])

    def test_tracker_window_below_lost_s_keeps_last_sample(self):
        trk = clr.ClosureTracker(window_s=0.2, lost_s=0.35)
        for i in range(10):
            trk.update(i * 0.3, [(0.3, self.N_W)])
        self.assertEqual(len(trk.tracks), 1)

    def test_push_velocity_scan_equals_push_velocity_without_scan(self):
        walls = [(0.30, (1.0, 0.0)), (0.35, (0.0, 1.0)), (0.50, (-1.0, 0.0)), (0.2, None)]
        for vm in (None, (-0.2, 0.1), (0.3, -0.4)):
            for v in ((0.0, 0.0), (0.4, -0.2), (-0.3, 0.3)):
                ref = clr.push_velocity(v, walls, 0.40, 1.2, 0.5, 0.3, vm)
                out = clr.push_velocity_scan(v, walls, 0.40, 1.2, 0.5, 0.3, vm,
                                             [None] * 4, [0.0] * 4, 0.6)
                self.assertEqual(out, ref)

    def test_push_velocity_scan_uses_scanned_closing_and_escalation(self):
        n = (1.0, 0.0)
        # EKF says moving away at 0.3 m/s: push_velocity damps nothing (toward speed 0).
        ref = clr.push_velocity((0.0, 0.0), [(0.30, n)], 0.40, 1.2, 0.5, 0.3, (0.3, 0.0))
        self.assertAlmostEqual(ref[0], 1.2 * 0.10, places=9)
        # scanned closing 0.1 m/s: the damping term uses it
        out = clr.push_velocity_scan((0.0, 0.0), [(0.30, n)], 0.40, 1.2, 0.5, 0.3, (0.3, 0.0),
                                     [0.1], [0.0], 0.6)
        self.assertAlmostEqual(out[0], 1.2 * 0.10 + 0.5 * 0.1, places=9)
        # a measured toward speed larger than the scanned one is kept
        out = clr.push_velocity_scan((0.0, 0.0), [(0.30, n)], 0.40, 1.2, 0.5, 0.3, (-0.2, 0.0),
                                     [0.1], [0.0], 0.6)
        self.assertAlmostEqual(out[0], 1.2 * 0.10 + 0.5 * 0.2, places=9)
        # escalation on top of the v_max-capped need, total capped at v_max_scan
        out = clr.push_velocity_scan((0.0, 0.0), [(0.30, n)], 0.40, 1.2, 0.5, 0.3, None,
                                     [0.5], [0.2], 0.6)
        self.assertAlmostEqual(out[0], 0.3 + 0.2, places=9)
        out = clr.push_velocity_scan((0.0, 0.0), [(0.30, n)], 0.40, 1.2, 0.5, 0.3, None,
                                     [0.5], [0.5], 0.6)
        self.assertAlmostEqual(out[0], 0.6, places=9)
        # along-wall FUEL part kept; a wall outside r_push untouched
        out = clr.push_velocity_scan((0.0, 0.4), [(0.45, n)], 0.40, 1.2, 0.5, 0.3, None,
                                     [0.5], [0.5], 0.6)
        self.assertEqual(out, (0.0, 0.4))

    def test_raise_toward_speed(self):
        n = (1.0, 0.0)
        self.assertEqual(clr.raise_toward_speed((0.3, 0.2), [(0.3, n)], [None]), (0.3, 0.2))
        out = clr.raise_toward_speed((0.3, 0.2), [(0.3, n)], [0.1])      # EKF away, scan closing
        self.assertAlmostEqual(clr.toward_speed(out, n), 0.1, places=9)
        self.assertAlmostEqual(out[1], 0.2, places=9)
        out = clr.raise_toward_speed((-0.3, 0.0), [(0.3, n)], [0.1])     # measured larger: kept
        self.assertEqual(out, (-0.3, 0.0))
        out = clr.raise_toward_speed(None, [(0.3, n), (0.3, None)], [0.2, 0.5])
        self.assertAlmostEqual(out[0], -0.2, places=9)



class SqueezeLimitTest(unittest.TestCase):
    """2026-12-04 squeeze fix: clr.squeeze_limit caps the brake toward an opposite wall."""
    N, S = (0.0, -1.0), (0.0, 1.0)          # n_away of a wall to the north / to the south

    def test_opposite_wall_at_hard_line_no_velocity(self):
        walls = [(0.30, self.N), (0.40, self.S)]
        ax, ay, rem = clr.squeeze_limit((0.3, -1.0), walls, 0.65, 0.40)
        self.assertAlmostEqual(ay, 0.0, places=12)       # toward the south wall: removed
        self.assertAlmostEqual(ax, 0.3, places=12)       # along both walls: kept
        self.assertAlmostEqual(rem, 1.0, places=12)

    def test_genuine_fast_approach_keeps_its_brake(self):
        # moving north (toward the north wall) at 1.0 m/s: (1.0 - 0.15) / 0.25 = 3.4 >= |brake|
        walls = [(0.38, self.N), (0.45, self.S)]
        self.assertEqual(clr.squeeze_limit((0.0, -2.0), walls, 0.65, 0.40, (0.0, 1.0))[:2],
                         (0.0, -2.0))
        # 0.5 m/s: cap (0.5 - 0.15) / 0.25 = 1.4 of a 2.0 brake
        ax, ay, _ = clr.squeeze_limit((0.0, -2.0), walls, 0.65, 0.40, (0.0, 0.5))
        self.assertAlmostEqual(ay, -1.4, places=9)

    def test_false_small_closing_speed_cannot_push_into_the_other_wall(self):
        # run 20261204_070157: measured 0.2 m/s toward the corner, other wall at 0.42 m
        walls = [(0.30, self.N), (0.42, self.S)]
        ax, ay, _ = clr.squeeze_limit((0.0, -1.17), walls, 0.65, 0.40, (0.0, 0.2))
        # cap = max(0.08 * 1.17, (0.2 - 0.15) / 0.25) = 0.2
        self.assertAlmostEqual(ay, -0.2, places=9)

    def test_distance_scaling(self):
        ax, ay, _ = clr.squeeze_limit((0.0, -1.0), [(0.60, self.S)], 0.65, 0.40)
        self.assertAlmostEqual(ay, -0.8, places=9)       # k = (0.60 - 0.40) / 0.25

    def test_far_off_and_none_unchanged(self):
        self.assertEqual(clr.squeeze_limit((0.0, -1.0), [(0.80, self.S)], 0.65, 0.40)[:2],
                         (0.0, -1.0))
        self.assertEqual(clr.squeeze_limit((0.0, 1.0), [(0.40, self.S)], 0.65, 0.40)[:2],
                         (0.0, 1.0))                     # away from it
        self.assertEqual(clr.squeeze_limit((0.0, -1.0), [(0.40, self.S)], 0.0, 0.40)[:2],
                         (0.0, -1.0))                    # off
        self.assertEqual(clr.squeeze_limit((0.2, -0.5), [(0.40, None)], 0.65, 0.40)[:2],
                         (0.2, -0.5))

    def test_corner_two_passes(self):
        n1 = (1.0, 0.0)
        n2 = (math.sqrt(0.5), math.sqrt(0.5))
        ax, ay, _ = clr.squeeze_limit((-1.0, -1.0), [(0.40, n1), (0.40, n2)], 0.65, 0.40)
        self.assertGreaterEqual(ax * n1[0] + ay * n1[1], -1e-9)
        self.assertGreaterEqual(ax * n2[0] + ay * n2[1], -1e-9)

if __name__ == '__main__':
    unittest.main()
