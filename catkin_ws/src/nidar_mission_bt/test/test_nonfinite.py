#!/usr/bin/env python3
"""2026-11-22: non-finite FAST-LIO odometry = localisation lost at once (not after the 1.5 s stale timeout)."""
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
sys.path.insert(0, os.path.dirname(__file__))
import test_active as TA  # noqa: E402  (module import: its TestCases are not re-run here)

NAN = float('nan')


class TestNonFiniteOdom(unittest.TestCase, TA._Helpers):
    airborne = TA.TestHardening.airborne
    go = TA.TestHardening.go

    def test_cache_rejects_nonfinite(self):
        s = self.airborne()
        t0, pose0 = s.c.odom_t, s.c._lio_now
        s.c.on_odom(s.t + 0.05, NAN, 1.0, 0.0, s.t + 0.05)
        self.assertEqual(s.c.odom_t, t0)                 # not fresh odometry
        self.assertEqual(s.c._lio_now, pose0)            # NaN never becomes the pose
        self.assertEqual(s.c.odom_nonfinite_n, 1)
        s.c.on_odom(s.t + 0.1, 1.0, 1.0, float('inf'))
        self.assertEqual(s.c.odom_nonfinite_n, 2)

    def test_one_nan_message_airborne_latches_at_once(self):
        s = self.airborne()
        self.assertIsNone(s.ctx.safety_reason)
        s.c.on_odom_nonfinite(s.t)
        self.go(s, 0.1)                                  # two ticks, odometry otherwise fine
        self.assertIn('non-finite', s.ctx.safety_reason or '')
        self.assertTrue(s.ctx.safety_reason.startswith('localisation lost'))
        self.assertEqual(s.ctx.phase, 'LAND')

    def test_old_nan_on_ground_does_not_latch_later(self):
        s = self.airborne()
        s.c.on_odom_nonfinite(s.t - 5.0)                 # long ago (older than odom_timeout_s)
        self.go(s, 0.5)
        self.assertIsNone(s.ctx.safety_reason)


if __name__ == '__main__':
    unittest.main()
