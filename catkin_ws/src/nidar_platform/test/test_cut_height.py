#!/usr/bin/env python3
"""relay_odometry.CutHeight: the height PX4 lands on after the vision cut (run 20261023_085615)."""
import importlib.util
import os
import unittest

_p = os.path.join(os.path.dirname(__file__), '..', 'scripts', 'relay_odometry.py')
_spec = importlib.util.spec_from_file_location('relay_odometry', _p)
relay = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(relay)


class Flight(object):
    """10 Hz vision, 50 Hz range. Vision z = range height + 0.2 (frame offset) while healthy."""

    def __init__(self):
        self.ch = relay.CutHeight()
        self.t = 0.0
        self.out = []

    def fly(self, seconds, range_m, z_vision, cut=False, glitch=None):
        for _ in range(int(round(seconds * 10))):
            for k in range(5):
                r = range_m(self.t) if callable(range_m) else range_m
                if glitch is not None and glitch(self.t + 0.02 * k):
                    r = 0.15
                self.ch.on_range(self.t + 0.02 * k, r)
            self.t += 0.1
            zv = z_vision(self.t) if callable(z_vision) else z_vision
            self.out.append(self.ch.update(self.t, zv, 0.0, 0.0, cut))
        return self.out[-1]


class TestCutHeight(unittest.TestCase):
    def test_passes_fastlio_z_through_before_the_cut(self):
        f = Flight()
        self.assertAlmostEqual(f.fly(5, 1.0, 1.2), 1.2)
        self.assertAlmostEqual(f.fly(1, 0.6, 1.2), 1.2, msg='uncut: FAST-LIO z, whatever the range')

    def test_after_the_cut_follows_the_range_not_a_frozen_fastlio(self):
        """Run 7: FAST-LIO held 0.82 m while the vehicle sank; the range saw it."""
        f = Flight()
        f.fly(15, 1.0, 1.2)
        z = f.fly(3, 0.5, 1.2, cut=True)               # sank 0.5 m, FAST-LIO frozen at 1.2
        self.assertAlmostEqual(z, 0.7, places=2)        # 0.5 + offset 0.2
        self.assertAlmostEqual(f.ch.offset, 0.2, places=6)

    def test_switch_is_ramped_and_rate_limited(self):
        f = Flight()
        f.fly(15, 1.0, 1.2)
        n = len(f.out)
        z = f.fly(2, 0.4, 2.0, cut=True)                # FAST-LIO steps 0.8 m up AT the cut, range 0.6 m down
        self.assertAlmostEqual(z, 0.6, places=2, msg='FAST-LIO ignored after the cut')
        steps = [abs(b - a) for a, b in zip(f.out[n - 1:], f.out[n:])]
        self.assertLessEqual(max(steps), 0.1 + 1e-9, 'no step: <= 1.0 m/s at 10 Hz')

    def test_single_glitch_is_ignored(self):
        f = Flight()
        f.fly(15, 1.0, 1.2)
        f.fly(2, 1.0, 1.2, cut=True)
        n = len(f.out)
        f.fly(2, 1.0, 1.2, cut=True, glitch=lambda t: abs(t - 17.5) < 0.03)
        self.assertLess(max(abs(z - 1.2) for z in f.out[n:]), 0.02)

    def test_obstacle_under_the_vehicle_moves_height_slowly(self):
        f = Flight()
        f.fly(15, 1.0, 1.2)
        f.fly(2, 1.0, 1.2, cut=True)
        n = len(f.out)
        f.fly(0.4, 0.45, 1.2, cut=True)                 # 0.4 s over a 0.55 m survivor
        self.assertGreater(min(f.out[n:]), 1.2 - 0.45, 'at most rate x time')

    def test_descent_is_followed(self):
        f = Flight()
        f.fly(15, 1.0, 1.2)
        start = f.t
        z = f.fly(2.5, lambda t: max(0.15, 1.0 - 0.4 * (t - start)), 1.2, cut=True)
        self.assertAlmostEqual(z, 0.15 + 0.2, delta=0.12)

    def test_stale_range_holds_the_last_height(self):
        f = Flight()
        f.fly(15, 1.0, 1.2)
        z0 = f.fly(2, 0.8, 1.2, cut=True)
        f.ch.ranges.clear()
        self.assertAlmostEqual(f.fly(1, 35.0, 3.0, cut=True), z0, msg='out of band: hold')

    def test_no_calibration_keeps_fastlio(self):
        f = Flight()
        f.fly(1, 1.0, 1.2)                              # 10 samples < min_samples
        self.assertAlmostEqual(f.fly(1, 0.5, 1.3, cut=True), 1.3)


if __name__ == '__main__':
    unittest.main()
