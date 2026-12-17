#!/usr/bin/env python3
"""relay_odometry.VisionGate: rejected samples must not become the reference."""
import importlib.util
import os
import unittest

_p = os.path.join(os.path.dirname(__file__), '..', 'scripts', 'relay_odometry.py')
_spec = importlib.util.spec_from_file_location('relay_odometry', _p)
relay = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(relay)


def feed(g, t, x, y=0.0, z=1.0):
    return g.check(t, x, y, x, y, z)[0]


class TestVisionGate(unittest.TestCase):
    def setUp(self):
        self.g = relay.VisionGate()
        self.assertTrue(feed(self.g, 0.0, 1.0))

    def test_normal_motion_accepted(self):
        for i in range(1, 20):
            self.assertTrue(feed(self.g, 0.1 * i, 1.0 + 0.1 * i))

    def test_jump_blocked_not_delayed(self):
        # Old behaviour: second sample at the jumped position passed. Now it must not.
        self.assertFalse(feed(self.g, 0.1, 6.0))
        self.assertFalse(feed(self.g, 0.2, 6.0))
        self.assertEqual(self.g.ref[0], 1.0)

    def test_return_to_old_track_accepted(self):
        self.assertFalse(feed(self.g, 0.1, 6.0))
        self.assertTrue(feed(self.g, 0.2, 1.1))
        self.assertEqual(self.g.ref[0], 1.1)

    def test_inconsistent_garbage_never_accepted(self):
        for i in range(30):
            self.assertFalse(feed(self.g, 0.1 * (i + 1), 5.0 + 3.0 * (i % 2)))

    def test_relocalisation_accepted_after_consistent_run(self):
        res = [feed(self.g, 0.1 * i, 8.0) for i in range(1, 8)]
        self.assertEqual(res[:4], [False] * 4)
        self.assertTrue(res[4])
        self.assertEqual(self.g.ref[0], 8.0)
        self.assertTrue(feed(self.g, 0.9, 8.1))     # continues from the new reference

    def test_relocalisation_flag_and_reason(self):
        for i in range(1, 5):
            self.g.check(0.1 * i, 8.0, 0.0, 8.0, 0.0, 1.0)
        ok, why = self.g.check(0.5, 8.0, 0.0, 8.0, 0.0, 1.0)
        self.assertTrue(ok)
        self.assertEqual(why, 'relocalised')
        self.assertTrue(self.g.relocalised)

    def test_reloc_needs_min_duration(self):
        g = relay.VisionGate(reloc_n=3, reloc_s=0.3)
        feed(g, 0.0, 1.0)
        self.assertFalse(feed(g, 0.05, 8.0))
        self.assertFalse(feed(g, 0.10, 8.0))
        self.assertFalse(feed(g, 0.15, 8.0))   # 3 samples but only 0.1 s
        self.assertTrue(feed(g, 0.40, 8.0))

    def test_z_step_and_speed(self):
        self.assertFalse(self.g.check(0.1, 1.0, 0.0, 1.0, 0.0, 2.5)[0])
        g = relay.VisionGate(xy_jump=5.0, speed=6.0)
        feed(g, 0.0, 0.0)
        self.assertFalse(feed(g, 0.1, 1.0))    # 10 m/s

    def test_fault_after_one_second_and_clears(self):
        for i in range(1, 10):
            feed(self.g, 0.1 * i, 6.0 + 3.0 * (i % 2))
        self.assertFalse(self.g.fault)
        feed(self.g, 1.2, 9.0)
        self.assertTrue(self.g.fault)
        self.assertTrue(feed(self.g, 1.3, 1.1))
        self.assertFalse(self.g.fault)

    def test_envelope_params_and_fault(self):
        g = relay.VisionGate(x_min=0.0, x_max=5.0, y_min=-1.0, y_max=1.0)
        self.assertFalse(feed(g, 0.0, 6.0))
        self.assertTrue(feed(g, 0.1, 4.0))
        self.assertFalse(g.check(0.2, 4.0, 2.0, 4.0, 2.0, 1.0)[0])
        for i in range(15):
            feed(g, 0.3 + 0.1 * i, 6.0)
        self.assertTrue(g.fault)

    def test_default_envelope(self):
        g = relay.VisionGate()
        self.assertTrue(feed(g, 0.0, 18.5))
        self.assertFalse(feed(g, 0.1, 18.6))


if __name__ == '__main__':
    unittest.main()
