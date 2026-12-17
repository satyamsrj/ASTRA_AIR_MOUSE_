#!/usr/bin/env python3
"""2026-11-22 fix B: the FAST-LIO vs optical-flow check only trusts good flow."""
import os, sys, unittest
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src'))
from nidar_mission_bt import params
from nidar_mission_bt.cache import StateCache


def make():
    p = params.load(lambda k, d: False if k == '~shadow' else d)
    c = StateCache(p)
    c.lio_yaw = 0.0
    return p, c


def run(c, secs, lio_v, flow_v, sigma, flow_hz=10.0, tick=0.05, t0=0.0):
    t = t0
    next_flow = t0
    while t < t0 + secs:
        if t >= next_flow:
            c.on_flow(t, flow_v[0], flow_v[1], sigma)
            next_flow += 1.0 / flow_hz
        c.lio_vel = lio_v
        c._update_lio_flow(t, tick)
        c.now = t
        t += tick
    return t


class FlowGateTest(unittest.TestCase):
    def test_good_flow_disagreement_trips(self):
        p, c = make()
        run(c, 3.0, (0.0, -0.7), (0.0, 0.0), 0.04)
        self.assertTrue(c.lio_diverged())

    def test_high_sigma_flow_abstains(self):
        # nidar_arena: quality ~75 -> sigma 0.055 > 0.05: garbage flow is never compared.
        p, c = make()
        run(c, 3.0, (0.0, -0.7), (-1.5, 0.1), 0.055)
        self.assertFalse(c.lio_diverged())
        self.assertGreater(c.flow_bad_n, 0)

    def test_low_rate_flow_abstains(self):
        # good-sigma samples but only 5 Hz (half dropped upstream): abstain.
        p, c = make()
        run(c, 3.0, (0.0, -0.7), (0.0, 0.0), 0.04, flow_hz=5.0)
        self.assertFalse(c.lio_diverged())

    def test_no_sigma_is_trusted(self):
        # old callers (no covariance) keep the old behaviour
        p, c = make()
        run(c, 3.0, (0.0, -0.7), (0.0, 0.0), None)
        self.assertTrue(c.lio_diverged())

    def test_gate_off_restores_old_behaviour(self):
        p, c = make()
        p.lio_flow_max_sigma = 0.0
        p.lio_flow_min_rate_hz = 0.0
        run(c, 3.0, (0.0, -0.7), (0.0, 0.0), 0.2, flow_hz=5.0)
        self.assertTrue(c.lio_diverged())

    def test_agreeing_good_flow_never_trips(self):
        p, c = make()
        run(c, 5.0, (0.3, -0.5), (0.31, -0.49), 0.04)
        self.assertFalse(c.lio_diverged())


if __name__ == '__main__':
    unittest.main()
