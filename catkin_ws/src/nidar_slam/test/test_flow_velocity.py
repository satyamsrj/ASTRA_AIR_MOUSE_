#!/usr/bin/env python3
"""flow_velocity.body_velocity: PX4's sign convention after mavros's aircraft -> base_link map,
gyro compensation and the lens -> body lever arm. Pure maths, no ROS needed:
    python3 -m unittest discover -s catkin_ws/src/nidar_slam/test
"""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
from flow_velocity import body_velocity  # noqa: E402

DT, D = 0.05, 1.5          # 20 Hz sample, 1.5 m over the floor
NO_ARM = (0.0, 0.0, 0.0)


def sample(vx, vy, wx=0.0, wy=0.0, wz=0.0, d=D, dt=DT):
    """What a downward sensor reports for body velocity (vx, vy) FLU and body rates, as mavros
    publishes it: PX4 FRD integrals (flow_y = +v_x*dt/d, flow_x = -v_y_frd*dt/d, plus the
    rotation), then FRD -> FLU applied to both the flow and the gyro integrals."""
    vy_frd = -vy
    gx_frd, gy_frd, gz_frd = wx * dt, -wy * dt, -wz * dt
    px = -vy_frd * dt / d + gx_frd          # RH rotation about X gives positive flow
    py = vx * dt / d + gy_frd               # motion along +X gives positive flow about Y
    return px, -py, gx_frd, -gy_frd, -gz_frd


class BodyVelocity(unittest.TestCase):
    def check(self, got, want, tol=1e-9):
        self.assertAlmostEqual(got[0], want[0], delta=tol)
        self.assertAlmostEqual(got[1], want[1], delta=tol)

    def test_forward_and_left_motion(self):
        ix, iy, gx, gy, gz = sample(0.8, 0.0)
        self.check(body_velocity(ix, iy, gx, gy, gz, DT, D, NO_ARM), (0.8, 0.0))
        ix, iy, gx, gy, gz = sample(0.0, -0.3)
        self.check(body_velocity(ix, iy, gx, gy, gz, DT, D, NO_ARM), (0.0, -0.3))

    def test_tilting_in_place_is_not_motion(self):
        # Rolling/pitching sweeps the image; the gyro removes it.
        ix, iy, gx, gy, gz = sample(0.0, 0.0, wx=0.4, wy=-0.3)
        self.check(body_velocity(ix, iy, gx, gy, gz, DT, D, NO_ARM), (0.0, 0.0))

    def test_scales_with_floor_distance(self):
        ix, iy, gx, gy, gz = sample(0.5, 0.2, d=0.3)
        self.check(body_velocity(ix, iy, gx, gy, gz, DT, 0.3, NO_ARM), (0.5, 0.2))

    def test_yawing_lens_off_centre_reports_the_body(self):
        # Turning at 30 deg/s with the lens 0.1 m ahead of the body: the lens moves sideways at
        # w*r, the body does not. The body's velocity is what FAST-LIO wants.
        wz, r = math.radians(30.0), (0.1, 0.0, 0.0)
        lens_vy = wz * r[0]
        ix, iy, gx, gy, gz = sample(0.0, lens_vy, wz=wz)
        self.check(body_velocity(ix, iy, gx, gy, gz, DT, D, r), (0.0, 0.0), tol=1e-6)


if __name__ == '__main__':
    unittest.main()
