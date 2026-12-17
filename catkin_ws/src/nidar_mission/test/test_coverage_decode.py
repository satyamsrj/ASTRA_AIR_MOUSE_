#!/usr/bin/env python3
"""coverage_reporter.cell_counts (numpy) must equal the old struct.unpack_from loop.

Run (needs a sourced ROS environment, no simulator):
    python3 -m unittest discover -s catkin_ws/src/nidar_mission/test -v
"""
import os
import struct
import sys
import time
import unittest

import numpy as np
from sensor_msgs.msg import PointCloud2, PointField

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'scripts'))

import coverage_reporter as cr  # noqa: E402

GRID = dict(x0=-7.0, y0=-7.0, cs=2.0, nx=7, ny=7)


def old_counts(msg, x0, y0, cs, nx, ny):
    """The pre-2026-11-02 _cloud_cb loop, verbatim apart from taking the grid as arguments."""
    step = msg.point_step
    data = memoryview(msg.data)
    counts = np.zeros((nx, ny), dtype=np.int32)
    for k in range(0, msg.width * msg.height * step, step):
        x, y = struct.unpack_from('ff', data, k)
        i = int((x - x0) // cs)
        j = int((y - y0) // cs)
        if 0 <= i < nx and 0 <= j < ny:
            counts[i, j] += 1
    return counts


def make_cloud(pts, step=16, bigendian=False, xyz_offsets=(0, 4, 8)):
    """x,y,z + float32 occupancy at `step` bytes per point (step > 16 adds padding)."""
    end = '>' if bigendian else '<'
    rows = np.zeros((len(pts), step), dtype=np.uint8)
    for col, off in zip(range(3), xyz_offsets):
        rows[:, off:off + 4] = np.ascontiguousarray(pts[:, col].astype(end + 'f4')) \
            .view(np.uint8).reshape(-1, 4)
    msg = PointCloud2()
    msg.height, msg.width = 1, len(pts)
    msg.fields = [PointField(name=n, offset=o, datatype=PointField.FLOAT32, count=1)
                  for n, o in zip('xyz', xyz_offsets)]
    msg.is_bigendian = bigendian
    msg.point_step = step
    msg.row_step = step * len(pts)
    msg.data = rows.tobytes()
    return msg


def random_pts(n, seed=1):
    rng = np.random.RandomState(seed)
    pts = rng.uniform(-10.0, 10.0, (n, 3))  # spills past the 14 m grid on every side
    pts[:5, 0] = [-7.0, 7.0 - 1e-6, -9.0, 8.0, 6.999]  # edges: on-boundary and just outside
    return pts


class CellCounts(unittest.TestCase):
    def check(self, msg):
        np.testing.assert_array_equal(cr.cell_counts(msg, **GRID), old_counts(msg, **GRID))

    def test_matches_old_loop(self):
        self.check(make_cloud(random_pts(20000)))

    def test_point_step_padding(self):
        self.check(make_cloud(random_pts(5000), step=32))

    def test_field_offsets_from_msg(self):
        # x/y at 4/8 is not what the old loop assumed, so compare against the old loop on
        # the equivalent default-layout cloud.
        pts = random_pts(5000)
        np.testing.assert_array_equal(
            cr.cell_counts(make_cloud(pts, step=16, xyz_offsets=(4, 8, 12)), **GRID),
            old_counts(make_cloud(pts), **GRID))

    def test_bigendian(self):
        pts = random_pts(5000)
        np.testing.assert_array_equal(
            cr.cell_counts(make_cloud(pts, bigendian=True), **GRID),
            old_counts(make_cloud(pts), **GRID))

    def test_empty(self):
        msg = make_cloud(np.zeros((0, 3)))
        self.assertEqual(cr.cell_counts(msg, **GRID).sum(), 0)

    def test_nonfinite_dropped(self):
        pts = random_pts(10)
        pts[0, 0], pts[1, 1] = np.nan, np.inf
        # The old loop raised ValueError on NaN/inf; the new one skips those points.
        np.testing.assert_array_equal(cr.cell_counts(make_cloud(pts), **GRID),
                                      old_counts(make_cloud(pts[2:]), **GRID))

    def test_timing_200k(self):
        msg = make_cloud(random_pts(200000))
        t0 = time.time()
        old = old_counts(msg, **GRID)
        t_old = time.time() - t0
        t0 = time.time()
        new = cr.cell_counts(msg, **GRID)
        t_new = time.time() - t0
        np.testing.assert_array_equal(new, old)
        print('\n200k points: old %.1f ms, new %.1f ms, %.0fx' %
              (t_old * 1e3, t_new * 1e3, t_old / max(t_new, 1e-9)))


if __name__ == '__main__':
    unittest.main()
