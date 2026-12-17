#!/usr/bin/env python3
"""Detection-log helpers in survivor_detector.py (2026-11-28 survivor_rca fix 2).

Run (needs a sourced ROS environment, no simulator):
    python3 -m unittest discover -s catkin_ws/src/nidar_perception/test -v
"""
import json
import os
import shutil
import sys
import tempfile
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'scripts'))

import survivor_detector as sd  # noqa: E402


class FakeClock(object):
    def __init__(self, t=100.0):
        self.t = t

    def __call__(self):
        return self.t


class RayRejectReason(unittest.TestCase):
    def test_range_vs_ray(self):
        o = np.array([0.0, 0.0, 1.5])
        d = np.array([1.0, 0.0, -0.1])
        d /= np.linalg.norm(d)
        # reaches z=0.35 at 11.5 m: beyond an 8 m max_range -> 'range' with that distance
        self.assertIsNone(sd.intersect_plane(o, d, 0.35, 8.0))
        why, rng = sd.ray_reject_reason(o, d, 0.35, 8.0)
        self.assertEqual(why, 'range')
        self.assertAlmostEqual(rng, 11.5, places=6)
        # looking up: no intersection at all
        self.assertEqual(sd.ray_reject_reason(o, np.array([1.0, 0, 0.2]), 0.35, 8.0), ('ray', None))


class Records(unittest.TestCase):
    def test_box_record_rounds_and_serialises(self):
        r = sd.box_record(np.array([10.04, 20.06, 30.0, 40.0]), np.float32(0.81234), True,
                          range_m=3.14159, xy=(np.float64(1.23456), -2.0), track=7)
        self.assertEqual(r['xyxy'], [10.0, 20.1, 30.0, 40.0])
        self.assertEqual(r['conf'], 0.812)
        self.assertEqual(r['range'], 3.14)
        self.assertEqual(r['xy'], [1.235, -2.0])
        self.assertEqual(r['track'], 7)
        self.assertIsNone(r['reject'])
        json.dumps(r)

    def test_tick_record(self):
        b = [sd.box_record([1, 2, 3, 4], 0.6, False, reject='border')]
        t = sd.tick_record(1000.12345, 55.5, 0.0812, 41.26, 640, 480, True, b, dup_frame=True)
        self.assertEqual(t['kind'], 'tick')
        self.assertEqual(t['n'], 1)
        self.assertEqual(t['age'], 0.081)
        self.assertEqual(t['lat_ms'], 41.3)
        self.assertTrue(t['dup'])
        t2 = sd.tick_record(1, 2, None, None, 640, 480, False, [])
        self.assertIsNone(t2['age'])
        self.assertIsNone(t2['lat_ms'])
        json.loads(json.dumps(t))


class DetectionLogFile(unittest.TestCase):
    def setUp(self):
        self.d = tempfile.mkdtemp()
        self.path = os.path.join(self.d, 'sub', 'det.jsonl')

    def tearDown(self):
        shutil.rmtree(self.d)

    def lines(self):
        with open(self.path) as f:
            return [json.loads(l) for l in f if l.strip()]

    def test_buffered_until_flush_interval(self):
        clk = FakeClock()
        log = sd.DetectionLog(self.path, flush_s=1.0, clock=clk)
        self.assertTrue(log.active)
        log.write({'kind': 'tick', 'i': 1})
        self.assertEqual(self.lines(), [])          # still in the buffer
        clk.t += 0.5
        log.poll()
        self.assertEqual(self.lines(), [])
        clk.t += 0.6
        log.poll()                                  # > 1 s since the last flush
        self.assertEqual([r['i'] for r in self.lines()], [1])
        log.write({'kind': 'tick', 'i': 2})
        log.close()
        self.assertEqual([r['i'] for r in self.lines()], [1, 2])
        self.assertFalse(log.active)
        log.write({'kind': 'tick', 'i': 3})         # after close: ignored, no exception

    def test_truncates_at_start(self):
        os.makedirs(os.path.dirname(self.path))
        open(self.path, 'w').write('{"old": 1}\n')
        sd.DetectionLog(self.path).close()
        self.assertEqual(self.lines(), [])

    def test_size_cap(self):
        log = sd.DetectionLog(self.path, max_bytes=60)
        for i in range(10):
            log.write({'kind': 'tick', 'i': i})
        log.close()
        rows = self.lines()
        self.assertEqual(rows[-1]['kind'], 'truncated')
        self.assertLess(len(rows), 10)

    def test_open_failure_warns_and_disables(self):
        warned = []
        blocker = os.path.join(self.d, 'file')
        open(blocker, 'w').close()
        log = sd.DetectionLog(os.path.join(blocker, 'x.jsonl'), warn=warned.append)
        self.assertFalse(log.active)
        self.assertEqual(len(warned), 1)
        log.write({'a': 1})
        log.poll()
        log.close()

    def test_write_failure_disables(self):
        warned = []
        log = sd.DetectionLog(self.path, warn=warned.append)
        log._f.close()                              # simulate the file going away
        log.write({'a': 1})
        self.assertFalse(log.active)
        self.assertEqual(len(warned), 1)


class Stats(unittest.TestCase):
    def test_summary_and_reset(self):
        s = sd.TickStats(0.0)
        s.add(0.10, 40.0, 2, 1, False)
        s.add(0.30, 60.0, 0, 0, True)
        s.add(None, None, 0, 0, False, healthy=False)
        line = s.summary(10.0)
        self.assertIn('ticks 3 in 10 s (0.30 Hz)', line)
        self.assertIn('dup frames 1', line)
        self.assertIn('age mean 0.20 max 0.30 s', line)
        self.assertIn('lat mean 50 max 60 ms', line)
        self.assertIn('boxes 2 (usable 1)', line)
        self.assertIn('unhealthy 1', line)
        self.assertEqual(s.ticks, 0)
        self.assertEqual(s.t0, 10.0)
        self.assertIn('age n/a', s.summary(20.0))


class TickBehaviourUnchanged(unittest.TestCase):
    """_tick with the log on and off: same tracks, same reject counters; the log has the boxes."""

    def make(self, log_path):
        import threading
        d = object.__new__(sd.SurvivorDetector)
        d._img_lock = threading.Lock()

        class H(object):
            class stamp(object):
                @staticmethod
                def to_sec():
                    return 0.0          # 0: no rospy clock needed (age is logged as null)
        d._latest_img = (np.zeros((480, 640, 3), np.uint8), H())
        d._K = np.array([[375.0, 0, 320], [0, 375.0, 240], [0, 0, 1]])
        d._img_frame = 'camera_link'
        d._flio_stamps, d._flio_last_warn_time, d._healthy, d._retry_at = [], 0.0, True, 0.0
        d.rotate_180 = False
        d.border_px, d.min_side_px = 6, 20
        d.target_height, d.max_range, d.arena_margin = 0.35, 8.0, 0.3
        d.grid = sd.Grid(-7, -7, 2, 7, 7)
        d.tracks, d._next_track_id, d.assoc_radius, d.stale_s = [], 1, 0.75, 10.0
        d._rejected = {'border': 0, 'small': 0, 'ray': 0, 'arena': 0}
        d._dirty = False
        # camera at (0, 0, 1.5) looking along world +x, i.e. camera_link == world axes
        d._world_from = lambda frame, stamp: (np.eye(3), np.array([0.0, 0.0, 1.5]))
        d._publish_detections = lambda *a: None
        d._publish_new_confirmations = lambda: None
        d._publish_state = lambda: None
        d._loc_check_report = lambda: None
        boxes = np.array([[0, 100, 50, 200],        # touches the left border
                          [300, 300, 310, 310],     # 10 px: small
                          [300, 360, 340, 440],     # usable, well below the horizon: ~2.7 m
                          [300, 100, 340, 180],     # usable, above the horizon: ray
                          [300, 250, 340, 330]])    # usable, just below it: 8.6 m > 8 m range
        confs = np.array([0.9, 0.8, 0.7, 0.6, 0.65])
        d._infer = lambda img: (boxes, confs)
        if log_path:
            d.det_log = sd.DetectionLog(log_path)
            d._stats = sd.TickStats(__import__("time").time())
            d.stats_period_s = 1e9
        return d

    def test_same_result_with_and_without_log(self):
        tmp = tempfile.mkdtemp()
        try:
            path = os.path.join(tmp, 'det.jsonl')
            on, off = self.make(path), self.make(None)
            for d in (on, off):
                d._tick(None)
                d._tick(None)
            self.assertEqual(on._rejected, off._rejected)
            self.assertEqual(on._rejected, {'border': 2, 'small': 2, 'ray': 4, 'arena': 0})
            self.assertEqual([(t.id, t.n_obs) for t in on.tracks], [(t.id, t.n_obs) for t in off.tracks])
            np.testing.assert_allclose(on.tracks[0].position, off.tracks[0].position)
            on.det_log.close()
            rows = [json.loads(l) for l in open(path)]
            self.assertEqual([r['kind'] for r in rows], ['tick', 'tick'])
            b = rows[0]['boxes']
            self.assertEqual([x['reject'] for x in b], ['border', 'small', None, 'ray', 'range'])
            self.assertEqual([x['usable'] for x in b], [False, False, True, True, True])
            self.assertAlmostEqual(b[4]['range'], 1.15 * 375.0 / 50.0, places=1)
            self.assertEqual(b[2]['track'], 1)
            self.assertEqual(rows[1]['boxes'][2]['track'], 1)
            self.assertAlmostEqual(b[2]['xy'][0], on.tracks[0].position[0], places=2)
            self.assertGreater(b[2]['range'], 0)
            self.assertTrue(rows[1]['dup'])          # same image stamp twice
            self.assertEqual(on._stats.ticks, 2)
            self.assertEqual(on._stats.usable, 6)
        finally:
            shutil.rmtree(tmp)


if __name__ == '__main__':
    unittest.main()
