#!/usr/bin/env python3
"""pack.py detection-log helpers (2026-11-28 survivor_rca fix 2). No ROS needed.

    cd tools/flightlog && python3 -m unittest test_pack_detlog
"""
import gzip
import json
import os
import shutil
import sys
import tempfile
import time
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pack  # noqa: E402


class DetLog(unittest.TestCase):
    def setUp(self):
        self.d = tempfile.mkdtemp()
        self.run = os.path.join(self.d, time.strftime('%Y%m%d_%H%M%S', time.localtime(time.time() - 60)))
        os.makedirs(self.run)
        self.log = os.path.join(self.d, 'det.jsonl')
        rows = [{'kind': 'header', 'conf_thresh': 0.55},
                {'kind': 'tick', 'age': 0.1, 'lat_ms': 40, 'healthy': True, 'dup': False,
                 'boxes': [{'usable': False, 'reject': 'border', 'track': None},
                           {'usable': True, 'reject': None, 'track': 3}]},
                {'kind': 'tick', 'age': 0.3, 'lat_ms': None, 'healthy': False, 'dup': True, 'boxes': []}]
        with open(self.log, 'w') as f:
            for r in rows:
                f.write(json.dumps(r) + '\n')
            f.write('{"kind": "tick", "age"')        # line cut by a hard kill

    def tearDown(self):
        shutil.rmtree(self.d)

    def test_summary(self):
        n = pack.summarise_det_log(self.log)
        self.assertEqual((n['ticks'], n['boxes'], n['usable'], n['tracked'], n['unhealthy'], n['dup']),
                         (2, 2, 1, 1, 1, 1))
        self.assertEqual(n['rejects'], {'border': 1})
        self.assertAlmostEqual(n['age_med_s'], 0.2)
        self.assertEqual(n['lat_med_ms'], 40)
        self.assertIn('2 ticks', pack.format_det_summary(n))

    def test_summary_gz(self):
        gz = self.log + '.gz'
        with open(self.log, 'rb') as fi, gzip.open(gz, 'wb') as fo:
            fo.write(fi.read())
        self.assertEqual(pack.summarise_det_log(gz)['ticks'], 2)

    def test_belongs_to_run(self):
        self.assertEqual(pack.det_log_belongs(self.log, self.run), (True, ''))
        old = time.time() - 3600
        os.utime(self.log, (old, old))
        ok, why = pack.det_log_belongs(self.log, self.run)
        self.assertFalse(ok)
        self.assertIn('stale', why)
        self.assertEqual(pack.det_log_belongs(os.path.join(self.d, 'missing'), self.run), (False, 'none'))

    def test_run_name_without_timestamp(self):
        self.assertIsNone(pack.run_start_epoch(os.path.join(self.d, 'custom_run')))
        self.assertTrue(pack.det_log_belongs(self.log, os.path.join(self.d, 'custom_run'))[0])


if __name__ == '__main__':
    unittest.main()
