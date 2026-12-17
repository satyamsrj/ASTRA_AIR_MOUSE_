#!/usr/bin/env python3
"""pack.py mission-log (BT notes) archiving, 29 Nov fix E. No ROS needed.

    cd tools/flightlog && python3 -m unittest test_pack_missionlog
"""
import gzip
import os
import shutil
import sys
import tempfile
import time
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pack  # noqa: E402
import schema  # noqa: E402

LINES = [
    '... logging to /home/x/.ros/log/roslaunch.log\n',
    '\x1b[0m[INFO] [1795909162.805846, 27.408000]: [BT] mission_bt up in ACTIVE mode\x1b[0m\n',
    '[INFO] [1795909170.1, 35.0]: [EDM] State Transition: TAKEOFF ---> EXPLORATION (BT ArmAndClimb)\n',
    '[WARN] [1795909900.0, 876.5]: [BT] DWELL 2: 64 s within 1.2 m of (3.00, 4.00), the second time\n',
    '[INFO] [1795909910.0, 880.0]: [BT] CAMERA SWEEP start: framed 40 %\n',
    '[ERROR] [1795909911.0, 881.0]: something failed\n',
    'binary junk \xff\xfe not utf8 ok\n',
]


class MissionLog(unittest.TestCase):
    def setUp(self):
        self.d = tempfile.mkdtemp()
        self.run = os.path.join(self.d, time.strftime('%Y%m%d_%H%M%S', time.localtime(time.time() - 60)))
        os.makedirs(self.run)
        self.log = os.path.join(self.d, 'mission.log')
        with open(self.log, 'wb') as f:
            for ln in LINES:
                f.write(ln.encode('utf-8', 'surrogateescape') if '\xff' not in ln else ln.encode('latin-1'))

    def tearDown(self):
        shutil.rmtree(self.d)

    def test_schema_default_is_test_takeoff_path(self):
        self.assertEqual(schema.MISSION_LOG, '/tmp/mission.log')

    def test_summary(self):
        n = pack.summarise_mission_log(self.log)
        self.assertEqual(n['lines'], len(LINES))
        self.assertEqual(n['bt'], 3)
        self.assertEqual(n['edm'], 1)
        self.assertEqual((n['warn'], n['error']), (1, 1))
        self.assertEqual(n['key'].get('DWELL'), 1)
        self.assertEqual(n['key'].get('CAMERA SWEEP'), 1)
        self.assertIn('3 [BT] notes', pack.format_mission_summary(n))

    def test_summary_gz(self):
        gz = self.log + '.gz'
        with open(self.log, 'rb') as fi, gzip.open(gz, 'wb') as fo:
            fo.write(fi.read())
        self.assertEqual(pack.summarise_mission_log(gz)['bt'], 3)

    def test_belongs_to_run(self):
        self.assertEqual(pack.det_log_belongs(self.log, self.run), (True, ''))
        old = time.time() - 3600
        os.utime(self.log, (old, old))
        ok, why = pack.det_log_belongs(self.log, self.run)
        self.assertFalse(ok)
        self.assertIn('stale', why)
        self.assertEqual(pack.det_log_belongs(os.path.join(self.d, 'missing'), self.run), (False, 'none'))

    def test_main_copies_it_into_raw(self):
        argv = sys.argv
        sys.argv = ['pack.py', '--run', self.run, '--mission-log', self.log, '--fuel-log',
                    os.path.join(self.d, 'nofuel'), '--lio-log', os.path.join(self.d, 'nolio'),
                    '--det-log', os.path.join(self.d, 'nodet')]
        try:
            home = os.environ.get('HOME')
            os.environ['HOME'] = self.d                 # no ~/.ros/log ulog is picked up
            try:
                rc = pack.main()
            finally:
                os.environ['HOME'] = home if home is not None else ''
        finally:
            sys.argv = argv
        self.assertEqual(rc, 0)
        gz = os.path.join(self.run, 'raw', 'mission.log.gz')
        self.assertTrue(os.path.exists(gz))
        with gzip.open(gz, 'rb') as f:
            self.assertEqual(f.read(), open(self.log, 'rb').read())

    def test_main_skips_a_stale_log_and_no_raw(self):
        old = time.time() - 3600
        os.utime(self.log, (old, old))
        argv = sys.argv
        sys.argv = ['pack.py', '--run', self.run, '--mission-log', self.log, '--fuel-log',
                    os.path.join(self.d, 'nofuel'), '--lio-log', os.path.join(self.d, 'nolio'),
                    '--det-log', os.path.join(self.d, 'nodet')]
        try:
            home = os.environ.get('HOME')
            os.environ['HOME'] = self.d
            try:
                pack.main()
            finally:
                os.environ['HOME'] = home if home is not None else ''
        finally:
            sys.argv = argv
        self.assertFalse(os.path.exists(os.path.join(self.run, 'raw', 'mission.log.gz')))


if __name__ == '__main__':
    unittest.main()
