#!/usr/bin/env python3
"""Unit tests for the wall-clearance feed in SimulationService (clearance() and the
"WALL CLOSE" timeline event). Skipped without the backend's own packages (scripts/setup_gcs.sh)."""
import os
import sys
import time
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
sys.path.insert(1, os.path.join(os.environ.get("NIDAR_GCS_HOME",
                                               os.path.expanduser("~/.local/share/nidar_gcs")), "pydeps"))

try:
    from app.services import sim_service as ss  # noqa: E402
except ImportError as e:
    ss = None


def _feed(d, **kw):
    c = {"d": d, "bear": 10.0, "age": 0.05, "active": True, "hard": 0.4, "slow": 0.85,
         "sec": [None] * 12, "mem": [0] * 12}
    c.update(kw)
    return c


@unittest.skipIf(ss is None, "backend dependencies missing")
class ClearanceFeedTest(unittest.TestCase):
    def setUp(self):
        self.svc = ss.SimulationService()
        self.link = self.svc.link
        self.link.bridge_status = "connected"
        self.link.state_time = time.time()

    def _set(self, c, age=0.1):
        self.link.state_time = time.time()
        self.link.state = {"clearance": c, "age": {"clearance": age}}

    def test_none_without_link_or_data(self):
        self.link.bridge_status = "stopped"
        self.assertIsNone(self.svc.clearance())
        self.assertIsNone(self.svc.get_state()["clearance"])
        self.link.bridge_status = "connected"
        self.link.state = {"age": {}}
        self.assertIsNone(self.svc.clearance())

    def test_fresh_and_stale(self):
        self._set(_feed(0.7), age=0.1)
        c = self.svc.clearance()
        self.assertTrue(c["fresh"])
        self.assertEqual(c["d"], 0.7)
        self._set(_feed(0.7), age=2.5)
        self.assertFalse(self.svc.clearance()["fresh"])

    def test_wall_event_once_per_approach(self):
        mav = {"armed": True}
        n0 = len(self.svc.events)
        self._set(_feed(0.9)); self.svc._narrate_wall({}, mav)
        self.assertEqual(len(self.svc.events), n0)
        self._set(_feed(0.35)); self.svc._narrate_wall({}, mav)
        self.assertEqual(len(self.svc.events), n0 + 1)
        self.assertIn("WALL CLOSE 0.35", self.svc.events[-1].message)
        self.assertEqual(self.svc.events[-1].level, "WARN")
        self._set(_feed(0.30)); self.svc._narrate_wall({}, mav)       # still inside: no repeat
        self.assertEqual(len(self.svc.events), n0 + 1)
        self._set(_feed(0.9)); self.svc._narrate_wall({}, mav)        # re-arm
        self.svc._wall_event_t = 0.0                                  # past the 5 s limiter
        self._set(_feed(0.2)); self.svc._narrate_wall({}, mav)
        self.assertEqual(len(self.svc.events), n0 + 2)

    def test_no_event_when_disarmed_stale_or_inactive(self):
        n0 = len(self.svc.events)
        self._set(_feed(0.2)); self.svc._narrate_wall({}, {"armed": False})
        self._set(_feed(0.2, active=False)); self.svc._narrate_wall({}, {"armed": True})
        self._set(_feed(0.2), age=3.0); self.svc._narrate_wall({}, {"armed": True})
        self._set(_feed(None)); self.svc._narrate_wall({}, {"armed": True})
        self.assertEqual(len(self.svc.events), n0)


if __name__ == "__main__":
    unittest.main()
