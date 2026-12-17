#!/usr/bin/env python3
"""Unit tests for the real-drone link (app/services/hardware_service.py) and the bridge env.

Needs the backend's own packages (scripts/setup_gcs.sh); skipped without them:
    python3 -m unittest discover -s catkin_ws/src/nidar_gcs/backend/tests -v
"""
import asyncio
import os
import socket
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
sys.path.insert(1, os.path.join(os.environ.get("NIDAR_GCS_HOME",
                                               os.path.expanduser("~/.local/share/nidar_gcs")), "pydeps"))

try:
    from app.services import hardware_service as hs  # noqa: E402
    from app.services.ros_link import RosLink  # noqa: E402
except ImportError as e:  # pydantic & co. not installed
    hs = None
    IMPORT_ERROR = str(e)


@unittest.skipIf(hs is None, "backend dependencies missing")
class HardwareServiceTest(unittest.TestCase):
    def test_defaults_come_from_hardware_yaml(self):
        d = hs.hardware_defaults()
        self.assertEqual(d["ros_port"], 11311)
        self.assertTrue(d["host"])
        self.assertTrue(d["drone_name"])

    def test_master_reachable_reports_a_closed_port(self):
        s = socket.socket()
        s.bind(("127.0.0.1", 0))
        port = s.getsockname()[1]
        s.close()                      # nothing listens there now
        why = hs.master_reachable("127.0.0.1", port, timeout=0.5)
        self.assertIsNotNone(why)
        self.assertIn(str(port), why)

    def test_local_ip_towards_loopback(self):
        self.assertEqual(hs.local_ip_towards("127.0.0.1"), "127.0.0.1")

    def test_bridge_env_overrides_and_removes(self):
        os.environ["ROS_HOSTNAME"] = "laptop.local"
        link = RosLink({"ROS_MASTER_URI": "http://10.42.0.50:11311", "ROS_HOSTNAME": None,
                        "NIDAR_GCS_PROFILE": "hardware"})
        env = link._bridge_env()
        self.assertEqual(env["ROS_MASTER_URI"], "http://10.42.0.50:11311")
        self.assertEqual(env["NIDAR_GCS_PROFILE"], "hardware")
        self.assertNotIn("ROS_HOSTNAME", env)

    def test_commands_need_a_link(self):
        svc = hs.HardwareService()
        res = asyncio.get_event_loop().run_until_complete(svc.command("takeoff"))
        self.assertFalse(res["ok"])
        self.assertIn("no link", res["detail"])
        res = asyncio.get_event_loop().run_until_complete(svc.command("fly_home"))
        self.assertFalse(res["ok"])
        self.assertEqual(svc.link_status, "DISCONNECTED")

    def test_connect_fails_cleanly_without_a_master(self):
        s = socket.socket()
        s.bind(("127.0.0.1", 0))
        port = s.getsockname()[1]
        s.close()
        svc = hs.HardwareService()
        res = asyncio.get_event_loop().run_until_complete(
            svc.connect({"host": "127.0.0.1", "ros_port": port}))
        self.assertFalse(res["ok"])
        self.assertFalse(svc.linked)
        self.assertEqual(svc.get_state()["mission_state"], "IDLE")


@unittest.skipIf(hs is None, "backend dependencies missing")
class RadioParsingTest(unittest.TestCase):
    def setUp(self):
        from app.services import radio_link as rl
        self.rl = rl

    def test_px4_modes_named_as_mavros(self):
        mode = lambda main, sub=0: (main << 16) | (sub << 24)
        self.assertEqual(self.rl.px4_mode(mode(6)), "OFFBOARD")
        self.assertEqual(self.rl.px4_mode(mode(4, 6)), "AUTO.LAND")
        self.assertEqual(self.rl.px4_mode(mode(4, 2)), "AUTO.TAKEOFF")
        self.assertEqual(self.rl.px4_mode(mode(3)), "POSCTL")

    def test_commander_texts(self):
        # The exact lines mission_commander.py sends (tick, survivors_cb).
        p = self.rl.parse_nidar_text
        self.assertEqual(p("NIDAR ST EXPLORATION"), ("phase", "EXPLORATION"))
        self.assertEqual(p("NIDAR RDY 1"), ("ready", (True, "")))
        self.assertEqual(p("NIDAR RDY 0 no rangefinder (/tfmini/range"),
                         ("ready", (False, "no rangefinder (/tfmini/range")))
        kind, sv = p("NIDAR SV 3 C4 87 1.25 -2.50")
        self.assertEqual(kind, "survivor")
        self.assertEqual((sv["id"], sv["grid_x"], sv["grid_y"], sv["x"], sv["y"]), (3, 3, 2, 1.25, -2.5))
        self.assertAlmostEqual(sv["confidence"], 0.87)
        self.assertIsNone(p("Takeoff detected"))

    def test_grid_label_round_trip(self):
        from app.services.mission_view import grid_label
        for gx, gy in ((0, 0), (3, 2), (6, 6)):
            self.assertEqual(self.rl.grid_from_label(grid_label(gx, gy)), (gx, gy))
        self.assertEqual(self.rl.grid_from_label("OFF"), (-1, -1))

    def test_ned_to_arena_world(self):
        # The pad frame (camera_init) sits at (0, -9.5) turned 90 deg in the arena: 1 m north in
        # PX4's NED is 1 m along camera_init y, which the 90 deg turn makes arena -x.
        T = (0.0, -9.5, 0.0, 1.5707963)
        x, y, z = self.rl.ned_to_world(T, 1.0, 0.0, -2.0)
        self.assertAlmostEqual(x, -1.0, places=3)
        self.assertAlmostEqual(y, -9.5, places=3)
        self.assertAlmostEqual(z, 2.0, places=3)

    def test_world_transform_read_from_the_launch_file(self):
        T = hs.world_from_local()
        self.assertEqual(len(T), 4)
        self.assertNotEqual(T, (0.0, 0.0, 0.0, 0.0))


if __name__ == "__main__":
    unittest.main()
