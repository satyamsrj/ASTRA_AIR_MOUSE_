#!/usr/bin/env python3
"""Unit tests for the pure helper math in flight_envelope_guard.py.

Only the step-limiter (and the yaw slew limiter it's modeled on) are pure
functions; everything else in that file needs a live rospy node, pose/vision
topics, etc. and is exercised in simulation instead. Run with:
    python3 -m unittest catkin_ws.src.nidar_safety.test.test_flight_envelope_guard
or just: python3 -m unittest (from this directory).
"""
import json
import math
import os
import sys
import unittest

# flight_envelope_guard.py inserts these same two paths itself before importing
# rospy/quadrotor_msgs/mavros_msgs -- mirror that here so the module can be
# imported standalone, without sourcing devel/setup.bash first.
if '/opt/ros/noetic/lib/python3/dist-packages' not in sys.path:
    sys.path.insert(0, '/opt/ros/noetic/lib/python3/dist-packages')
_catkin_py = '/home/developer/NIDAR/catkin_ws/devel/lib/python3/dist-packages'
if os.path.exists(_catkin_py) and _catkin_py not in sys.path:
    sys.path.insert(0, _catkin_py)
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))

import numpy as np  # noqa: E402
import rospy  # noqa: E402
from types import SimpleNamespace  # noqa: E402
from mavros_msgs.msg import PositionTarget, State  # noqa: E402
from geometry_msgs.msg import PoseStamped, TwistStamped  # noqa: E402
from sensor_msgs.msg import PointCloud2, PointField  # noqa: E402
from quadrotor_msgs.msg import PositionCommand  # noqa: E402
from std_msgs.msg import String  # noqa: E402
import flight_envelope_guard as feg  # noqa: E402
import clearance as clr_mod  # noqa: E402
from flight_envelope_guard import limit_setpoint_step  # noqa: E402


class LimitSetpointStepTest(unittest.TestCase):
    def test_within_step_passes_through_unchanged(self):
        (x, y), limited = limit_setpoint_step((0.0, 0.0), (0.3, 0.3), 0.5)
        self.assertFalse(limited)
        self.assertAlmostEqual(x, 0.3)
        self.assertAlmostEqual(y, 0.3)

    def test_exactly_at_step_passes_through_unchanged(self):
        (x, y), limited = limit_setpoint_step((0.0, 0.0), (0.5, 0.0), 0.5)
        self.assertFalse(limited)
        self.assertAlmostEqual(x, 0.5)
        self.assertAlmostEqual(y, 0.0)

    def test_incident_jump_is_clamped_to_max_step(self):
        # The actual incident: current ~ (2.28, -1.45) world, target (6.08, -1.45), a 3.8 m jump.
        cur = (2.28, -1.45)
        req = (6.08, -1.45)
        (x, y), limited = limit_setpoint_step(cur, req, 0.5)
        self.assertTrue(limited)
        self.assertAlmostEqual(math.hypot(x - cur[0], y - cur[1]), 0.5, places=6)
        # Still moving straight toward the target, just not all the way there.
        self.assertAlmostEqual(y, -1.45)
        self.assertLess(x, req[0])
        self.assertGreater(x, cur[0])

    def test_diagonal_jump_preserves_direction(self):
        cur = (0.0, 0.0)
        req = (3.0, 4.0)  # 5 m away, 3-4-5 triangle
        (x, y), limited = limit_setpoint_step(cur, req, 1.0)
        self.assertTrue(limited)
        self.assertAlmostEqual(x, 0.6, places=6)   # 1.0 * 3/5
        self.assertAlmostEqual(y, 0.8, places=6)   # 1.0 * 4/5
        self.assertAlmostEqual(math.hypot(x, y), 1.0, places=6)

    def test_zero_or_negative_max_step_disables_limiting(self):
        (x, y), limited = limit_setpoint_step((0.0, 0.0), (6.08, -1.45), 0.0)
        self.assertFalse(limited)
        self.assertAlmostEqual(x, 6.08)
        self.assertAlmostEqual(y, -1.45)

        (x, y), limited = limit_setpoint_step((0.0, 0.0), (6.08, -1.45), -1.0)
        self.assertFalse(limited)
        self.assertAlmostEqual(x, 6.08)
        self.assertAlmostEqual(y, -1.45)

    def test_same_point_no_division_by_zero(self):
        (x, y), limited = limit_setpoint_step((1.0, 1.0), (1.0, 1.0), 0.5)
        self.assertFalse(limited)
        self.assertAlmostEqual(x, 1.0)
        self.assertAlmostEqual(y, 1.0)




class _Null:
    def __getattr__(self, _):
        return lambda *a, **k: None


class GuardLogicTest(unittest.TestCase):
    """Guard logic without a roscore: __init__ is bypassed, rospy.Time.now is a fake clock."""

    def setUp(self):
        self.t = 100.0
        self._orig_now = rospy.Time.now
        rospy.Time.now = staticmethod(lambda: rospy.Time.from_sec(self.t))
        g = feg.FlightEnvelopeGuard.__new__(feg.FlightEnvelopeGuard)
        g.spawn_world_x = g.spawn_world_y = g.spawn_world_z = 0.0
        g.body_offset = [0.0, 0.0, 0.0]
        g.eff_xw_min, g.eff_xw_max, g.eff_yw_min, g.eff_yw_max = -7.0, 7.0, -7.0, 7.0
        g.eff_zw_min, g.eff_zw_max = 1.48, 1.52
        g.default_altitude = 1.5
        g.max_setpoint_step_m = 0.5
        g.max_yaw_rate = 1.5
        g.commanded_yaw, g.commanded_yaw_time = None, rospy.Time(0)
        g.vision_timeout = g.range_timeout = 1.0
        g.last_vision_time = g.last_range_time = rospy.Time.from_sec(self.t)
        g.current_state, g.current_pose = None, None
        g.last_valid_command, g.last_valid_pos_world = None, None
        g.last_valid_time = rospy.Time(0)
        g.cmd_owner = 'mission'
        g.owner_nodes = {'mission': '/mission_bt', 'planner': '/traj_server'}
        g.not_owner_count = 0
        g.landing = False
        g.land_zw_min = -0.5
        g.landing_xy_tol, g.landing_z_tol, g.landing_vision_stop_s = 0.35, 0.05, 1.0
        g.cmd_loss_stream_stop_s = 3.0
        g.stream_stopped = False
        g.last_cmd_rx_time = rospy.Time(0)
        g.offboard_since = rospy.Time(0)
        g.accepted_count = g.rejected_count = 0
        g.ff_fresh_s = 0.15
        g.mission_hb_timeout, g.mission_lost_hold_s, g.mission_lost_min_alt_m = 1.0, 1.5, 0.5
        g.last_mission_hb = rospy.Time(0)
        g.mission_lost, g.mission_lost_since, g.mission_lost_hold = False, rospy.Time(0), None
        g.clearance_enable = False
        g.clearance_hard_m, g.clearance_slow_m, g.clearance_gain = 0.32, 0.60, 1.2
        g.clearance_stale_s = 0.3
        g.clearance_body_half_m, g.clearance_r_min_m = 0.12, 0.20
        g.clearance_pts = np.zeros((0, 2))
        g.clearance_scan_time = rospy.Time(0)
        g.clearance_event_count = 0
        g.clearance_near = (float('inf'), None)
        g.clearance_sectors = []
        g.clearance_z_min_m, g.clearance_z_max_m, g.clearance_low_alt_m = -0.30, 0.15, 0.60
        g.clearance_z_min_used = None
        g.max_accel_ff_xy, g.max_accel_ff_z = 1.0, 0.5
        g.clearance_state = 'OK'
        g.clearance_cloud_topic = '/cloud_registered_body'
        g.clearance_brake_acc_max, g.clearance_lookahead_s = 2.0, 0.3
        g.clearance_memory_s, g.clearance_release_m, g.clearance_yaw_rate_max = 0.0, 0.05, 0.5
        g.clearance_yaw_cap_m = 0.55
        g._init_clearance_runtime()
        g.diag_writer, g.diag_file = _Null(), _Null()
        g.pub_status = _Null()
        # sent: what timer_cb streamed (the stream tests below count these); all_sent: every
        # publish, including the immediate one fuel_cb makes for an accepted command (P1).
        self.sent, self.all_sent, self._in_tick = [], [], False
        g.pub_target = SimpleNamespace(publish=self._publish)
        self.g = g

    def tearDown(self):
        rospy.Time.now = self._orig_now

    def _publish(self, msg):
        self.all_sent.append(msg)
        if self._in_tick:
            self.sent.append(msg)

    def pose(self, x, y, z):
        p = PoseStamped()
        p.pose.position.x, p.pose.position.y, p.pose.position.z = y * 0 + x, y, z
        p.pose.orientation.w = 1.0
        self.g.current_pose = p
        # spawn is the origin, so camera_to_world(x, y, z) = (-y, x, z)

    def world_pose(self, xw, yw, zw):
        self.pose(yw, -xw, zw)

    def cmd(self, xw, yw, zw):
        m = PositionCommand()
        m.position.x, m.position.y, m.position.z = yw, -xw, zw
        m._connection_header = {'callerid': '/mission_bt'}
        return m

    def state(self, armed=True, mode='OFFBOARD', connected=True):
        st = State()
        st.armed, st.mode, st.connected = armed, mode, connected
        self.g.state_cb(st)

    def tick(self):
        self._in_tick = True
        try:
            self.g.timer_cb(None)
        finally:
            self._in_tick = False

    # -- fix 1 -------------------------------------------------------------------------------
    def test_landing_stale_range_descent_accepted(self):
        g = self.g
        g.landing = True
        self.world_pose(0.0, 0.0, 0.3)
        g.last_range_time = rospy.Time.from_sec(self.t - 5)
        g.fuel_cb(self.cmd(0.0, 0.0, 0.1))
        self.assertEqual(g.accepted_count, 1)
        self.assertAlmostEqual(g.last_valid_pos_world[2], 0.1)

    def test_not_landing_stale_range_still_rejected(self):
        g = self.g
        self.world_pose(0.0, 0.0, 1.5)
        g.last_range_time = rospy.Time.from_sec(self.t - 5)
        g.fuel_cb(self.cmd(0.0, 0.0, 1.5))
        self.assertEqual(g.accepted_count, 0)
        self.assertEqual(g.rejected_count, 1)

    def test_landing_stale_range_climb_command_rejected(self):
        g = self.g
        g.landing = True
        self.world_pose(0.0, 0.0, 0.3)
        g.last_range_time = rospy.Time.from_sec(self.t - 5)
        g.fuel_cb(self.cmd(0.0, 0.0, 1.5))
        self.assertEqual(g.accepted_count, 0)

    def test_landing_command_z_capped_at_pose(self):
        g = self.g
        g.landing = True
        self.world_pose(0.0, 0.0, 0.8)
        g.fuel_cb(self.cmd(0.0, 0.0, 1.5))
        self.assertEqual(g.accepted_count, 1)
        self.assertLessEqual(g.last_valid_pos_world[2], 0.8 + 1e-9)

    def test_landing_fallback_hold_never_climbs(self):
        g = self.g
        g.landing = True
        self.world_pose(0.0, 0.0, 0.05)
        self.t += 10                      # no valid command for a long time
        self.tick()
        self.assertEqual(len(self.sent), 1)
        self.assertLessEqual(self.sent[0].position.z, 0.05 + 1e-9)

    def test_not_landing_fallback_hold_unchanged(self):
        g = self.g
        self.world_pose(0.0, 0.0, 0.05)
        self.tick()
        self.assertAlmostEqual(self.sent[0].position.z, 1.5)

    def test_landing_stale_vision_holds_pose_then_stops_streaming(self):
        g = self.g
        g.landing = True
        self.state()
        self.world_pose(0.0, 0.0, 0.5)
        g.fuel_cb(self.cmd(0.0, 0.0, 0.4))
        self.assertEqual(g.accepted_count, 1)
        g.last_vision_time = rospy.Time.from_sec(self.t)
        g.last_range_time = rospy.Time.from_sec(self.t + 100)   # keep range fresh
        self.t += 1.5                     # vision 1.5 s old: stale (>1.0) but < 1.0 + 1.0
        g.fuel_cb(self.cmd(0.0, 0.0, 0.4))
        self.assertEqual(g.accepted_count, 1)                  # rejected: vision stale
        self.tick()
        self.assertEqual(len(self.sent), 1)                    # still holding
        self.assertLessEqual(self.sent[0].position.z, 0.5)
        self.t += 0.6                     # vision age 2.1 > vision_timeout + 1.0 = 2.0
        self.tick()
        self.assertEqual(len(self.sent), 1)                    # nothing more published

    # -- mission node watchdog (fault test M) ----------------------------------------------
    def fly(self, hb=True):
        """Airborne in OFFBOARD at 1.5 m with a command accepted and (optionally) a heartbeat."""
        g = self.g
        self.state()
        self.world_pose(0.0, 0.0, 1.5)
        g.fuel_cb(self.cmd(0.0, 0.0, 1.5))
        if hb:
            g.heartbeat_cb(None)

    def test_mission_never_seen_never_trips(self):
        g = self.g
        self.fly(hb=False)
        self.t += 30.0
        g.last_vision_time = g.last_range_time = rospy.Time.from_sec(self.t)
        g.fuel_cb(self.cmd(0.0, 0.0, 1.5))
        self.tick()
        self.assertFalse(g.mission_lost)
        self.assertFalse(g.stream_stopped)
        self.assertEqual(g.accepted_count, 2)

    def test_mission_heartbeat_ok_no_trip(self):
        g = self.g
        self.fly()
        self.t += 0.8
        self.tick()
        self.assertFalse(g.mission_lost)

    def test_mission_lost_airborne_drops_planner_holds_then_stops(self):
        g = self.g
        self.fly()
        self.world_pose(0.0, 1.0, 1.5)
        self.t += 1.2                                   # heartbeat silent > 1.0 s
        g.last_vision_time = g.last_range_time = rospy.Time.from_sec(self.t)
        n = g.accepted_count
        g.fuel_cb(self.cmd(0.0, 3.0, 1.5))             # FUEL keeps publishing
        self.assertTrue(g.mission_lost)
        self.assertEqual(g.accepted_count, n)          # not forwarded
        self.assertEqual(len(self.all_sent), n)
        self.tick()                                     # braking hold at the trip pose
        self.assertEqual(len(self.sent), 1)
        h = self.sent[0]
        self.assertAlmostEqual(h.position.x, 1.0)       # world y=1 -> camera x=1
        self.assertAlmostEqual(h.position.z, 1.5)
        self.assertEqual((h.velocity.x, h.velocity.y, h.velocity.z), (0.0, 0.0, 0.0))
        self.assertTrue(h.type_mask & feg.PositionTarget.IGNORE_VX)
        self.t += 1.0
        self.tick()
        self.assertEqual(len(self.sent), 2)             # still holding inside the hold window
        self.t += 1.0                                   # 2.2 s after the trip > 1.5 s
        g.last_vision_time = g.last_range_time = rospy.Time.from_sec(self.t)
        self.tick()
        self.tick()
        self.assertEqual(len(self.sent), 2)             # stream stopped -> PX4 failsafe lands
        self.assertTrue(g.stream_stopped)

    def test_mission_lost_is_latched_when_heartbeat_returns(self):
        g = self.g
        self.fly()
        self.t += 1.2
        g.last_vision_time = g.last_range_time = rospy.Time.from_sec(self.t)
        g.fuel_cb(self.cmd(0.0, 0.0, 1.5))
        self.assertTrue(g.mission_lost)
        g.heartbeat_cb(None)                            # restarted mission node
        n = g.accepted_count
        g.fuel_cb(self.cmd(0.0, 0.0, 1.5))
        self.assertTrue(g.mission_lost)
        self.assertEqual(g.accepted_count, n)
        self.assertFalse(g._stop_streaming(rospy.Time.now()))   # still in the hold window
        self.t += 2.0
        self.assertTrue(g._stop_streaming(rospy.Time.now()))
        g.heartbeat_cb(None)
        g.fuel_cb(self.cmd(0.0, 0.0, 1.5))
        self.assertEqual(g.accepted_count, n)           # stream_stopped never cleared

    def test_fcu_link_drop_does_not_clear_latches(self):
        """mavros reports connected=False, armed=False on a link drop; latches must hold."""
        self.g.stream_stopped = True
        self.g.mission_lost = True
        self.state(armed=False, mode='OFFBOARD', connected=False)
        self.g._stop_streaming(rospy.Time.now())
        self.assertTrue(self.g.stream_stopped)
        self.assertTrue(self.g.mission_lost)

    def test_mission_lost_clears_on_disarm(self):
        g = self.g
        self.fly()
        self.t += 1.2
        g.fuel_cb(self.cmd(0.0, 0.0, 1.5))
        self.assertTrue(g.mission_lost)
        self.state(armed=False)
        self.tick()
        self.assertFalse(g.mission_lost)
        self.assertEqual(g.last_mission_hb.to_sec(), 0.0)

    def test_mission_lost_on_ground_does_not_trip(self):
        g = self.g
        self.state()
        self.world_pose(0.0, 0.0, 0.2)
        g.heartbeat_cb(None)
        self.t += 5.0
        g.last_vision_time = g.last_range_time = rospy.Time.from_sec(self.t)
        g.fuel_cb(self.cmd(0.0, 0.0, 1.5))
        self.tick()
        self.assertFalse(g.mission_lost)

    def test_mission_lost_not_offboard_does_not_trip(self):
        g = self.g
        self.state(mode='AUTO.LOITER')
        self.world_pose(0.0, 0.0, 1.5)
        g.heartbeat_cb(None)
        self.t += 5.0
        g.last_vision_time = g.last_range_time = rospy.Time.from_sec(self.t)
        g.fuel_cb(self.cmd(0.0, 0.0, 1.5))
        self.tick()
        self.assertFalse(g.mission_lost)

    def test_mission_watchdog_disabled_by_zero_timeout(self):
        g = self.g
        g.mission_hb_timeout = 0.0
        self.fly()
        self.t += 30.0
        g.last_vision_time = g.last_range_time = rospy.Time.from_sec(self.t)
        g.fuel_cb(self.cmd(0.0, 0.0, 1.5))
        self.assertFalse(g.mission_lost)

    # -- fix 2 -------------------------------------------------------------------------------
    def test_stream_stops_after_command_loss_in_offboard(self):
        g = self.g
        self.state()
        self.world_pose(0.0, 0.0, 1.5)
        g.fuel_cb(self.cmd(0.0, 0.0, 1.5))
        self.assertEqual(g.accepted_count, 1)
        self.t += 2.0
        self.tick()
        self.assertEqual(len(self.sent), 1)
        self.t += 1.5                     # 3.5 s since the last command
        self.tick()
        self.tick()
        self.assertEqual(len(self.sent), 1)
        self.assertTrue(g.stream_stopped)

    def test_stream_resumes_when_commands_return(self):
        g = self.g
        self.state()
        self.world_pose(0.0, 0.0, 1.5)
        g.fuel_cb(self.cmd(0.0, 0.0, 1.5))
        self.t += 5
        g.last_vision_time = g.last_range_time = rospy.Time.from_sec(self.t)
        self.tick()
        self.assertTrue(g.stream_stopped)
        g.fuel_cb(self.cmd(0.0, 0.0, 1.5))
        self.assertEqual(len(self.all_sent), 2)     # fuel_cb publishes at once (timer then skips)
        self.tick()
        self.assertEqual(len(self.sent), 0)
        self.t += 0.2
        self.tick()
        self.assertEqual(len(self.sent), 1)         # stale again: timer streams the hold
        self.assertFalse(g.stream_stopped)

    def test_startup_streams_before_any_command(self):
        g = self.g
        self.state(armed=True, mode='AUTO.TAKEOFF')
        self.t += 30
        self.tick()
        self.state(armed=True, mode='OFFBOARD')
        self.t += 30                      # OFFBOARD with no command ever seen: keep streaming
        self.tick()
        self.assertEqual(len(self.sent), 2)

    def test_not_offboard_keeps_streaming(self):
        g = self.g
        self.state(armed=True, mode='AUTO.TAKEOFF')
        self.world_pose(0.0, 0.0, 1.0)
        g.fuel_cb(self.cmd(0.0, 0.0, 1.5))
        self.t += 10
        self.tick()
        self.assertEqual(len(self.sent), 1)

    def test_on_ground_disarmed_keeps_streaming_and_resets(self):
        g = self.g
        self.state(armed=False, mode='OFFBOARD')
        self.world_pose(0.0, 0.0, 0.0)
        g.fuel_cb(self.cmd(0.0, 0.0, 1.5))
        self.t += 10
        self.tick()
        self.assertEqual(len(self.sent), 1)
        self.assertEqual(g.last_valid_time.to_sec(), 0.0)

    def test_offboard_entry_gets_grace_period(self):
        g = self.g
        self.state(armed=True, mode='AUTO.TAKEOFF')
        self.world_pose(0.0, 0.0, 1.5)
        g.fuel_cb(self.cmd(0.0, 0.0, 1.5))
        self.t += 10                      # old command, then the OFFBOARD switch
        self.state(armed=True, mode='OFFBOARD')
        self.tick()
        self.assertEqual(len(self.sent), 1)
        self.assertFalse(g.stream_stopped)

    def test_owner_planner_silent_keeps_streaming(self):
        g = self.g
        self.state()
        self.world_pose(0.0, 0.0, 1.5)
        g.fuel_cb(self.cmd(0.0, 0.0, 1.5))
        g.cmd_owner = 'planner'
        self.t += 10
        self.tick()
        self.assertEqual(len(self.sent), 1)
        self.assertFalse(g.stream_stopped)

    def test_owner_mission_commands_rejected_keeps_streaming(self):
        g = self.g
        self.state()
        self.world_pose(0.0, 0.0, 1.5)
        g.fuel_cb(self.cmd(0.0, 0.0, 1.5))
        for _ in range(8):
            self.t += 1.0
            g.last_vision_time = g.last_range_time = rospy.Time.from_sec(self.t)
            g.fuel_cb(self.cmd(9.0, 0.0, 1.5))     # out of bounds: rejected, but alive
            self.tick()
        self.assertEqual(g.accepted_count, 1)
        self.assertEqual(len(self.sent), 8)

    def test_owner_mission_silent_3s_stops(self):
        g = self.g
        self.state()
        self.world_pose(0.0, 0.0, 1.5)
        g.fuel_cb(self.cmd(0.0, 0.0, 1.5))
        self.t += 3.5
        self.tick()
        self.assertEqual(len(self.sent), 0)
        self.assertTrue(g.stream_stopped)

    def test_lease_back_to_mission_restarts_the_clock(self):
        # Mission commands, then FUEL owns the lease and goes silent for 4 s (stop handshake); the
        # lease returning to the mission must not stop the stream before its commands arrive.
        g = self.g
        self.state()
        self.world_pose(0.0, 0.0, 1.5)
        g.fuel_cb(self.cmd(0.0, 0.0, 1.5))
        g.owner_cb(String(data='planner'))
        self.t += 4.0
        self.tick()
        self.assertFalse(g.stream_stopped)
        g.owner_cb(String(data='mission'))
        self.t += 0.05
        self.tick()
        self.assertFalse(g.stream_stopped)
        self.t += 3.5
        self.tick()
        self.assertTrue(g.stream_stopped)

    def test_disarm_clears_landing(self):
        g = self.g
        g.landing = True
        self.state(armed=False, mode='AUTO.LAND')
        self.tick()
        self.assertFalse(g.landing)

    # -- fix 3 -------------------------------------------------------------------------------
    def test_landing_descent_near_wall_passes(self):
        g = self.g
        g.landing = True
        self.world_pose(6.9, 0.0, 0.6)    # inside the 0.2 m margin (eff max 7.0 here: 6.9 ok)
        g.eff_xw_max = 6.8                # pose now beyond the effective limit
        g.fuel_cb(self.cmd(6.9, 0.0, 0.4))
        self.assertEqual(g.accepted_count, 1)

    def test_not_landing_near_wall_still_rejected(self):
        g = self.g
        self.world_pose(6.9, 0.0, 1.5)
        g.eff_xw_max = 6.8
        g.fuel_cb(self.cmd(6.9, 0.0, 1.5))
        self.assertEqual(g.accepted_count, 0)

    def test_landing_lateral_move_toward_wall_still_rejected(self):
        g = self.g
        g.landing = True
        self.world_pose(6.0, 0.0, 0.6)
        g.fuel_cb(self.cmd(7.5, 0.0, 0.4))
        self.assertEqual(g.accepted_count, 0)

    # -- P1: velocity feed-forward reaches PX4 -----------------------------------------------
    def test_accepted_command_publishes_at_once_with_velocity(self):
        g = self.g
        self.world_pose(0.0, 0.0, 1.5)
        m = self.cmd(0.0, 2.0, 1.5)       # 2 m ahead: step limiter -> 0.5 m
        m.velocity.x, m.velocity.y = 0.6, 0.0      # camera_init x = world +y
        g.fuel_cb(m)
        self.assertEqual(g.accepted_count, 1)
        self.assertEqual(len(self.all_sent), 1)               # published by fuel_cb, no timer needed
        t = self.all_sent[0]
        for bit in (PositionTarget.IGNORE_VX, PositionTarget.IGNORE_VY, PositionTarget.IGNORE_VZ):
            self.assertEqual(t.type_mask & bit, 0)
        self.assertAlmostEqual(t.velocity.x, 0.6)
        self.assertTrue(t.type_mask & PositionTarget.IGNORE_YAW_RATE)

    def test_timer_skips_while_command_is_fresh(self):
        g = self.g
        self.world_pose(0.0, 0.0, 1.5)
        g.fuel_cb(self.cmd(0.0, 0.3, 1.5))
        self.assertEqual(len(self.all_sent), 1)
        self.t += 0.10
        self.tick()
        self.assertEqual(len(self.all_sent), 1)               # younger than 0.15 s: nothing sent

    def test_timer_resends_stale_command_position_only(self):
        g = self.g
        self.world_pose(0.0, 0.0, 1.5)
        m = self.cmd(0.0, 0.3, 1.5)
        m.velocity.x = 0.6
        g.fuel_cb(m)
        self.t += 0.20
        self.tick()
        self.assertEqual(len(self.all_sent), 2)
        t = self.all_sent[1]
        for bit in (PositionTarget.IGNORE_VX, PositionTarget.IGNORE_VY, PositionTarget.IGNORE_VZ):
            self.assertNotEqual(t.type_mask & bit, 0)
        self.assertEqual((t.velocity.x, t.velocity.y, t.velocity.z), (0.0, 0.0, 0.0))
        self.t += 2.0                                     # beyond the 2 s hold window: fallback hold
        self.tick()
        self.assertEqual(len(self.all_sent), 3)

    # -- P2: hook into fuel_cb ---------------------------------------------------------------
    def scan_wall_ahead(self, dist):
        """Wall straight ahead of the vehicle (yaw 0 in camera_init = world +y), body frame."""
        g = self.g
        ys = np.linspace(-1.0, 1.0, 81)
        g.clearance_pts = np.stack([np.full_like(ys, dist), ys], axis=1)
        g.clearance_near = feg.clr.nearest_obstacle(g.clearance_pts)
        g.clearance_scan_time = rospy.Time.from_sec(self.t)
        g.clearance_enable = True

    def test_clearance_clamps_setpoint_toward_wall(self):
        g = self.g
        self.world_pose(0.0, 0.0, 1.5)
        self.scan_wall_ahead(0.80)            # body x forward = world +y
        g.fuel_cb(self.cmd(0.0, 0.5, 1.5))    # 0.5 m ahead would end 0.30 m from the wall
        self.assertEqual(g.accepted_count, 1)
        self.assertEqual(g.clearance_event_count, 1)
        # camera_init x = world y = body forward (yaw 0 + pi/2 world -> body x is world +y)
        self.assertLessEqual(self.all_sent[0].position.x, 0.80 - 0.32 + 1e-6)
        self.assertGreater(self.all_sent[0].position.x, 0.40)

    def test_clearance_caps_velocity_toward_wall(self):
        g = self.g
        self.world_pose(0.0, 0.0, 1.5)
        self.scan_wall_ahead(0.50)            # d_min 0.50 -> cap 1.2 * 0.18 = 0.216 m/s
        m = self.cmd(0.0, 0.0, 1.5)
        m.velocity.x = 0.8
        g.fuel_cb(m)
        self.assertAlmostEqual(self.all_sent[0].velocity.x, 0.216, places=3)

    def test_clearance_stale_scan_is_ignored(self):
        g = self.g
        self.world_pose(0.0, 0.0, 1.5)
        self.scan_wall_ahead(0.80)
        self.t += 0.5                         # scan 0.5 s old > 0.3 s
        g.last_vision_time = g.last_range_time = rospy.Time.from_sec(self.t)
        g.fuel_cb(self.cmd(0.0, 0.5, 1.5))
        self.assertEqual(g.clearance_event_count, 0)
        self.assertAlmostEqual(self.all_sent[0].position.x, 0.5)

    def test_clearance_stale_needs_wall_time_too(self):
        # 2026-11-22: a sim /clock jump makes the scan look 0.5 s old with ~0 wall time elapsed:
        # the check stays on until the scan has been stale for clearance_stale_wall_s of wall time.
        from unittest import mock
        g = self.g
        g.clearance_stale_wall_s = 0.25
        wall = [100.0]
        with mock.patch.object(feg.time, 'monotonic', side_effect=lambda: wall[0]):
            self.world_pose(0.0, 0.0, 1.5)
            self.scan_wall_ahead(0.80)
            self.t += 0.5                     # sim jump, wall frozen
            g.last_vision_time = g.last_range_time = rospy.Time.from_sec(self.t)
            g.fuel_cb(self.cmd(0.0, 0.5, 1.5))
            self.assertEqual(g.clearance_event_count, 1)          # still clamped on the last scan
            self.assertLessEqual(self.all_sent[0].position.x, 0.80 - 0.32 + 1e-6)
            self.assertTrue(g.clearance_snapshot()['active'])
            wall[0] += 0.30                   # stale for 0.30 s of wall time -> off, as before
            self.t += 0.3
            g.last_vision_time = g.last_range_time = rospy.Time.from_sec(self.t)
            g.fuel_cb(self.cmd(0.0, 0.5, 1.5))
            self.assertEqual(g.clearance_event_count, 1)
            self.assertAlmostEqual(self.all_sent[1].position.x, 0.5)
            self.assertFalse(g.clearance_snapshot()['active'])
            self.scan_wall_ahead(0.80)        # a fresh scan clears the wall-time timer
            g.fuel_cb(self.cmd(0.0, 0.5, 1.5))
            self.assertIsNone(getattr(g, '_clr_stale_wall0', None))
            self.assertEqual(g.clearance_event_count, 2)

    def test_clearance_disabled_or_landing_is_ignored(self):
        g = self.g
        self.world_pose(0.0, 0.0, 1.5)
        self.scan_wall_ahead(0.80)
        g.clearance_enable = False
        g.fuel_cb(self.cmd(0.0, 0.5, 1.5))
        self.assertAlmostEqual(self.all_sent[0].position.x, 0.5)
        g.clearance_enable = True
        g.landing = True
        g.fuel_cb(self.cmd(0.0, 0.5, 1.5))
        self.assertAlmostEqual(self.all_sent[1].position.x, 0.5)

    def test_clearance_follows_vehicle_yaw(self):
        g = self.g
        self.world_pose(0.0, 0.0, 1.5)
        g.current_pose.pose.orientation.z = math.sin(math.pi / 4)   # camera_init yaw +90 deg
        g.current_pose.pose.orientation.w = math.cos(math.pi / 4)   # body x = camera_init +y = world -x
        self.scan_wall_ahead(0.80)                                  # wall at world x = -0.8
        g.fuel_cb(self.cmd(-0.5, 0.0, 1.5))
        self.assertEqual(g.clearance_event_count, 1)
        xw = -self.all_sent[0].position.y                               # camera_to_world, origin spawn
        self.assertGreaterEqual(xw, -(0.80 - 0.32) - 1e-6)

    def test_clearance_no_scan_in_flight_warns_and_reports(self):
        g = self.g
        g.clearance_enable = True
        self.state()                                   # armed, OFFBOARD
        self.world_pose(0.0, 0.0, 1.5)
        warns = []
        orig = rospy.logwarn_throttle
        rospy.logwarn_throttle = lambda period, msg, *a, **k: warns.append((period, msg))
        statuses = []
        g.pub_status = SimpleNamespace(publish=statuses.append)
        try:
            g.fuel_cb(self.cmd(0.0, 0.3, 1.5))
        finally:
            rospy.logwarn_throttle = orig
        self.assertEqual(g.accepted_count, 1)
        self.assertEqual(g.clearance_state, 'NO_SCAN')
        self.assertTrue(any('CLEARANCE INACTIVE' in m and period == 10.0 for period, m in warns))
        self.assertIn('CLEARANCE_NO_SCAN', statuses[-1])
        # stale scan: same, different state
        self.scan_wall_ahead(2.0)
        self.t += 0.5
        g.last_vision_time = g.last_range_time = rospy.Time.from_sec(self.t)
        g.fuel_cb(self.cmd(0.0, 0.3, 1.5))
        self.assertEqual(g.clearance_state, 'STALE')
        self.assertIn('CLEARANCE_STALE', statuses[-1])

    def test_clearance_no_scan_on_ground_is_quiet(self):
        g = self.g
        g.clearance_enable = True
        self.state(armed=False, mode='AUTO.TAKEOFF')
        self.world_pose(0.0, 0.0, 1.5)
        g.fuel_cb(self.cmd(0.0, 0.3, 1.5))
        self.assertEqual(g.clearance_state, 'OK')

    def test_cloud_cb_uses_header_stamp_and_caches_nearest(self):
        g = self.g
        m = PointCloud2()
        m.header.stamp = rospy.Time.from_sec(self.t - 0.2)
        pts = np.array([[0.8, 0.0, 0.0], [0.0, 1.5, 0.0]], dtype=np.float32)
        m.height, m.width, m.point_step = 1, 2, 12
        m.row_step = 24
        m.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                    for i, n in enumerate('xyz')]
        m.data = pts.tobytes()
        g.cloud_cb(m)
        self.assertAlmostEqual(g.clearance_scan_time.to_sec(), self.t - 0.2)
        self.assertAlmostEqual(g.clearance_near[0], 0.8, places=5)
        m.header.stamp = rospy.Time(0)                # no stamp: falls back to receipt time
        g.cloud_cb(m)
        self.assertAlmostEqual(g.clearance_scan_time.to_sec(), self.t)

    def _cloud(self, pts):
        m = PointCloud2()
        m.header.stamp = rospy.Time.from_sec(self.t)
        pts = np.array(pts, dtype=np.float32)
        m.height, m.width, m.point_step = 1, len(pts), 12
        m.row_step = 12 * len(pts)
        m.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                    for i, n in enumerate('xyz')]
        m.data = pts.tobytes()
        return m

    def test_z_band_keeps_rotor_height_at_cruise_drops_it_near_floor(self):
        g = self.g
        m = self._cloud([[0.8, 0.0, -0.25]])               # 0.25 m below the LiDAR
        self.world_pose(0.0, 0.0, 1.5)
        g.cloud_cb(m)
        self.assertEqual(g.clearance_pts.shape[0], 1)
        self.world_pose(0.0, 0.0, 0.30)                    # z_min -> -0.20: floor returns out
        g.cloud_cb(m)
        self.assertEqual(g.clearance_pts.shape[0], 0)
        self.assertAlmostEqual(g.clearance_z_min_used, -0.20)

    def test_diag_rows_carry_clearance_fields(self):
        g = self.g
        rows = []
        g.diag_writer = SimpleNamespace(writerow=rows.append)
        self.world_pose(0.0, 0.0, 1.5)
        g.fuel_cb(self.cmd(0.0, 0.3, 1.5))                 # no scan yet: blank clr_* columns
        self.assertEqual(rows[-1][24:32], [''] * 8)   # 2026-11-17 smooth B: 5 columns follow
        self.scan_wall_ahead(0.80)
        g.clearance_scan_time = rospy.Time.from_sec(self.t - 0.1)
        g.fuel_cb(self.cmd(0.0, 0.3, 1.5))
        row = rows[-1]
        self.assertEqual(len(row), 39)                     # 2026-11-18 rear: was 37 (smooth B: 32)
        self.assertAlmostEqual(row[24], 0.80, places=3)
        self.assertAlmostEqual(row[25], -1.0, places=3)    # away from the wall: body -x
        self.assertAlmostEqual(row[26], 0.0, places=3)
        self.assertAlmostEqual(row[27], 0.1, places=3)
        self.assertEqual(row[28], 81)
        g._diag_row([1.0, 'REJECT', 'X'])                  # short rows are padded, clr at the end
        self.assertEqual(len(rows[-1]), 39)                # 2026-11-18 rear: was 37 (smooth B: 32)
        self.assertEqual(rows[-1][3:24], [''] * 21)
        self.assertEqual(rows[-1][28], 81)

    def test_accel_passed_through_with_consistent_type_mask(self):
        g = self.g
        self.world_pose(0.0, 0.0, 1.5)
        m = self.cmd(0.0, 0.3, 1.5)
        m.velocity.x = 0.4
        m.acceleration.x, m.acceleration.y, m.acceleration.z = 0.7, -0.2, 0.1
        g.fuel_cb(m)
        t = self.all_sent[0]
        self.assertEqual((t.acceleration_or_force.x, t.acceleration_or_force.y,
                          t.acceleration_or_force.z), (0.7, -0.2, 0.1))
        for bit in (PositionTarget.IGNORE_AFX, PositionTarget.IGNORE_AFY,
                    PositionTarget.IGNORE_AFZ, PositionTarget.IGNORE_VX,
                    PositionTarget.IGNORE_PX):
            self.assertEqual(t.type_mask & bit, 0)
        self.assertTrue(t.type_mask & PositionTarget.IGNORE_YAW_RATE)

    def test_accel_zeroed_in_hold_resend(self):
        g = self.g
        self.world_pose(0.0, 0.0, 1.5)
        m = self.cmd(0.0, 0.3, 1.5)
        m.acceleration.x = 0.7
        g.fuel_cb(m)
        self.t += 0.20
        self.tick()
        t = self.all_sent[1]
        for bit in (PositionTarget.IGNORE_AFX, PositionTarget.IGNORE_AFY, PositionTarget.IGNORE_AFZ):
            self.assertNotEqual(t.type_mask & bit, 0)
        self.assertEqual(t.acceleration_or_force.x, 0.0)

    def test_accel_zeroed_in_mission_lost_hold(self):
        g = self.g
        self.world_pose(0.0, 0.0, 1.5)
        g.mission_lost, g.mission_lost_hold = True, (0.0, 0.0, 1.5, 0.0)
        g.mission_lost_since = rospy.Time.from_sec(self.t)
        self.state()
        g.last_mission_hb = rospy.Time.from_sec(self.t)
        self.tick()
        t = self.all_sent[-1]
        for bit in (PositionTarget.IGNORE_AFX, PositionTarget.IGNORE_AFY, PositionTarget.IGNORE_AFZ):
            self.assertNotEqual(t.type_mask & bit, 0)
        self.assertEqual(t.acceleration_or_force.x, 0.0)

    def test_accel_toward_wall_zeroed_when_clearance_cap_active(self):
        g = self.g
        self.world_pose(0.0, 0.0, 1.5)
        self.scan_wall_ahead(0.50)            # wall ahead (body x = camera_init x)
        m = self.cmd(0.0, 0.0, 1.5)
        m.acceleration.x, m.acceleration.y = 0.8, 0.3      # toward wall + along wall
        g.fuel_cb(m)
        t = self.all_sent[0]
        self.assertAlmostEqual(t.acceleration_or_force.x, 0.0, places=6)
        self.assertAlmostEqual(t.acceleration_or_force.y, 0.3, places=6)
        m2 = self.cmd(0.0, 0.0, 1.5)
        m2.acceleration.x = -0.8                            # away from the wall: kept
        g.fuel_cb(m2)
        self.assertAlmostEqual(self.all_sent[1].acceleration_or_force.x, -0.8, places=6)

    def test_accel_magnitude_clamped(self):
        g = self.g
        self.world_pose(0.0, 0.0, 1.5)
        m = self.cmd(0.0, 0.3, 1.5)
        m.acceleration.x, m.acceleration.y, m.acceleration.z = 3.0, 4.0, 2.0
        g.fuel_cb(m)
        a = self.all_sent[0].acceleration_or_force
        self.assertAlmostEqual(math.hypot(a.x, a.y), 1.0, places=6)
        self.assertAlmostEqual(a.x / a.y, 0.75, places=6)        # direction kept
        self.assertAlmostEqual(a.z, 0.5, places=6)

    def test_accel_zero_and_ignored_while_landing(self):
        g = self.g
        self.world_pose(0.0, 0.0, 1.5)
        g.landing = True
        m = self.cmd(0.0, 0.3, 1.5)
        m.acceleration.x, m.acceleration.y, m.acceleration.z = 0.5, 0.2, -0.3
        g.fuel_cb(m)
        t = self.all_sent[0]
        self.assertEqual((t.acceleration_or_force.x, t.acceleration_or_force.y,
                          t.acceleration_or_force.z), (0.0, 0.0, 0.0))
        for bit in (PositionTarget.IGNORE_AFX, PositionTarget.IGNORE_AFY, PositionTarget.IGNORE_AFZ):
            self.assertNotEqual(t.type_mask & bit, 0)

    def test_accel_sector_cap_in_corner(self):
        g = self.g
        self.world_pose(0.0, 0.0, 1.5)
        front = np.stack([np.full(41, 0.50), np.linspace(-0.5, 0.5, 41)], axis=1)
        side = np.stack([np.linspace(-0.5, 0.5, 41), np.full(41, 0.45)], axis=1)  # left wall
        g.clearance_pts = np.concatenate([front, side])
        g.clearance_near = feg.clr.nearest_obstacle(g.clearance_pts)
        g.clearance_sectors = feg.clr.sector_obstacles(g.clearance_pts, 0.60)
        g.clearance_scan_time = rospy.Time.from_sec(self.t)
        g.clearance_enable = True
        m = self.cmd(0.0, 0.0, 1.5)
        m.acceleration.x, m.acceleration.y = 0.4, 0.4     # body x fwd (front wall), +y left (side wall)
        g.fuel_cb(m)
        a = self.all_sent[0].acceleration_or_force
        self.assertLess(a.x, 0.1)                          # front wall seen (nearest-only: 0.4)
        self.assertLess(a.y, 0.1)                          # and the side wall

    def test_nan_accel_rejected(self):
        g = self.g
        self.world_pose(0.0, 0.0, 1.5)
        m = self.cmd(0.0, 0.3, 1.5)
        m.acceleration.y = float('nan')
        g.fuel_cb(m)
        self.assertEqual(g.accepted_count, 0)
        self.assertEqual(g.rejected_count, 1)
        self.assertEqual(len(self.all_sent), 0)

    def test_non_finite_command_rejected(self):
        g = self.g
        self.world_pose(0.0, 0.0, 1.5)
        for field in ('px', 'vx', 'yaw'):
            m = self.cmd(0.0, 0.3, 1.5)
            if field == 'px':
                m.position.x = float('nan')
            elif field == 'vx':
                m.velocity.x = float('inf')
            else:
                m.yaw = float('nan')
            g.fuel_cb(m)
        self.assertEqual(g.accepted_count, 0)
        self.assertEqual(g.rejected_count, 3)
        self.assertEqual(len(self.all_sent), 0)


    # -- issue 2 wall-contact fixes (2026-11-12) ------------------------------------------------
    def set_vel(self, vx_fwd, vy_left=0.0):
        """Measured vehicle velocity, body axes at yaw 0 (camera_init x = forward, y = left)."""
        self.g.pose_vel_c = (vx_fwd, vy_left)
        self.g.pose_vel_time = rospy.Time.from_sec(self.t)

    def test_pose_cb_derives_velocity_from_pose(self):
        g = self.g
        for i in range(30):
            p = PoseStamped()
            p.header.stamp = rospy.Time.from_sec(self.t + 0.02 * i)
            p.pose.position.x = 0.5 * 0.02 * i
            p.pose.orientation.w = 1.0
            g.pose_cb(p)
        self.assertAlmostEqual(g.pose_vel_c[0], 0.5, places=3)
        self.assertAlmostEqual(g.pose_vel_c[1], 0.0, places=3)

    def test_brake_accel_added_after_ff_cap(self):
        g = self.g
        g.max_accel_ff_xy = 0.1                                # tiny FF cap must not clip the brake
        self.world_pose(0.0, 0.0, 1.5)
        self.scan_wall_ahead(0.55)
        self.set_vel(0.5)
        m = self.cmd(0.0, 0.0, 1.5)
        m.acceleration.x = 0.8                                  # toward the wall: zeroed
        g.fuel_cb(m)
        t = self.all_sent[0]
        # camera_init x = body forward; the brake points away from the wall: negative x
        self.assertAlmostEqual(t.acceleration_or_force.x, -0.25 / (2 * (0.55 - 0.32)), places=6)
        self.assertLess(t.acceleration_or_force.x, -0.1)       # more than the FF cap alone
        self.assertEqual(t.type_mask & PositionTarget.IGNORE_AFX, 0)

    def test_brake_does_not_apply_when_not_closing(self):
        g = self.g
        self.world_pose(0.0, 0.0, 1.5)
        self.scan_wall_ahead(0.55)
        self.set_vel(-0.5)                                      # moving away
        g.fuel_cb(self.cmd(0.0, 0.0, 1.5))
        self.assertAlmostEqual(self.all_sent[0].acceleration_or_force.x, 0.0, places=9)
        self.set_vel(0.0)                                       # hovering
        g.fuel_cb(self.cmd(0.0, 0.0, 1.5))
        self.assertAlmostEqual(self.all_sent[1].acceleration_or_force.x, 0.0, places=9)

    def test_brake_off_with_stale_or_missing_velocity_and_while_landing(self):
        g = self.g
        self.world_pose(0.0, 0.0, 1.5)
        self.scan_wall_ahead(0.55)
        g.fuel_cb(self.cmd(0.0, 0.0, 1.5))                      # no velocity at all
        self.assertAlmostEqual(self.all_sent[0].acceleration_or_force.x, 0.0, places=9)
        self.set_vel(0.5)
        g.pose_vel_time = rospy.Time.from_sec(self.t - 1.0)     # stale
        g.fuel_cb(self.cmd(0.0, 0.0, 1.5))
        self.assertAlmostEqual(self.all_sent[1].acceleration_or_force.x, 0.0, places=9)
        self.set_vel(0.5)
        g.landing = True
        g.fuel_cb(self.cmd(0.0, 0.0, 1.5))
        t = self.all_sent[2]
        self.assertEqual((t.acceleration_or_force.x, t.acceleration_or_force.y), (0.0, 0.0))
        self.assertEqual(g.clr_brake_w, (0.0, 0.0))

    def test_predictive_speed_cap(self):
        g = self.g
        self.world_pose(0.0, 0.0, 1.5)
        self.scan_wall_ahead(0.55)
        m = self.cmd(0.0, 0.0, 1.5)
        m.velocity.x = 0.8
        g.fuel_cb(m)                                            # no measured velocity: plain cap
        self.assertAlmostEqual(self.all_sent[0].velocity.x, 1.2 * (0.55 - 0.32), places=6)
        self.set_vel(0.5)                                       # predicted d = 0.55 - 0.15 = 0.40
        g.fuel_cb(m)
        self.assertAlmostEqual(self.all_sent[1].velocity.x, 1.2 * (0.40 - 0.32), places=6)
        g.clearance_lookahead_s = 0.0
        g.fuel_cb(m)
        self.assertAlmostEqual(self.all_sent[2].velocity.x, 1.2 * (0.55 - 0.32), places=6)

    def test_diag_rows_carry_brake_fields(self):
        g = self.g
        rows = []
        g.diag_writer = SimpleNamespace(writerow=rows.append)
        self.world_pose(0.0, 0.0, 1.5)
        self.scan_wall_ahead(0.55)
        self.set_vel(0.5)
        g.fuel_cb(self.cmd(0.0, 0.0, 1.5))
        row = rows[-1]
        self.assertEqual(len(row), 39)                          # 2026-11-18 rear: was 37 (smooth B: 32)
        self.assertAlmostEqual(row[29], -0.25 / 0.46, places=3)     # clr_brake_ax (camera_init x)
        self.assertAlmostEqual(row[30], 0.0, places=3)
        self.assertAlmostEqual(row[31], 0.5, places=3)              # clr_vn

    def hold_setup(self, wall):
        """Airborne, a command 0.4 m ahead accepted with no wall, then a fresh scan with the wall."""
        g = self.g
        g.cmd_owner = None
        self.state()
        self.world_pose(0.0, 0.0, 1.5)
        g.fuel_cb(self.cmd(0.0, 0.4, 1.5))
        self.t += 0.2
        g.last_vision_time = g.last_range_time = rospy.Time.from_sec(self.t)
        g.last_valid_time = rospy.Time.from_sec(self.t - 0.2)
        self.scan_wall_ahead(wall)
        g.clearance_scan_time = rospy.Time.from_sec(self.t)
        self.all_sent.clear()

    def test_gap_hold_is_clamped_by_clearance(self):
        g = self.g
        self.hold_setup(0.50)                    # hold point 0.4 ahead, wall 0.10 beyond it
        self.tick()
        self.assertEqual(len(self.sent), 1)
        self.assertLessEqual(self.sent[0].position.x, 0.50 - 0.32 + 1e-6)   # clamp step is 5 cm
        self.assertGreater(self.sent[0].position.x, 0.10)
        self.assertTrue(self.sent[0].type_mask & PositionTarget.IGNORE_VX)
        self.assertAlmostEqual(g.last_valid_command.position.x, 0.4)   # stored command untouched

    def test_gap_hold_without_wall_unchanged(self):
        self.hold_setup(2.0)
        self.tick()
        self.assertAlmostEqual(self.sent[0].position.x, 0.4)

    def test_fallback_hold_is_pushed_off_a_wall(self):
        g = self.g
        g.cmd_owner = None
        self.state()
        self.world_pose(0.0, 0.0, 1.5)
        self.scan_wall_ahead(0.25)               # inside hard 0.32; no valid command ever
        self.tick()
        self.assertLess(self.sent[0].position.x, 0.0)             # pushed back (away from the wall)
        self.assertAlmostEqual(self.sent[0].position.x, -0.07, places=2)

    def test_hold_clearance_not_in_landing_mission_lost_or_on_ground(self):
        g = self.g
        self.hold_setup(0.50)
        g.landing = True
        self.tick()
        self.assertAlmostEqual(self.sent[0].position.x, 0.4)      # landing: untouched
        g.landing = False
        self.sent.clear()
        self.state(armed=False, mode='AUTO.TAKEOFF')              # on the ground / pre-flight
        self.scan_wall_ahead(0.25)                                 # would push a flying vehicle
        g.clearance_scan_time = rospy.Time.from_sec(self.t)
        self.tick()
        self.assertAlmostEqual(self.sent[0].position.x, 0.0)       # pose hold, no clearance push
        self.sent.clear()
        self.state()
        g.mission_lost, g.mission_lost_since = True, rospy.Time.from_sec(self.t)
        g.mission_lost_hold = (0.4, 0.0, 1.5, 0.0)
        self.tick()
        self.assertAlmostEqual(self.sent[0].position.x, 0.4)      # MISSION_LOST hold: untouched

    def test_hold_clearance_not_when_stream_stopped(self):
        g = self.g
        self.hold_setup(0.50)
        g.stream_stopped = True
        self.tick()
        self.assertEqual(len(self.sent), 0)

    def test_hysteresis_in_guard_push_holds_until_release_margin(self):
        g = self.g
        self.world_pose(0.0, 0.0, 1.5)
        self.scan_wall_ahead(0.30)
        g.fuel_cb(self.cmd(0.0, 0.0, 1.5))                         # push
        self.assertTrue(g.clr_latched)
        self.scan_wall_ahead(0.35)                                 # above hard 0.32, below 0.37
        g.fuel_cb(self.cmd(0.0, 0.0, 1.5))
        self.assertTrue(g.clr_latched)
        self.assertLess(self.all_sent[-1].position.x, 0.0)         # still pushed outward
        self.scan_wall_ahead(0.38)
        g.fuel_cb(self.cmd(0.0, 0.0, 1.5))
        self.assertFalse(g.clr_latched)
        self.assertAlmostEqual(self.all_sent[-1].position.x, 0.0, places=6)

    def test_yaw_rate_capped_near_wall_only(self):
        g = self.g
        self.world_pose(0.0, 0.0, 1.5)
        self.scan_wall_ahead(2.0)                                  # clear: normal 1.5 rad/s limit
        g.commanded_yaw, g.commanded_yaw_time = 0.0, rospy.Time.from_sec(self.t - 0.2)
        m = self.cmd(0.0, 0.0, 1.5)
        m.yaw = 1.0
        g.fuel_cb(m)
        self.assertAlmostEqual(self.all_sent[0].yaw, 0.30, places=6)
        self.assertFalse(g.clr_near_wall)
        self.scan_wall_ahead(0.50)                                 # d < slow 0.60: 0.5 rad/s
        g.commanded_yaw, g.commanded_yaw_time = 0.0, rospy.Time.from_sec(self.t - 0.2)
        g.fuel_cb(m)
        self.assertTrue(g.clr_near_wall)
        self.assertAlmostEqual(self.all_sent[1].yaw, 0.10, places=6)
        g.clearance_yaw_rate_max = 0.0                             # disabled
        g.commanded_yaw, g.commanded_yaw_time = 0.0, rospy.Time.from_sec(self.t - 0.2)
        g.fuel_cb(m)
        self.assertAlmostEqual(self.all_sent[2].yaw, 0.30, places=6)

    def test_yaw_cap_not_applied_while_landing(self):
        g = self.g
        g.landing = True
        self.world_pose(0.0, 0.0, 0.5)
        self.scan_wall_ahead(0.50)
        g.commanded_yaw, g.commanded_yaw_time = 0.0, rospy.Time.from_sec(self.t - 0.2)
        m = self.cmd(0.0, 0.0, 0.4)
        m.yaw = 1.0
        g.fuel_cb(m)
        self.assertFalse(g.clr_near_wall)
        self.assertAlmostEqual(self.all_sent[0].yaw, 0.30, places=6)

    def test_scan_memory_covers_rear_gap_and_follows_motion(self):
        g = self.g
        g.clearance_memory_s = 1.0
        self.world_pose(0.0, 0.0, 1.5)
        g.cloud_cb(self._cloud([[-0.50, 0.0, 0.0]]))               # wall 0.5 m behind
        self.assertAlmostEqual(g.clearance_near[0], 0.50, places=5)
        self.t += 0.4
        self.pose(0.2, 0.0, 1.5)                                   # drove 0.2 m forward (camera x)
        g.cloud_cb(self._cloud([[1.5, 0.0, 0.0]] * 3))                 # nothing behind in the live scan
        self.assertEqual(g.clearance_pts.shape[0], 4)
        self.assertAlmostEqual(g.clearance_near[0], 0.70, places=5)
        np.testing.assert_allclose(sorted(map(tuple, g.clearance_pts.tolist())),
                                   [(-0.70, 0.0), (1.5, 0.0), (1.5, 0.0), (1.5, 0.0)], atol=1e-5)
        # small yaw change (0.1 rad): the old point follows the rotation
        self.t += 0.1
        g.current_pose.pose.orientation.z = math.sin(0.05)
        g.current_pose.pose.orientation.w = math.cos(0.05)
        g.cloud_cb(self._cloud([[1.5, 0.0, 0.0]] * 3))
        rear = g.clearance_pts[g.clearance_pts[:, 0] < 0][0]
        np.testing.assert_allclose(rear, [-0.7 * math.cos(0.1), 0.7 * math.sin(0.1)], atol=1e-3)

    def test_scan_memory_expires_and_is_disabled_by_zero(self):
        g = self.g
        g.clearance_memory_s = 1.0
        self.world_pose(0.0, 0.0, 1.5)
        g.cloud_cb(self._cloud([[-0.50, 0.0, 0.0]]))
        self.t += 1.5                                              # older than memory_s
        g.cloud_cb(self._cloud([[1.5, 0.0, 0.0]] * 3))
        self.assertEqual(g.clearance_pts.shape[0], 3)
        g.clearance_memory_s = 0.0
        g.cloud_cb(self._cloud([[-0.50, 0.0, 0.0]]))
        self.t += 0.1
        g.cloud_cb(self._cloud([[1.5, 0.0, 0.0]] * 3))
        self.assertEqual(g.clearance_pts.shape[0], 3)

    def test_scan_memory_dropped_on_pose_jump(self):
        g = self.g
        g.clearance_memory_s = 1.0
        self.world_pose(0.0, 0.0, 1.5)
        g.cloud_cb(self._cloud([[-0.50, 0.0, 0.0]]))
        self.t += 0.1
        self.pose(5.0, 0.0, 1.5)                                   # LIO reset / jump
        g.cloud_cb(self._cloud([[1.5, 0.0, 0.0]] * 3))
        self.assertEqual(g.clearance_pts.shape[0], 3)

    def test_scan_memory_pose_step_beyond_v_dt_and_yaw_step_reset(self):
        g = self.g
        g.clearance_memory_s = 1.0
        self.world_pose(0.0, 0.0, 1.5)
        g.cloud_cb(self._cloud([[-0.50, 0.0, 0.0]]))
        self.t += 0.1
        self.pose(0.25, 0.0, 1.5)                                  # 0.25 m in 0.1 s, v = 0: > 0.3? no
        g.cloud_cb(self._cloud([[1.5, 0.0, 0.0]] * 3))
        self.assertEqual(g.clearance_pts.shape[0], 4)              # 0.25 <= 0.3: kept
        self.t += 0.1
        self.pose(0.65, 0.0, 1.5)                                  # +0.40 m, v = 0: > 0.3 -> reset
        g.cloud_cb(self._cloud([[1.5, 0.0, 0.0]] * 3))
        self.assertEqual(g.clearance_pts.shape[0], 3)
        g.cloud_cb(self._cloud([[-0.50, 0.0, 0.0]]))
        self.t += 0.1
        self.set_vel(3.0)                                          # fast flight: 0.4 m in 0.1 s is expected
        self.pose(1.05, 0.0, 1.5)
        g.cloud_cb(self._cloud([[1.5, 0.0, 0.0]] * 3))
        self.assertEqual(g.clearance_pts.shape[0], 4)
        self.t += 0.1
        self.pose(1.05, 0.0, 1.5)
        g.current_pose.pose.orientation.z = math.sin(0.1)          # yaw +0.2 rad > 0.15
        g.current_pose.pose.orientation.w = math.cos(0.1)
        g.cloud_cb(self._cloud([[1.5, 0.0, 0.0]] * 3))
        self.assertEqual(g.clearance_pts.shape[0], 3)

    def test_scan_memory_not_used_where_live_scan_covers(self):
        g = self.g
        g.clearance_memory_s = 1.0
        self.world_pose(0.0, 0.0, 1.5)
        g.cloud_cb(self._cloud([[0.0, 0.6, 0.0]] * 5 + [[-0.5, 0.0, 0.0]]))
        self.t += 0.1
        g.cloud_cb(self._cloud([[0.0, 0.55, 0.0]] * 5))            # left wall seen live again
        self.assertEqual(g.clearance_pts.shape[0], 6)              # 5 live + the remembered rear point

    def test_velocity_cb_preferred_over_pose_difference(self):
        g = self.g
        self.assertIsNone(g._measured_velocity_c())
        self.set_vel(0.1)                                          # pose-difference fallback
        self.assertEqual(g._measured_velocity_c(), (0.1, 0.0))
        m = TwistStamped()
        m.twist.linear.x, m.twist.linear.y = 0.5, -0.2
        g.velocity_cb(m)
        self.assertEqual(g._measured_velocity_c(), (0.5, -0.2))
        self.t += 0.5                                              # both stale
        self.assertIsNone(g._measured_velocity_c())
        m.twist.linear.x = float('nan')
        g.velocity_cb(m)
        self.assertIsNone(g._measured_velocity_c())

    def test_velocity_from_topic_drives_brake(self):
        g = self.g
        self.world_pose(0.0, 0.0, 1.5)
        self.scan_wall_ahead(0.55)
        m = TwistStamped()
        m.twist.linear.x = 0.5
        g.velocity_cb(m)
        g.fuel_cb(self.cmd(0.0, 0.0, 1.5))
        self.assertAlmostEqual(self.all_sent[0].acceleration_or_force.x, -0.25 / 0.46, places=6)

    def test_pose_difference_robust_to_noise_and_bad_dt(self):
        g = self.g
        rng = np.random.RandomState(1)
        t0 = self.t
        for i in range(100):
            p = PoseStamped()
            p.header.stamp = rospy.Time.from_sec(t0 + 0.02 * i)
            p.pose.position.x = 0.5 * 0.02 * i + rng.normal(0, 0.002)
            p.pose.orientation.w = 1.0
            g.pose_cb(p)
            if i == 50:                                            # duplicate stamp: sample skipped
                g.pose_cb(p)
                self.assertIsNotNone(g.pose_vel_c)
        self.assertAlmostEqual(g.pose_vel_c[0], 0.5, delta=0.12)
        before = g.pose_vel_c
        p = PoseStamped()
        p.header.stamp = rospy.Time.from_sec(t0 + 0.02 * 99 + 2.0)  # 2 s gap: restart, estimate kept
        p.pose.orientation.w = 1.0
        g.pose_cb(p)
        self.assertEqual(g.pose_vel_c, before)

    def test_brake_uses_post_cap_accel_and_respects_boundary(self):
        g = self.g
        self.world_pose(0.0, 0.0, 1.5)
        self.scan_wall_ahead(0.55)
        self.set_vel(0.5)
        m = self.cmd(0.0, 0.0, 1.5)
        m.acceleration.x = -0.8                      # away from the wall, but the FF cap (1.0) keeps 0.8
        g.fuel_cb(m)
        self.assertAlmostEqual(self.all_sent[0].acceleration_or_force.x, -0.8, places=6)   # already enough
        g.max_accel_ff_xy = 0.3                      # cap cuts it to 0.3: the brake adds the rest
        g.fuel_cb(m)
        self.assertAlmostEqual(self.all_sent[1].acceleration_or_force.x, -0.25 / 0.46, places=6)
        # near the world y max boundary (camera x = world y): the wall is behind the boundary side;
        # a brake toward +world y must be removed by the directional clamp
        g.max_accel_ff_xy = 1.0
        g.eff_yw_max = 0.2
        g.fuel_cb(self.cmd(0.0, 0.0, 1.5))           # setpoint at the boundary: ay must not go positive
        self.assertLessEqual(self.all_sent[2].acceleration_or_force.x, 1e-9)
        g.eff_yw_max = 7.0
        g.eff_yw_min = -0.2                          # lower boundary: brake (negative world y)
        # 2026-11-27 strike fix F1: the brake away from the scanned wall toward a boundary side
        # with nothing scanned there within hard_m + release_m is kept (it was removed before)...
        g.fuel_cb(self.cmd(0.0, 0.0, 1.5))
        self.assertAlmostEqual(self.all_sent[3].acceleration_or_force.x, -0.25 / 0.46, places=6)
        # ...and removed as before with the fix switched off (rollback = old behaviour)
        g.clearance_boundary_yield = False
        g.fuel_cb(self.cmd(0.0, 0.0, 1.5))
        self.assertGreaterEqual(self.all_sent[4].acceleration_or_force.x, -1e-9)
        # ...or with a real wall scanned behind, inside the push zone (0.32 + 0.05 m here)
        g.clearance_boundary_yield = True
        pts = g.clearance_pts
        g.clearance_pts = np.concatenate([pts, [[-0.35, 0.0]]])   # beyond hard_m 0.32
        g.fuel_cb(self.cmd(0.0, 0.0, 1.5))
        self.assertGreaterEqual(self.all_sent[5].acceleration_or_force.x, -1e-9)

    def test_hold_calls_do_not_touch_fuel_path_state(self):
        g = self.g
        self.world_pose(0.0, 0.0, 1.5)
        self.scan_wall_ahead(0.55)
        self.set_vel(0.5)
        g.fuel_cb(self.cmd(0.0, 0.0, 1.5))
        near_before, latched_before = g.clr_near_wall, g.clr_latched
        brake_before = g.clr_brake_w
        self.hold_setup(0.25)                        # hold point inside hard: hold push
        near_before, latched_before = g.clr_near_wall, g.clr_latched
        self.tick()
        self.assertTrue(g.clr_hold_latched)
        self.assertEqual((g.clr_near_wall, g.clr_latched), (near_before, latched_before))
        self.assertFalse(g.clr_latched)

    def test_hold_push_stays_inside_world_bounds(self):
        g = self.g
        g.cmd_owner = None
        self.state()
        self.world_pose(0.0, 0.0, 1.5)
        g.eff_yw_min = -0.02                         # envelope edge right behind the vehicle
        self.scan_wall_ahead(0.25)                   # wall ahead pushes the hold point backwards
        self.tick()
        self.assertGreaterEqual(self.sent[0].position.x, -0.02 - 1e-9)   # camera x = world y

    def test_yaw_cap_only_within_yaw_cap_distance(self):
        g = self.g
        self.world_pose(0.0, 0.0, 1.5)
        m = self.cmd(0.0, 0.0, 1.5)
        m.yaw = 1.0
        for d, expect in ((0.50, 0.10), (0.58, 0.30)):             # slow zone is 0.60, cap 0.55
            self.scan_wall_ahead(d)
            g.commanded_yaw, g.commanded_yaw_time = 0.0, rospy.Time.from_sec(self.t - 0.2)
            g.fuel_cb(m)
            self.assertAlmostEqual(self.all_sent[-1].yaw, expect, places=6, msg=str(d))


    # -- 2026-11-17 smooth B: clearance-layer smoothing ---------------------------------------
    GUARD_YAML = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..',
                              'nidar_config', 'config', 'flight_envelope_guard.yaml')

    def smooth_on(self, smooth=True, rear=False, ws2=False):
        """Shipped config (generated flight_envelope_guard.yaml): hard 0.40 / slow 0.85 etc.,
        and with smooth=True the 2026-11-17 smoothing parameters too (False: 12 Nov defaults)."""
        import yaml
        cfg = yaml.safe_load(open(self.GUARD_YAML))['flight_envelope_guard']
        g = self.g
        g.clearance_enable = True
        for k in ('clearance_hard_m', 'clearance_slow_m', 'clearance_gain', 'clearance_lookahead_s',
                  'clearance_brake_acc_max', 'clearance_release_m', 'max_accel_ff_xy'):
            setattr(g, k, cfg[k])
        if smooth:
            for k in feg.FlightEnvelopeGuard._SMOOTH_B_PARAMS:
                setattr(g, k, cfg[k])
        if rear:                                    # 2026-11-18 rear
            for k in feg.FlightEnvelopeGuard._REAR_PARAMS:
                setattr(g, k, cfg[k])
        if ws2:                                     # 2026-11-20 WS-2
            for k in feg.FlightEnvelopeGuard._WS2_PARAMS:
                setattr(g, k, cfg[k])
        return cfg

    def scan_pts(self, pts):
        g = self.g
        g.clearance_pts = pts
        g.clearance_near = feg.clr.nearest_obstacle(pts)
        g.clearance_scan_time = rospy.Time.from_sec(self.t)
        g._update_sectors()

    @staticmethod
    def walls_body(walls, rng=None, noise=0.0):
        """('front' | 'right' | 'left', distance) walls as body-frame lines (yaw 0)."""
        s = np.linspace(-1.0, 1.0, 81)
        out = []
        for kind, d in walls:
            d = d + (rng.uniform(-noise, noise) if noise else 0.0)
            if kind == 'front':
                out.append(np.stack([np.full_like(s, d), s], axis=1))
            elif kind == 'right':
                out.append(np.stack([s, np.full_like(s, -d)], axis=1))
            else:
                out.append(np.stack([s, np.full_like(s, d)], axis=1))
        return np.concatenate(out)

    def closed_loop(self, fuel, walls_fn, v0, steps, px4=True, noise=0.0, vnoise=0.0, seed=1,
                    scan_fn=None, body_off=None):
        """Guard in the loop with a PX4-like vehicle at 100 Hz (yaw 0: body x = world +y, body
        left = world -x). PX4 model: v_sp = v_ff + MPC_XY_P 0.95 (p_sp - p),
        a = a_ff + MPC_XY_VEL_P_ACC 1.8 (v_sp - v), |a| <= 4.6 (25 deg tilt), 0.05 s attitude
        lag. px4=False: the vehicle realises only the guard's acceleration feed-forward
        (worst case for the brake: no velocity loop, no velocity cap). Scans at 10 Hz.
        scan_fn(p): optional scan source instead of scan_pts(walls_body(...)) (2026-11-18 rear).
        body_off (2026-11-25 centre): the guard's body_offset_in_base (bx, by). p stays the odometry
        body; the sent setpoint (base_link, shifted by -R b at FUEL yaw 0) is moved back to the
        body, as PX4 flying base_link there puts the body.
        Returns dict(dmin, sent (N,2 world xy), brake_x (world x of clr_brake_w), acc (N,2))."""
        g = self.g
        rng = np.random.default_rng(seed)
        p, v, ar = np.zeros(2), np.array(v0, dtype=float), np.zeros(2)
        dmin, sent, brake_x, acc = 9.0, [], [], []
        for i in range(steps):
            self.t += 0.01
            g.last_vision_time = g.last_range_time = rospy.Time.from_sec(self.t)
            self.world_pose(p[0], p[1], 1.5)
            vm = v + (rng.uniform(-vnoise, vnoise, 2) if vnoise else 0.0)
            self.set_vel(vm[1], -vm[0])
            walls = walls_fn(p)
            dmin = min(dmin, min(d for _, d in walls))
            if i % 10 == 0:
                if scan_fn is None:
                    self.scan_pts(self.walls_body(walls, rng, noise))
                else:
                    scan_fn(p)
            pf, vf = fuel(i * 0.01, p)
            m = self.cmd(pf[0], pf[1], 1.5)
            m.velocity.x, m.velocity.y = vf[1], -vf[0]
            g.fuel_cb(m)
            t = self.all_sent[-1]
            psp = np.array([-t.position.y, t.position.x])
            if body_off is not None:                 # camera (bx, by) = world (-by, bx)
                psp = psp + np.array([-body_off[1], body_off[0]])
            vff = np.array([-t.velocity.y, t.velocity.x])
            aff = np.array([-t.acceleration_or_force.y, t.acceleration_or_force.x])
            sent.append(psp)
            brake_x.append(g.clr_brake_w[0])
            acc.append(aff)
            a = aff + 1.8 * (vff + 0.95 * (psp - p) - v) if px4 else aff
            n = math.hypot(*a)
            if n > 4.6:
                a = a * 4.6 / n
            ar += (a - ar) * 0.01 / 0.06
            v = v + ar * 0.01
            p = p + v * 0.01
        return dict(dmin=dmin, sent=np.array(sent), brake_x=np.array(brake_x), acc=np.array(acc))

    @staticmethod
    def brake_transitions(bx, thr=0.05):
        """Changes of the brake state off / +x / -x (on/off and left/right flips)."""
        st = np.where(np.abs(bx) < thr, 0, np.sign(bx))
        return int(np.sum(st[1:] != st[:-1]))

    def corridor(self, smooth, ws2=False, half=0.6):
        """1.2 m corridor (walls 0.6 m each side), 0.5 m/s, FUEL weaving +-0.12 m, 2 cm scan
        noise, +-0.05 m/s measured-velocity noise; 8 s. ws2 / half: 2026-11-20 WS-2 parameters,
        corridor half width."""
        self.setUp()
        self.smooth_on(smooth, ws2=ws2)
        w = 2 * math.pi * 0.3

        def fuel(t, p):
            return ((0.12 * math.sin(w * t), p[1] + 0.3), (0.12 * w * math.cos(w * t), 0.5))
        return self.closed_loop(fuel, lambda p: [('right', half - p[0]), ('left', half + p[0])],
                                (0.0, 0.5), 800, noise=0.02, vnoise=0.05, seed=3)

    def test_smooth_no_brake_chatter_in_noisy_corridor(self):
        legacy = self.corridor(False)
        smooth = self.corridor(True)
        self.assertGreater(self.brake_transitions(legacy['brake_x']), 100)   # 12 Nov: chatter
        self.assertLessEqual(self.brake_transitions(smooth['brake_x']), 2)
        jerk = lambda a: float(np.sqrt(np.mean(np.sum((np.diff(a, axis=0) / 0.01) ** 2, axis=1))))
        self.assertLess(jerk(smooth['acc']), 0.2 * jerk(legacy['acc']))
        self.assertGreater(smooth['dmin'], 0.40)

    def approach(self, smooth, v0, angle_deg=0.0, px4=True, wall_y=1.33, rear=None, ws2=False):
        """Straight at a wall (world y = wall_y) at v0, FUEL keeps commanding v0 and a point
        0.5 m further on (it ignores the wall). rear (2026-11-18): None = old scan path;
        False / True = scans through _process_scan (both memories) with the rear layers off / on.
        ws2 (2026-11-20): shipped WS-2 parameters on."""
        self.setUp()
        self.smooth_on(smooth, rear=bool(rear), ws2=ws2)
        a = math.radians(angle_deg)
        u = np.array([math.sin(a), math.cos(a)])

        def fuel(t, p):
            return tuple(p + 0.5 * u), tuple(v0 * u)
        walls = lambda p: [('front', wall_y - p[1])]
        scan_fn = None if rear is None else (lambda p: self.scan_live(self.walls_body(walls(p))))
        return self.closed_loop(fuel, walls, tuple(v0 * u), 500, px4=px4, scan_fn=scan_fn)

    def test_smooth_stops_before_hard_m_at_1mps(self):
        for v0 in (0.6, 1.0, 1.1):
            for ang in (0.0, 30.0):
                r = self.approach(True, v0, ang)
                self.assertGreater(r['dmin'], 0.40, msg='v0=%.1f angle=%.0f' % (v0, ang))
        # Worst case for the brake alone (vehicle follows only the accel FF, scan 10 Hz so the
        # distance is up to 0.1 s old): within 1 cm of hard_m; the 12 Nov brake reached 0.31 m.
        for v0 in (1.0, 1.1):
            self.assertGreater(self.approach(True, v0, px4=False)['dmin'], 0.39)
        self.assertLess(self.approach(False, 1.0, px4=False)['dmin'], 0.33)

    def test_smooth_sent_position_continuous_during_clamp(self):
        """FUEL's point 0.5 m ahead weaving 0.08..0.32 m toward a side wall 0.6 m away: CLAMP
        switches on and off. 12 Nov: the sent point jumps between 'near the vehicle' and FUEL's
        point; now it moves continuously and never closer to the wall than before."""
        def fuel(t, p):
            return (p[0] + 0.2 + 0.12 * math.sin(math.pi * t), p[1] + 0.5), (0.0, 0.5)
        res = {}
        for smooth in (False, True):
            self.setUp()
            self.smooth_on(smooth)
            r = self.closed_loop(fuel, lambda p: [('right', 0.6 - p[0])], (0.0, 0.5), 800,
                                 noise=0.02, vnoise=0.03)
            step = np.hypot(*np.diff(r['sent'], axis=0).T)
            res[smooth] = (int(np.sum(step > 0.05)), float(step.max()), r['dmin'])
        self.assertGreaterEqual(res[False][0], 5)                  # 12 Nov: jumps
        self.assertEqual(res[True][0], 0)
        self.assertLess(res[True][1], 0.03)
        self.assertGreater(res[True][2], 0.40)
        self.assertGreater(self.g.clearance_event_count, 0)       # the clamp did act

    def test_smooth_position_blend_is_clamped_like_before(self):
        """The blended point is never allowed past the clamp: FUEL point through a wall 0.6 m
        ahead -> the sent point is at most 0.6 - 0.40 ahead, on the first command."""
        g = self.g
        self.smooth_on()
        self.world_pose(0.0, 0.0, 1.5)
        self.scan_pts(self.walls_body([('front', 0.60)]))
        g.fuel_cb(self.cmd(0.0, 0.5, 1.5))
        self.assertLessEqual(self.all_sent[-1].position.x, 0.20 + 1e-6)
        self.assertEqual(g.clearance_event_count, 1)

    def test_smooth_ff_rate_limits_in_free_space(self):
        g = self.g
        self.smooth_on()
        self.world_pose(0.0, 0.0, 1.5)
        vx, ax = [], []
        for i in range(40):
            self.t += 0.01
            g.last_vision_time = g.last_range_time = rospy.Time.from_sec(self.t)
            self.scan_pts(self.walls_body([('front', 3.0)]))       # fresh scan, nothing near
            m = self.cmd(0.0, 0.0, 1.5)
            m.velocity.x = 0.0 if i == 0 else 0.6                  # step 0 -> 0.6 m/s
            m.acceleration.x = 0.0 if i == 0 else 0.8              # step 0 -> 0.8 m/s^2
            g.fuel_cb(m)
            vx.append(self.all_sent[-1].velocity.x)
            ax.append(self.all_sent[-1].acceleration_or_force.x)
        self.assertLessEqual(max(np.diff(vx)), 1.5 * 0.01 + 1e-9)  # ff_vel_rate 1.5 m/s^2
        self.assertLessEqual(max(np.diff(ax)), 3.0 * 0.01 + 1e-9)  # ff_jerk 3 m/s^3
        self.assertAlmostEqual(vx[-1], min(0.6, 39 * 0.015), places=6)
        self.assertAlmostEqual(ax[-1], 0.8, places=6)

    def test_smooth_velocity_cap_and_brake_onset_not_delayed(self):
        """Protective changes pass the FF limiter at once: the velocity cap engages in one
        command (same value as the 12 Nov guard), and an urgent brake (wall within 0.35 s) is
        the raw value."""
        capped = {}
        for smooth in (False, True):
            self.setUp()
            g = self.g
            self.smooth_on(smooth)
            self.world_pose(0.0, 0.0, 1.5)
            m = self.cmd(0.0, 0.0, 1.5)
            m.velocity.x = 0.6
            for _ in range(60):                                    # cruising 0.6 m/s, free
                self.t += 0.01
                g.last_vision_time = g.last_range_time = rospy.Time.from_sec(self.t)
                self.scan_pts(self.walls_body([('front', 3.0)]))
                g.fuel_cb(m)
            self.assertAlmostEqual(self.all_sent[-1].velocity.x, 0.6, places=6)
            self.t += 0.01
            g.last_vision_time = g.last_range_time = rospy.Time.from_sec(self.t)
            self.scan_pts(self.walls_body([('front', 0.55)]))      # wall appears at 0.55 m
            g.fuel_cb(m)
            capped[smooth] = (self.all_sent[-1].velocity.x, self.all_sent[-1].velocity.y)
        self.assertLess(capped[True][0], 1.2 * (0.55 - 0.40) + 1e-9)
        self.assertAlmostEqual(capped[True][0], capped[False][0], places=9)
        self.assertAlmostEqual(capped[True][1], capped[False][1], places=9)
        # urgent: 1.0 m/s, wall at 0.62 m (0.22 s to hard_m)
        self.set_vel(1.0)
        self.t += 0.01
        g.last_vision_time = g.last_range_time = rospy.Time.from_sec(self.t)
        self.scan_pts(self.walls_body([('front', 0.62)]))
        g.fuel_cb(self.cmd(0.0, 0.0, 1.5))
        bx, _, urgent = feg.clr.brake_accel_smooth(
            (0.0, 0.0), (1.0, 0.0), g.clearance_sectors, 0.40, 2.0, g.clearance_brake_a_on,
            g.clearance_brake_a_full, g.clearance_brake_t_lag_s, g.clearance_brake_v_dead,
            g.clearance_brake_dead_s_m, g.clearance_brake_ahead_cos0,
            g.clearance_brake_ahead_cos1, g.clearance_brake_urgent_ttc_s)
        self.assertTrue(urgent and g.clr_brake_urgent)
        self.assertLess(bx, -1.0)
        self.assertAlmostEqual(self.all_sent[-1].acceleration_or_force.x, bx, places=6)

    def test_squeeze_fix_brake_into_the_opposite_wall_is_capped(self):
        """2026-12-04 squeeze fix (run 20261204_070157), shipped yaml (squeeze 0.65 / 0.15 m/s /
        0.25 s), second wall 0.42 m behind. A small measured closing speed (0.2 m/s, below the
        error budget + 0.05) brakes into the rear wall with squeeze 0 but at most 0.2 m/s^2 with it;
        a genuine 1.0 m/s approach keeps its full brake; a rear wall at 1.0 m changes nothing."""
        cfg = self.smooth_on(True)
        self.assertEqual(cfg['clearance_brake_squeeze_m'], 0.65)
        s = np.linspace(-1.0, 1.0, 81)

        def run(squeeze, front, back, v):
            self.setUp()
            g = self.g
            self.smooth_on(True)
            g.clearance_brake_squeeze_m = squeeze
            g.clearance_brake_squeeze_verr_mps = cfg['clearance_brake_squeeze_verr_mps']
            g.clearance_brake_squeeze_t_s = cfg['clearance_brake_squeeze_t_s']
            self.world_pose(0.0, 0.0, 1.5)
            self.set_vel(v)
            self.t += 0.01
            g.last_vision_time = g.last_range_time = rospy.Time.from_sec(self.t)
            pts = np.concatenate([np.stack([np.full_like(s, front), s], axis=1),
                                  np.stack([np.full_like(s, -back), s], axis=1)])
            self.scan_pts(pts)
            g.fuel_cb(self.cmd(0.0, 0.0, 1.5))
            return self.all_sent[-1].acceleration_or_force.x

        old = run(0.0, 0.42, 0.42, 0.2)
        self.assertLess(old, -0.5)                          # old: brakes hard into the rear wall
        self.assertGreaterEqual(run(0.65, 0.42, 0.42, 0.2), -0.2 - 1e-6)
        fast_old, fast_new = run(0.0, 0.62, 0.42, 1.0), run(0.65, 0.62, 0.42, 1.0)
        self.assertLess(fast_old, -1.0)
        self.assertAlmostEqual(fast_new, fast_old, places=9)  # genuine approach: brake kept
        self.assertAlmostEqual(run(0.65, 0.62, 1.0, 1.0), run(0.0, 0.62, 1.0, 1.0), places=9)

    def test_jerk_fix_brake_t_min_caps_the_creep_brake(self):
        """2026-11-21 jerk fix: shipped yaml sets clearance_brake_t_min_s 0.1 (class default 0).
        A 0.15 m/s creep with the wall 1.5 cm outside hard_m: urgent either way (no filter), but
        the brake sent as acceleration feed-forward is v_n / (2 t_min) = 0.75 m/s^2 instead of
        the singular a_max."""
        g = self.g
        self.assertEqual(feg.FlightEnvelopeGuard.clearance_brake_t_min_s, 0.0)
        cfg = self.smooth_on(rear=True, ws2=True)       # shipped config (WS-2 on)
        self.assertAlmostEqual(cfg['clearance_brake_t_min_s'], 0.1)
        sent = {}
        for t_min in (0.0, cfg['clearance_brake_t_min_s']):
            g.clearance_brake_t_min_s = t_min
            g.clr_brake_sm.reset()
            g.clr_brake_time = None
            g.ff_time = None            # restart the FF rate limiter (independent cases)
            self.world_pose(0.0, 0.0, 1.5)
            self.set_vel(0.15)
            self.t += 0.01
            g.last_vision_time = g.last_range_time = rospy.Time.from_sec(self.t)
            self.scan_pts(self.walls_body([('front', 0.415)]))
            g.fuel_cb(self.cmd(0.0, 0.0, 1.5))
            self.assertTrue(g.clr_brake_urgent)
            sent[t_min] = self.all_sent[-1].acceleration_or_force.x
        self.assertLess(sent[0.0], -1.5)
        self.assertGreater(sent[0.1], -0.75 - 1e-6)
        self.assertLess(sent[0.1], -0.5)

    def test_smooth_brake_onset_is_rate_limited_when_not_urgent(self):
        g = self.g
        self.smooth_on()
        self.world_pose(0.0, 0.0, 1.5)
        self.set_vel(0.6)                                          # 0.6 m/s, wall 0.72 m: 0.53 s
        b = []
        for _ in range(10):
            self.t += 0.01
            g.last_vision_time = g.last_range_time = rospy.Time.from_sec(self.t)
            self.set_vel(0.6)
            self.scan_pts(self.walls_body([('front', 0.72)]))
            g.fuel_cb(self.cmd(0.0, 0.0, 1.5))
            self.assertFalse(g.clr_brake_urgent)
            b.append(-g.clr_brake_w[1])                            # world +y = toward the wall
        self.assertGreater(b[-1], 0.05)
        self.assertLessEqual(max(np.diff([0.0] + b)), 5.0 * 0.01 + 1e-9)   # onset jerk 5 m/s^3

    def test_smooth_push_is_immediate(self):
        """Inside hard_m the push acts on the first command exactly as on 12 Nov (no blending)
        and its feed-forward is not rate-limited."""
        sent = {}
        for smooth in (False, True):
            self.setUp()
            g = self.g
            self.smooth_on(smooth)
            self.world_pose(0.0, 0.0, 1.5)
            self.scan_pts(self.walls_body([('front', 3.0)]))
            m = self.cmd(0.0, 0.3, 1.5)
            m.velocity.x = 0.5
            for _ in range(5):
                self.t += 0.01
                g.last_vision_time = g.last_range_time = rospy.Time.from_sec(self.t)
                self.scan_pts(self.walls_body([('front', 3.0)]))
                g.fuel_cb(m)
            self.t += 0.01
            g.last_vision_time = g.last_range_time = rospy.Time.from_sec(self.t)
            self.scan_pts(self.walls_body([('front', 0.30)]))      # now 0.30 m from a wall
            g.fuel_cb(self.cmd(0.0, 0.0, 1.5))
            t = self.all_sent[-1]
            self.assertTrue(g.clr_latched)
            sent[smooth] = (t.position.x, t.velocity.x)
        self.assertAlmostEqual(sent[True][0], sent[False][0], places=9)
        self.assertLess(sent[True][0], -0.09)                      # pushed out >= 0.10 m
        self.assertAlmostEqual(sent[True][1], sent[False][1], places=9)

    def test_smooth_mission_lost_not_delayed(self):
        g = self.g
        self.smooth_on()
        self.fly()
        self.world_pose(0.0, 1.0, 1.5)
        self.scan_pts(self.walls_body([('front', 0.6)]))
        self.t += 1.2
        g.last_vision_time = g.last_range_time = rospy.Time.from_sec(self.t)
        n = g.accepted_count
        g.fuel_cb(self.cmd(0.0, 3.0, 1.5))
        self.assertTrue(g.mission_lost)
        self.assertEqual(g.accepted_count, n)
        self.tick()
        h = self.sent[0]
        self.assertAlmostEqual(h.position.x, 1.0)
        self.assertTrue(h.type_mask & feg.PositionTarget.IGNORE_VX)
        self.assertTrue(h.type_mask & feg.PositionTarget.IGNORE_AFX)
        self.t += 1.6                                   # > mission_lost_hold_s 1.5 after the trip
        g.last_vision_time = g.last_range_time = rospy.Time.from_sec(self.t)
        self.tick()
        self.tick()
        self.assertTrue(g.stream_stopped)

    def test_smooth_cap_sectors_filtered_scan_to_scan(self):
        g = self.g
        self.smooth_on()
        self.world_pose(0.0, 0.0, 1.5)
        self.scan_pts(self.walls_body([('front', 0.60)]))
        self.assertAlmostEqual(min(d for d, _ in g.clearance_sectors_cap), 0.60, places=3)
        self.t += 0.1
        self.scan_pts(self.walls_body([('front', 0.70)]))          # wall 'moved' 0.1 m away
        self.assertAlmostEqual(min(d for d, _ in g.clearance_sectors_cap), 0.63, places=3)
        self.assertAlmostEqual(min(d for d, _ in g.clearance_sectors), 0.70, places=3)  # raw
        self.t += 0.1
        self.scan_pts(self.walls_body([('front', 0.50)]))          # closer: at once
        self.assertAlmostEqual(min(d for d, _ in g.clearance_sectors_cap), 0.50, places=3)

    def test_smooth_boundary_clamp_after_ff_limiter(self):
        """The world-boundary directional clamp is applied again after the FF limiter."""
        g = self.g
        self.smooth_on()
        self.world_pose(0.0, 0.0, 1.5)
        m = self.cmd(0.0, 0.0, 1.5)
        m.velocity.x = 0.6
        for _ in range(60):
            self.t += 0.01
            g.last_vision_time = g.last_range_time = rospy.Time.from_sec(self.t)
            self.scan_pts(self.walls_body([('front', 3.0)]))
            g.fuel_cb(m)
        g.eff_yw_max = 0.2                                         # boundary right ahead
        g.fuel_cb(m)
        self.assertLessEqual(self.all_sent[-1].velocity.x, 1e-9)

    def test_diag_has_yaw_and_gap_hold_columns(self):
        g = self.g
        rows = []
        g.diag_writer = SimpleNamespace(writerow=rows.append)
        self.smooth_on()
        self.state()
        self.world_pose(0.0, 0.0, 1.5)
        self.scan_pts(self.walls_body([('front', 3.0)]))
        m = self.cmd(0.0, 0.0, 1.5)
        m.yaw = 0.4
        g.fuel_cb(m)
        row = rows[-1]
        self.assertEqual(len(row), 39)                             # 2026-11-18 rear: was 37
        self.assertAlmostEqual(row[32], 0.4)                       # fuel_yaw
        self.assertAlmostEqual(row[33], self.all_sent[-1].yaw, places=4)   # sent_yaw (slewed)
        self.assertEqual(row[34], 0)                               # not a gap hold
        self.t += 0.3                                              # command gap > ff_fresh_s
        self.tick()
        row = rows[-1]
        self.assertEqual(row[1:3], ['HOLD', 'GAP_HOLD'])
        self.assertEqual(row[34], 1)
        self.assertEqual(row[32], '')


    # -- 2026-11-18 rear: rear blind spot ------------------------------------------------------
    def pose_yaw(self, xw, yw, zw, yaw_c):
        """Pose at world (xw, yw, zw) with camera_init yaw yaw_c (0: nose = world +y)."""
        self.pose(yw, -xw, zw)
        q = self.g.current_pose.pose.orientation
        q.z, q.w = math.sin(yaw_c / 2.0), math.cos(yaw_c / 2.0)

    def scan_live(self, pts):
        """One scan of (already cropped) live points through the guard's per-scan path."""
        g = self.g
        g.clearance_scan_time = rospy.Time.from_sec(self.t)
        g._process_scan(np.asarray(pts, dtype=float).reshape(-1, 2))

    def scan_rear_wall(self, p, yaw_c, wall_yw, vis_r=0.45):
        """Live scan of a wall along world y = wall_yw (x in [-1.5, 1.5]) from world p, nose at
        camera yaw yaw_c, as the pitched Mid-360 sees it: in the rear cone (|bearing| >= 110 deg)
        only within vis_r (band top 0.15 m: ~0.45 m), crop 0.20-2.0 m, body box 0.12 m."""
        xs = np.linspace(-1.5, 1.5, 121)
        wc = np.stack([np.full_like(xs, wall_yw) - p[1], -(xs - p[0])], axis=1)   # camera, rel.
        c, s = math.cos(yaw_c), math.sin(yaw_c)
        b = np.stack([c * wc[:, 0] + s * wc[:, 1], -s * wc[:, 0] + c * wc[:, 1]], axis=1)
        r = np.hypot(b[:, 0], b[:, 1])
        rear = b[:, 0] <= r * math.cos(math.radians(110))
        keep = (r >= 0.20) & (r <= 2.0) & (~rear | (r <= vis_r))
        self.scan_live(b[keep])

    def see_then_turn(self, wall_yw):
        """Facing the wall (yaw pi), then a 180 deg turn at 1 rad/s to yaw 0 (wall behind)."""
        self.set_vel(0.0, 0.0)
        for k in range(36):
            self.t += 0.1
            yaw = math.pi - min(k * 0.1, math.pi)
            self.pose_yaw(0.0, 0.0, 1.5, yaw)
            self.set_vel(0.0, 0.0)
            self.scan_rear_wall((0.0, 0.0), yaw, wall_yw)

    def rear_approach(self, mem=True, cap=False, v0=0.6, d0=1.3, body_off=None, center=False):
        """Backward (world -y, nose +y) at v0 toward a wall d0 behind, FUEL ignoring it; the
        wall was seen ahead before a 180 deg turn. Shipped yaml with the rear layers; the 2D scan
        emulates the band top 0.15 (rear_z_max not modelled here)."""
        self.setUp()
        self.smooth_on(True, rear=True)
        g = self.g
        if not mem:
            g.clearance_rear_mem_s = 0.0
        if not cap:
            g.clearance_rear_cap_mps = 0.0
        if body_off is not None:                     # 2026-11-25 centre
            g.body_offset = [body_off[0], body_off[1], 0.0]
        g.clearance_center_on_base = center
        self.see_then_turn(-d0)
        u = np.array([0.0, -1.0])

        def fuel(t, p):
            return tuple(p + 0.5 * u), tuple(v0 * u)
        return self.closed_loop(fuel, lambda p: [('rear', p[1] + d0)], tuple(v0 * u), 600,
                                scan_fn=lambda p: self.scan_rear_wall(p, 0.0, -d0),
                                body_off=body_off)

    def test_rear_shipped_yaml_turns_layers_on(self):
        cfg = self.smooth_on(True, rear=True)
        self.assertGreater(cfg['clearance_rear_mem_s'], 0.0)
        self.assertGreater(cfg['clearance_rear_cap_mps'], 0.0)
        self.assertLess(cfg['clearance_rear_cap_mps'],
                        cfg['clearance_gain'] * (cfg['clearance_slow_m'] - cfg['clearance_hard_m']))
        self.assertGreater(cfg['clearance_rear_z_max_m'], cfg['clearance_z_max_m'])
        self.assertEqual((cfg['clearance_hard_m'], cfg['clearance_slow_m']), (0.40, 0.85))

    def test_rear_backward_approach_to_wall_seen_earlier_stops(self):
        for v0 in (0.6, 1.0):
            r = self.rear_approach(mem=True, v0=v0)
            self.assertGreater(r['dmin'], 0.40, msg='memory on, v0=%.1f' % v0)
            self.assertGreater(self.g.clr_rear_mem_n, 0)
        # the blind spot itself: without the memory the guard sees the wall only inside 0.45 m
        self.assertLess(self.rear_approach(mem=False, v0=1.0)['dmin'], 0.40)

    def test_rear_cap_alone_slows_blind_backward_approach(self):
        # memory off, only the backward cap: 0.25 m/s into the blind sector, braked in time
        r = self.rear_approach(mem=False, cap=True, v0=1.0)
        self.assertGreater(r['dmin'], 0.40)

    def test_rear_memory_expires_and_resets(self):
        g = self.g
        self.smooth_on(True, rear=True)
        self.see_then_turn(-0.8)
        self.assertGreater(g.clr_rear_mem_n, 0)
        n_keep = int(g.clearance_rear_mem_s * 10) + 5        # scans past the retention
        for _ in range(n_keep):
            self.t += 0.1
            self.pose_yaw(0.0, 0.0, 1.5, 0.0)
            self.scan_rear_wall((0.0, 0.0), 0.0, -0.8)
        self.assertEqual(g.clr_rear_mem_n, 0)
        self.assertEqual(g.clr_rear_mem.size(), 0)
        # pose jump (LIO reset): memory dropped at once
        self.see_then_turn(-0.8)
        self.assertGreater(g.clr_rear_mem.size(), 0)
        self.t += 0.1
        self.pose_yaw(0.0, 0.6, 1.5, 0.0)                     # 0.6 m in 0.1 s at rest
        self.scan_rear_wall((0.0, 0.6), 0.0, -0.8)
        self.assertEqual(g.clr_rear_mem_n, 0)
        self.assertEqual(g.clr_rear_mem.size(), 0)
        # scan gap over 1 s: dropped too
        self.see_then_turn(-0.8)
        self.t += 1.5
        self.pose_yaw(0.0, 0.0, 1.5, 0.0)
        self.scan_rear_wall((0.0, 0.0), 0.0, -0.8)
        self.assertEqual(g.clr_rear_mem_n, 0)
        # off: nothing stored
        g.clearance_rear_mem_s = 0.0
        self.see_then_turn(-0.8)
        self.assertEqual(g.clr_rear_mem.size(), 0)

    def fuel_once(self, vxw, vyw):
        """One FUEL command at the vehicle (0, 0) with world velocity (vxw, vyw); returns the sent
        world velocity."""
        m = self.cmd(0.5 * vxw, 0.5 * vyw, 1.5)
        m.velocity.x, m.velocity.y = vyw, -vxw
        self.g.fuel_cb(m)
        t = self.all_sent[-1]
        return -t.velocity.y, t.velocity.x

    def rear_cap_setup(self, pts):
        self.smooth_on(True, rear=True)
        self.g.clearance_rear_mem_s = 0.0
        self.g.last_vision_time = self.g.last_range_time = rospy.Time.from_sec(self.t)
        self.world_pose(0.0, 0.0, 1.5)
        self.set_vel(0.0, 0.0)
        self.scan_live(pts)

    def test_rear_cap_only_blind_sectors_backward(self):
        g = self.g
        self.rear_cap_setup(np.zeros((0, 2)))                 # nothing in band anywhere
        vx, vy = self.fuel_once(0.0, -0.6)                     # backward (nose = world +y)
        self.assertTrue(g.clr_rear_cap)
        self.assertGreaterEqual(vy, -g.clearance_rear_cap_mps - 1e-6)
        self.assertAlmostEqual(vx, 0.0, places=6)
        self.setUp()
        self.rear_cap_setup(np.zeros((0, 2)))
        vx, vy = self.fuel_once(0.0, 0.6)                      # forward: untouched
        self.assertFalse(self.g.clr_rear_cap)
        self.assertAlmostEqual(vy, 0.6, places=6)
        self.setUp()
        self.rear_cap_setup(np.zeros((0, 2)))
        vx, vy = self.fuel_once(-0.6, 0.0)                     # sideways (90 deg): untouched
        self.assertFalse(self.g.clr_rear_cap)
        self.assertAlmostEqual(vx, -0.6, places=6)
        # rear sector seen live (points 1.2 m behind, beyond slow_m): no cap
        self.setUp()
        behind = np.stack([np.full(9, -1.2), np.linspace(-0.2, 0.2, 9)], axis=1)
        self.rear_cap_setup(behind)
        vx, vy = self.fuel_once(0.0, -0.6)
        self.assertFalse(self.g.clr_rear_cap)
        self.assertAlmostEqual(vy, -0.6, places=6)

    def test_rear_cap_never_on_push(self):
        # inside hard_m of a wall ahead: the push and any motion away are never rear-capped
        ahead = np.stack([np.full(41, 0.35), np.linspace(-0.5, 0.5, 41)], axis=1)
        self.rear_cap_setup(ahead)
        vx, vy = self.fuel_once(0.0, -0.6)
        self.assertFalse(self.g.clr_rear_cap)
        self.assertAlmostEqual(vy, -0.6, places=6)

    def test_rear_layers_no_effect_on_forward_flight(self):
        for v0, ang in ((0.6, 0.0), (1.0, 0.0), (1.0, 30.0)):
            off = self.approach(True, v0, ang, rear=False)
            on = self.approach(True, v0, ang, rear=True)
            np.testing.assert_allclose(on['sent'], off['sent'], atol=1e-9)
            np.testing.assert_allclose(on['acc'], off['acc'], atol=1e-9)
            self.assertEqual(on['dmin'], off['dmin'])
            self.assertGreater(on['dmin'], 0.40)

    # ---- 2026-11-18 GCS wall-closeness feed (/nidar/guard/clearance) ----
    def _feed_scan(self, live, mem=None, age=0.05):
        g = self.g
        g.clearance_enable = True
        g.clearance_stale_s = 0.3
        g.clearance_scan_time = rospy.Time.from_sec(self.t - age)
        g.clearance_live_pts = live
        g.clearance_pts = live if mem is None else np.concatenate([live, mem], axis=0)
        g.clearance_near = clr_mod.nearest_obstacle(g.clearance_pts)
        g.clr_rear_mem_n = 0 if mem is None else int(mem.shape[0])

    def test_feed_no_scan_is_inactive_and_json_safe(self):
        snap = self.g.clearance_snapshot()
        self.assertIsNone(snap['d'])
        self.assertIsNone(snap['age'])
        self.assertFalse(snap['active'])
        self.assertEqual(snap['sec'], [None] * 12)
        json.dumps(snap)

    def test_feed_nearest_distance_bearing_and_sectors(self):
        # wall 0.6 m ahead (nose) and one 1.0 m to the left (+y)
        ahead = np.stack([np.full(5, 0.6), np.linspace(-0.05, 0.05, 5)], axis=1)
        left = np.stack([np.linspace(-0.05, 0.05, 5), np.full(5, 1.0)], axis=1)
        self._feed_scan(np.concatenate([ahead, left]))
        snap = self.g.clearance_snapshot()
        self.assertTrue(snap['active'])
        self.assertAlmostEqual(snap['d'], 0.6, delta=0.01)
        self.assertAlmostEqual(snap['bear'], 0.0, delta=3.0)
        self.assertAlmostEqual(snap['sec'][0], 0.6, delta=0.01)
        self.assertAlmostEqual(snap['sec'][3], 1.0, delta=0.01)   # +90 deg = left
        self.assertIsNone(snap['sec'][6])                           # nothing behind
        self.assertEqual(sum(snap['mem']), 0)
        self.assertEqual((snap['hard'], snap['slow']), (0.32, 0.60))
        json.dumps(snap)

    def test_feed_marks_rear_memory_sector_and_stale(self):
        live = np.stack([np.full(5, 1.5), np.linspace(-0.05, 0.05, 5)], axis=1)
        mem = np.stack([np.full(5, -0.7), np.linspace(-0.05, 0.05, 5)], axis=1)
        self._feed_scan(live, mem)
        snap = self.g.clearance_snapshot()
        self.assertEqual(snap['rear_n'], 5)
        self.assertEqual(snap['mem'][6], 1)
        self.assertEqual(sum(snap['mem']), 1)
        self.assertAlmostEqual(abs(snap['bear']), 180.0, delta=3.0)
        self.t += 1.0                      # scan now 1.05 s old: stale
        snap = self.g.clearance_snapshot()
        self.assertFalse(snap['active'])
        self.assertEqual(snap['sec'], [None] * 12)

    def test_feed_flags(self):
        self._feed_scan(np.stack([np.full(5, 0.3), np.linspace(-0.05, 0.05, 5)], axis=1))
        g = self.g
        g.clr_latched = True
        g.clr_brake_urgent = True
        g.clr_rear_cap = True
        g.clr_brake_w = (0.3, 0.4)
        g.clr_code_last, g.clr_code_time = 'CLEARANCE_CLAMP', rospy.Time.from_sec(self.t - 0.1)
        snap = g.clearance_snapshot()
        self.assertTrue(snap['push'] and snap['clamp'] and snap['urgent'] and snap['rear_cap'])
        self.assertAlmostEqual(snap['brake'], 0.5, places=3)
        g.clr_code_time = rospy.Time.from_sec(self.t - 2.0)         # old command: no CLAMP
        self.assertFalse(g.clearance_snapshot()['clamp'])

    def test_feed_publish_cb_never_raises(self):
        out = []
        self.g.pub_clearance = SimpleNamespace(publish=out.append)
        self.g._clearance_pub_cb(None)
        self.assertEqual(len(out), 1)
        self.assertIn('"d":null', out[0].data)
        self.g.pub_clearance = SimpleNamespace(publish=lambda m: 1 / 0)
        self.g._clearance_pub_cb(None)     # swallowed


    # -- 2026-11-20 WS-2: guard mechanism (wall-normal limits, C1 cap, MAJOR-5) ------------------
    MISSION_YAML = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..',
                                'nidar_config', 'config', 'mission_config.yaml')

    def test_ws2_shipped_config_turns_it_on_and_keeps_margins(self):
        import yaml
        with open(self.GUARD_YAML) as fh:
            cfg = yaml.safe_load(fh)['flight_envelope_guard']
        for k in feg.FlightEnvelopeGuard._WS2_PARAMS:
            self.assertIn(k, cfg)
        self.assertIs(cfg['clearance_ws2_enable'], True)
        self.assertEqual((cfg['clearance_hard_m'], cfg['clearance_slow_m']), (0.4, 0.85))
        with open(self.MISSION_YAML) as fh:
            cl = yaml.safe_load(fh)['nidar']['guard']['clearance']
        for k in feg.FlightEnvelopeGuard._WS2_PARAMS:
            short = k[len('clearance_'):]
            self.assertIn(short, cl)
            self.assertEqual(cl[short], cfg[k], msg=k)       # yaml generated from mission_config
        # class default stays the old behaviour (older tests and a guard without the yaml)
        self.assertFalse(feg.FlightEnvelopeGuard.clearance_ws2_enable)

    def test_ws2_flag_off_reproduces_previous_behaviour(self):
        """Shipped config with clearance_ws2_enable false == the config without any WS-2 key."""
        def fuel(t, p):
            return (p[0] + 0.2 + 0.12 * math.sin(math.pi * t), p[1] + 0.5), (0.1, 0.5)
        walls = lambda p: [('right', 0.6 - p[0]), ('front', 2.0 - p[1])]
        out = []
        for variant in ('none', 'off'):
            self.setUp()
            self.smooth_on(True, rear=True, ws2=(variant == 'off'))
            if variant == 'off':
                self.g.clearance_ws2_enable = False
            r = self.closed_loop(fuel, walls, (0.0, 0.5), 300, noise=0.02, vnoise=0.03)
            out.append(r)
        np.testing.assert_array_equal(out[0]['sent'], out[1]['sent'])
        np.testing.assert_array_equal(out[0]['acc'], out[1]['acc'])

    def test_ws2_along_wall_velocity_passes_unchanged(self):
        """Flying along a wall 0.55 m away at 0.6 m/s: the old oblique sectors cut and deflect
        the along-wall speed; with WS-2 the sent velocity equals FUEL's."""
        res = {}
        for ws2 in (False, True):
            self.setUp()
            g = self.g
            self.smooth_on(True, ws2=ws2)
            for _ in range(80):
                self.t += 0.01
                g.last_vision_time = g.last_range_time = rospy.Time.from_sec(self.t)
                self.world_pose(0.0, 0.0, 1.5)
                self.set_vel(0.6, 0.0)
                self.scan_pts(self.walls_body([('right', 0.55)]))
                m = self.cmd(0.0, 0.3, 1.5)
                m.velocity.x = 0.6                      # camera x = body forward = world +y
                g.fuel_cb(m)
            t = self.all_sent[-1]
            res[ws2] = (t.velocity.x, t.velocity.y, g.clr_brake_w)
        self.assertLess(res[False][0], 0.6 - 0.02)     # old: along-wall speed cut
        self.assertAlmostEqual(res[True][0], 0.6, places=9)
        self.assertAlmostEqual(res[True][1], 0.0, places=9)
        self.assertEqual(res[True][2], (0.0, 0.0))     # no brake for motion along the wall

    def test_ws2_stops_before_hard_m(self):
        for v0 in (0.6, 1.0, 1.1):
            r = self.approach(True, v0, 0.0, ws2=True)
            self.assertGreater(r['dmin'], 0.40, msg='v0=%.1f head-on' % v0)
            for ang in (30.0, 60.0):
                # FUEL keeps flying into the wall at an angle: the vehicle slides along hard_m
                r = self.approach(True, v0, ang, ws2=True)
                self.assertGreater(r['dmin'], 0.399, msg='v0=%.1f angle=%.0f' % (v0, ang))
        # Worst case for the brake alone (accel FF only): within 1 cm of hard_m, as before.
        for v0 in (1.0, 1.1):
            self.assertGreater(self.approach(True, v0, px4=False, ws2=True)['dmin'], 0.39)
        # with the rear layers and the per-scan path as well
        self.assertGreater(self.approach(True, 1.0, rear=True, ws2=True)['dmin'], 0.40)

    def test_ws2_narrow_corridor_less_jerk_no_wall_strike(self):
        jerk = lambda a: float(np.sqrt(np.mean(np.sum((np.diff(a, axis=0) / 0.01) ** 2, axis=1))))
        old = self.corridor(True, half=0.5)
        new = self.corridor(True, ws2=True, half=0.5)
        self.assertGreater(new['dmin'], 0.40)
        self.assertLess(jerk(new['acc']), 0.5 * jerk(old['acc']))
        self.assertLessEqual(self.brake_transitions(new['brake_x']), 2)

    def _blend_case(self, ws2, scan, prev_off_w, cmd_w=(0.0, 0.3)):
        """One accepted command at the origin (yaw 0) after a previous sent offset prev_off_w
        (world) 0.01 s earlier; returns (sent world xy, FUEL world xy)."""
        self.setUp()
        g = self.g
        self.smooth_on(True, rear=True, ws2=ws2)
        self.world_pose(0.0, 0.0, 1.5)
        self.set_vel(0.0, 0.0)
        self.scan_live(scan)
        g.clr_pos_off = tuple(prev_off_w)
        g.clr_pos_time = self.t - 0.01
        g.fuel_cb(self.cmd(cmd_w[0], cmd_w[1], 1.5))
        t = self.all_sent[-1]
        return np.array([-t.position.y, t.position.x]), np.array(cmd_w)

    def test_ws2_smoothing_never_moves_toward_unseen_rear(self):
        """MAJOR-5: a blend tail pointing backwards (world -y) while nothing is seen behind:
        the old blend leaves the setpoint 0.2+ m toward the blind rear; WS-2 removes that part."""
        front = self.walls_body([('front', 1.2)])                     # only the front is seen
        old, fuel = self._blend_case(False, front, (0.0, -0.3))
        self.assertLess(old[1], fuel[1] - 0.2)
        new, fuel = self._blend_case(True, front, (0.0, -0.3))
        self.assertGreaterEqual(new[1], fuel[1] - 1e-9)
        u = clr_mod.unseen_dirs(self.g.clearance_pts)
        dev_b = (new[1] - fuel[1], -(new[0] - fuel[0]))               # world -> body (yaw 0)
        for ux, uy in u:
            self.assertLessEqual(dev_b[0] * ux + dev_b[1] * uy, 1e-9)

    def test_ws2_smoothing_never_moves_toward_wall_within_slow(self):
        """MAJOR-5: blend tail toward a wall 0.6 m to the right (world +x): the old blend keeps the
        setpoint displaced toward it; WS-2 sends no more toward the wall than the target."""
        scan = np.concatenate([self.walls_body([('right', 0.6), ('front', 1.2), ('left', 1.2)]),
                               self.walls_body([('front', 1.2)]) * np.array([-1.0, 1.0])])
        old, fuel = self._blend_case(False, scan, (0.15, 0.0))
        self.assertGreater(old[0], fuel[0] + 0.1)
        new, fuel = self._blend_case(True, scan, (0.15, 0.0))
        self.assertLessEqual(new[0], fuel[0] + 1e-9)

    def test_ws2_push_outward_part_is_immediate(self):
        """Inside hard_m (wall 0.35 m ahead): the PUSH now goes through the protective blend; its
        outward part is applied on the first command and FUEL's along-wall part is kept."""
        self.setUp()
        g = self.g
        self.smooth_on(True, ws2=True)
        self.world_pose(0.0, 0.0, 1.5)
        self.set_vel(0.0, 0.0)
        self.scan_pts(self.walls_body([('front', 0.35)]))
        g.fuel_cb(self.cmd(0.2, 0.3, 1.5))       # FUEL: 0.3 into the wall, 0.2 along it
        t = self.all_sent[-1]
        sent = np.array([-t.position.y, t.position.x])
        self.assertEqual(g.clr_code_last, clr_mod.CODE_PUSH)
        self.assertLessEqual(sent[1], -(0.40 - 0.35) + 1e-9)   # pushed out by >= hard - d
        self.assertGreater(sent[0], 0.0)                         # along-wall part not dropped


    # -- 2026-11-20 WS-2 follow-up: fit margin (brake + velocity cap, fitted walls only) --------
    def test_ws2_followup2_fit_margin_default_off_and_never_in_brake(self):
        """Follow-up 2 (batch s4): fit_margin_m ships as 0; even when set, the brake context holds
        the true-distance wall-normal sectors (no margin, no scan-age prediction)."""
        cfg = self.smooth_on(True, ws2=True)
        self.assertEqual(cfg['clearance_fit_margin_m'], 0.0)
        for margin in (0.0, 0.12):
            self.setUp()
            g = self.g
            self.smooth_on(True, ws2=True)
            g.clearance_fit_margin_m = margin
            self.world_pose(0.0, 0.0, 1.5)
            self.set_vel(0.5, 0.0)
            self.scan_pts(self.walls_body([('front', 0.60), ('right', 0.7)]))
            self.t += 0.05                                   # scan 0.05 s old
            g.last_vision_time = g.last_range_time = rospy.Time.from_sec(self.t)
            self.set_vel(0.5, 0.0)
            g.fuel_cb(self.cmd(0.0, 0.3, 1.5))
            self.assertEqual(g._clr_brake_ctx[2], g.clearance_sectors, msg='margin %.2f' % margin)
            self.assertIsNone(g._clr_brake_margins)

    def test_ws2_followup2_brake_is_round_b_outside_hard(self):
        """The guard's brake (wall-normal input) equals the round-B law (in_stop 0, no margins)
        everywhere outside hard_m, and stays off far from walls."""
        cfg = self.smooth_on(True, ws2=True)
        g = self.g
        rb = lambda sec, v: clr_mod.brake_accel_smooth(
            (0.0, 0.0), v, sec, g.clearance_hard_m, g.clearance_brake_acc_max,
            g.clearance_brake_a_on, g.clearance_brake_a_full, t_lag=g.clearance_brake_t_lag_s,
            v_dead=g.clearance_brake_v_dead, dead_s_m=g.clearance_brake_dead_s_m,
            cos0=g.clearance_brake_ahead_cos0, cos1=g.clearance_brake_ahead_cos1,
            urgent_ttc=g.clearance_brake_urgent_ttc_s)
        for d in (0.42, 0.5, 0.6, 0.7, 0.8):
            for v in ((0.3, 0.0), (0.6, 0.2), (1.0, 0.0)):
                self.setUp()
                g = self.g
                self.smooth_on(True, ws2=True)
                g.clearance_brake_tau_s = g.clearance_brake_jerk_on = 0.0   # raw brake output
                g.clearance_brake_jerk_off = 0.0
                self.world_pose(0.0, 0.0, 1.5)
                self.set_vel(*v)
                self.scan_pts(self.walls_body([('front', d)]))
                g.fuel_cb(self.cmd(0.0, 0.0, 1.5))
                sec = g._clr_brake_ctx[2]
                bx, by, _ = rb(sec, v)
                # world brake of a body-frame (bx, by) at yaw 0: world = (-by, bx)
                self.assertAlmostEqual(g.clr_brake_w[0], -by, places=9, msg='d=%.2f v=%s' % (d, v))
                self.assertAlmostEqual(g.clr_brake_w[1], bx, places=9, msg='d=%.2f v=%s' % (d, v))
                if d >= 0.70 and math.hypot(*v) <= 0.50:
                    self.assertEqual(g.clr_brake_w, (0.0, 0.0))

    def test_ws2_fit_margin_only_fitted_entries(self):
        """fit_margin_m set (off by default since follow-up 2): a flat wall is shifted by the
        margin in the cap list; a post (radial) is not; the clamp list keeps true distances."""
        self.smooth_on(True, ws2=True)
        self.g.clearance_fit_margin_m = 0.12
        self.world_pose(0.0, 0.0, 1.5)
        post = np.array([[-0.32, -0.50], [-0.30, -0.51], [-0.28, -0.50]])   # behind, right
        self.scan_pts(np.concatenate([self.walls_body([('front', 0.70)]), post]))
        g = self.g
        wall = [d for d, n in g.clearance_sectors if n[0] < -0.999]
        self.assertEqual(len(wall), 1)
        self.assertAlmostEqual(wall[0], 0.70, places=6)            # clamp list: true distance
        bc_wall = [d for d, n in g.clearance_sectors_brake if n[0] < -0.999]
        self.assertAlmostEqual(bc_wall[0], 0.58, places=6)         # brake / cap: wall - 0.12
        dp, _ = clr_mod.nearest_obstacle(post)
        self.assertTrue(any(abs(d - dp) < 1e-9 for d, _ in g.clearance_sectors_brake))  # post as is
        self.assertEqual(sorted(g.clearance_brake_margins)[-1], 0.12)   # the wall only
        self.assertEqual(sum(1 for mm in g.clearance_brake_margins if mm > 0.0), 1)

    def test_ws2_door_095_with_reveals_still_passes(self):
        """0.95 m door in a 0.15 m thick wall (jamb reveals), FUEL straight through, 0, 3 and 6 cm
        off the centre line: passes, never closer than hard_m, same with and without margin."""
        step = 0.025
        xs = np.arange(-2.0, 2.0 + 1e-9, step)
        xs = xs[np.abs(xs) >= 0.475]
        ys = np.arange(1.0, 1.15 + 1e-9, step)
        W = np.concatenate([np.stack([xs, np.full_like(xs, 1.0)], 1),
                            np.stack([xs, np.full_like(xs, 1.15)], 1)]
                           + [np.stack([np.full_like(ys, sx), ys], 1) for sx in (-0.475, 0.475)])
        res = {}
        for margin in (0.0, 0.12):
            for off in (0.0, 0.03, 0.06):
                self.setUp()
                self.smooth_on(True, ws2=True)
                self.g.clearance_fit_margin_m = margin

                def scan(p):
                    b = np.stack([W[:, 1] - p[1], -(W[:, 0] - p[0])], 1)
                    r = np.hypot(b[:, 0], b[:, 1])
                    self.scan_pts(b[(r >= 0.2) & (r <= 2.0)])
                walls = lambda p: [('door', float(np.hypot(W[:, 0] - p[0], W[:, 1] - p[1]).min()))]
                r = self.closed_loop(lambda t, p: ((off, p[1] + 0.4), (0.0, 0.5)), walls,
                                     (0.0, 0.5), 600, scan_fn=scan)
                self.assertGreater(r['sent'][-1][1], 2.0, msg='margin %.2f off %.2f' % (margin, off))
                self.assertGreater(r['dmin'], 0.40)
                res[(margin, off)] = r['dmin']
        for off in (0.0, 0.03, 0.06):
            self.assertAlmostEqual(res[(0.0, off)], res[(0.12, off)], places=6)


    # -- 2026-11-22 stop fix -------------------------------------------------------------------
    def stopfix_on(self, on=True):
        """Shipped config (WS-2, rear, jerk fix) plus the stop-fix keys from the yaml; on=False
        switches both stop-fix flags off (= behaviour before)."""
        cfg = self.smooth_on(True, rear=True, ws2=True)
        for k in feg.FlightEnvelopeGuard._JERK_PARAMS + feg.FlightEnvelopeGuard._STOP_PARAMS:
            setattr(self.g, k, cfg[k])
        if not on:
            self.g.clearance_pos_stop = self.g.clearance_push_vel = False
        return cfg

    def test_stopfix_shipped_config_on_and_matches_mission_config(self):
        import yaml
        with open(self.GUARD_YAML) as fh:
            cfg = yaml.safe_load(fh)['flight_envelope_guard']
        with open(self.MISSION_YAML) as fh:
            cl = yaml.safe_load(fh)['nidar']['guard']['clearance']
        for k in feg.FlightEnvelopeGuard._STOP_PARAMS:
            self.assertEqual(cl[k[len('clearance_'):]], cfg[k], msg=k)
        self.assertIs(cfg['clearance_pos_stop'], True)
        self.assertIs(cfg['clearance_push_vel'], True)
        self.assertEqual(cfg['clearance_pos_stop_margin_m'], 0.0)      # no margin change
        self.assertEqual((cfg['clearance_hard_m'], cfg['clearance_slow_m']), (0.4, 0.85))
        self.assertFalse(feg.FlightEnvelopeGuard.clearance_pos_stop)   # class default: off
        self.assertFalse(feg.FlightEnvelopeGuard.clearance_push_vel)

    def _stopfix_one(self, on, walls, vel_fwd, cmd_w, n=5):
        self.setUp()
        g = self.g
        self.stopfix_on(on)
        for _ in range(n):
            self.t += 0.05
            g.last_vision_time = g.last_range_time = rospy.Time.from_sec(self.t)
            self.world_pose(0.0, 0.0, 1.5)
            self.set_vel(vel_fwd, 0.0)
            self.scan_pts(self.walls_body(walls))
            g.fuel_cb(self.cmd(cmd_w[0], cmd_w[1], 1.5))      # zero velocity feed-forward
        return self.all_sent[-1]

    def test_stopfix_hover_point_ahead_limited_by_stopping_distance(self):
        """Run 20261122_172240 at -3..-2.3 s: nearest wall on the side (0.58 m), the wall that is
        hit 0.67 m ahead, FUEL's hover point 0.9 m ahead with zero velocity, vehicle closing at
        0.2 m/s. Before: only the clamp (setpoint on hard_m, ~0.27 m ahead). Now: d - hard_m -
        stopping distance."""
        walls = [('front', 0.67), ('left', 0.58)]
        old = self._stopfix_one(False, walls, 0.2, (0.0, 0.9))
        new = self._stopfix_one(True, walls, 0.2, (0.0, 0.9))
        self.assertGreater(old.position.x, 0.25)                 # camera x = body forward
        self.assertLessEqual(new.position.x, 0.67 - 0.40 - (0.2 * 0.3 + 0.04) + 0.01)
        self.assertGreater(new.position.x, 0.10)                 # still flies toward FUEL
        at_rest = self._stopfix_one(True, walls, 0.0, (0.0, 0.9))
        self.assertGreater(at_rest.position.x, 0.25)             # at rest: as before (hard_m)

    def test_stopfix_push_sends_outward_velocity(self):
        walls = [('front', 0.30)]
        old = self._stopfix_one(False, walls, 0.1, (0.0, 0.5))
        new = self._stopfix_one(True, walls, 0.1, (0.0, 0.5))
        self.assertGreaterEqual(old.velocity.x, -1e-9)           # before: zero velocity FF
        self.assertAlmostEqual(new.velocity.x, -(1.2 * 0.15 + 0.5 * 0.1), places=6)  # latched r_push 0.45
        self.assertAlmostEqual(new.velocity.y, 0.0, places=6)
        self.assertLess(new.position.x, 0.0)                     # push point still outward

    def test_stopfix_needs_ws2(self):
        walls = [('front', 0.30)]
        self.setUp()
        g = self.g
        self.stopfix_on(True)
        g.clearance_ws2_enable = False
        self.world_pose(0.0, 0.0, 1.5)
        self.set_vel(0.1, 0.0)
        self.scan_pts(self.walls_body(walls))
        g.fuel_cb(self.cmd(0.0, 0.5, 1.5))
        self.assertGreaterEqual(self.all_sent[-1].velocity.x, -1e-9)

    def closed_loop_drift(self, fuel, walls_fn, steps, drift_mps, kp=0.6):
        """PX4-like loop (MPC_XY_P kp, as the sim airframe's 0.6) on the EKF state, while the true
        vehicle drifts drift_mps toward +y (world) unseen by the EKF (run 20261122_172240: EKF
        y-velocity 0.03-0.07 m/s vs ground truth 0.14-0.15). Scans from the true position.
        Returns the minimum true distance."""
        g = self.g
        pe, v, ar, off, dmin = np.zeros(2), np.zeros(2), np.zeros(2), np.zeros(2), 9.0
        for i in range(steps):
            self.t += 0.01
            g.last_vision_time = g.last_range_time = rospy.Time.from_sec(self.t)
            self.world_pose(pe[0], pe[1], 1.5)
            self.set_vel(v[1], -v[0])
            off[1] += drift_mps * 0.01
            walls = walls_fn(pe + off)
            dmin = min(dmin, min(d for _, d in walls))
            if i % 10 == 0:
                self.scan_pts(self.walls_body(walls))
            pf, vf = fuel(pe)
            m = self.cmd(pf[0], pf[1], 1.5)
            m.velocity.x, m.velocity.y = vf[1], -vf[0]
            g.fuel_cb(m)
            t = self.all_sent[-1]
            psp = np.array([-t.position.y, t.position.x])
            vff = np.array([-t.velocity.y, t.velocity.x])
            aff = np.array([-t.acceleration_or_force.y, t.acceleration_or_force.x])
            a = aff + 1.8 * (vff + kp * (psp - pe) - v)
            nrm = math.hypot(*a)
            if nrm > 4.6:
                a = a * 4.6 / nrm
            ar += (a - ar) * 0.01 / 0.06
            v = v + ar * 0.01
            pe = pe + v * 0.01
        return dmin

    def test_stopfix_push_holds_against_unseen_drift(self):
        """FUEL hover point 0.9 m ahead (zero velocity) behind a wall 0.67 m ahead, in a corner;
        the vehicle drifts 0.1 m/s toward the wall unseen by the EKF. Before: the position-only
        push lets it in to ~0.28 m (sim: guard dmin median 0.266 in PUSH). Now >= 0.34 m."""
        fuel = lambda p: ((p[0] + 0.3, p[1] + 0.9), (0.0, 0.0))
        walls = lambda p: [('front', 0.67 - p[1]), ('left', 0.58 + p[0])]
        res = {}
        for on in (False, True):
            self.setUp()
            self.stopfix_on(on)
            res[on] = self.closed_loop_drift(fuel, walls, 600, 0.10)
        self.assertLess(res[False], 0.30)
        self.assertGreater(res[True], 0.34)
        for on in (False, True):                               # no drift: never inside hard_m
            self.setUp()
            self.stopfix_on(on)
            self.assertGreater(self.closed_loop_drift(fuel, walls, 600, 0.0), 0.40)

    def test_stopfix_door_1m_still_passes(self):
        """1.0 m door in a 0.15 m thick wall, FUEL straight through at 0.5 m/s, 0 / 3 / 6 cm off
        the centre line, stop fix on: passes, never inside hard_m, not slower than without."""
        step = 0.025
        xs = np.arange(-2.0, 2.0 + 1e-9, step)
        xs = xs[np.abs(xs) >= 0.5]
        ys = np.arange(1.0, 1.15 + 1e-9, step)
        W = np.concatenate([np.stack([xs, np.full_like(xs, 1.0)], 1),
                            np.stack([xs, np.full_like(xs, 1.15)], 1)]
                           + [np.stack([np.full_like(ys, sx), ys], 1) for sx in (-0.5, 0.5)])
        for off in (0.0, 0.03, 0.06):
            out = {}
            for on in (False, True):
                self.setUp()
                self.stopfix_on(on)

                def scan(p):
                    b = np.stack([W[:, 1] - p[1], -(W[:, 0] - p[0])], 1)
                    r = np.hypot(b[:, 0], b[:, 1])
                    self.scan_pts(b[(r >= 0.2) & (r <= 2.0)])
                walls = lambda p: [('door', float(np.hypot(W[:, 0] - p[0], W[:, 1] - p[1]).min()))]
                out[on] = self.closed_loop(lambda t, p: ((off, p[1] + 0.4), (0.0, 0.5)), walls,
                                           (0.0, 0.5), 600, scan_fn=scan)
            self.assertGreater(out[True]['sent'][-1][1], 2.0, msg='off %.2f' % off)
            self.assertGreater(out[True]['dmin'], 0.40, msg='off %.2f' % off)
            self.assertGreater(out[True]['sent'][-1][1], out[False]['sent'][-1][1] - 0.10)

    # -- 2026-11-25 centre: clearance measured from base_link (clearance_center_on_base) --------
    AM_OFF = (0.08014, 0.02329, 0.06073)     # airmouse_mid360 body_offset_in_base

    def center_setup(self, on, off=(0.08, 0.0, 0.0)):
        """Shipped config (smooth B, rear, WS-2, stop fix; hard 0.40 / slow 0.85), vehicle at the
        origin with yaw 0, in OFFBOARD, the given body offset and centre flag."""
        self.setUp()
        self.stopfix_on(True)
        g = self.g
        g.body_offset = list(off)
        g.clearance_center_on_base = on
        g.last_vision_time = g.last_range_time = rospy.Time.from_sec(self.t)
        self.world_pose(0.0, 0.0, 1.5)
        self.set_vel(0.0, 0.0)
        self.state()
        return g

    @staticmethod
    def wall_line(kind, d):
        """Body-frame wall line at distance d from the LiDAR/IMU origin (cropped like the scan)."""
        s = np.linspace(-1.0, 1.0, 81)
        x = {'front': np.full_like(s, d), 'rear': np.full_like(s, -d)}.get(kind, s)
        y = {'left': np.full_like(s, d), 'right': np.full_like(s, -d)}.get(kind, s)
        pts = np.stack([x, y], axis=1)
        r = np.hypot(pts[:, 0], pts[:, 1])
        return pts[(r >= 0.20) & (r <= 2.0)]

    def filter_at_origin(self):
        g = self.g
        return g._clearance_filter(g._current_pose_world(), 0.0, 0.0, 0.0, 0.0)

    def test_center_class_default_off_and_param_plumbed(self):
        self.assertFalse(feg.FlightEnvelopeGuard.clearance_center_on_base)
        self.assertIn('clearance_center_on_base', feg.FlightEnvelopeGuard._CENTER_PARAMS)
        import yaml
        cfg = yaml.safe_load(open(self.GUARD_YAML))['flight_envelope_guard']
        self.assertIs(cfg['clearance_center_on_base'], False)     # shipped default (x500)
        am = os.path.join(os.path.dirname(self.GUARD_YAML), 'flight_envelope_guard_airmouse_mid360.yaml')
        f4 = os.path.join(os.path.dirname(self.GUARD_YAML), 'flight_envelope_guard_f450_mid360.yaml')
        am_cfg = yaml.safe_load(open(am))['flight_envelope_guard']
        self.assertIs(am_cfg['clearance_center_on_base'], True)
        self.assertEqual((am_cfg['clearance_hard_m'], cfg['clearance_slow_m']), (0.40, 0.85))
        self.assertNotIn('clearance_slow_m', am_cfg)               # no margin override
        self.assertNotIn('clearance_center_on_base', yaml.safe_load(open(f4))['flight_envelope_guard'])

    def test_center_flag_off_ignores_offset(self):
        # flag off: the body offset does not touch the clearance (as before), any vehicle
        for kind in ('rear', 'front', 'left'):
            g = self.center_setup(False, self.AM_OFF)
            self.scan_live(self.wall_line(kind, 0.40))
            self.assertAlmostEqual(g.clearance_near[0], 0.40, places=6)
            self.assertIsNone(self.filter_at_origin()[6])
        # flag on with a zero offset: the same arrays as off (x500 with a zero offset)
        g = self.center_setup(True, (0.0, 0.0, 0.16))
        pts = self.wall_line('rear', 0.40)
        self.scan_live(pts)
        self.assertIs(g.clearance_pts, g.clearance_live_pts)
        self.assertAlmostEqual(g.clearance_near[0], 0.40, places=6)

    def test_center_rear_wall_040_is_032_and_pushes(self):
        g = self.center_setup(True)
        self.scan_live(self.wall_line('rear', 0.40))
        d, n = g.clearance_near
        self.assertAlmostEqual(d, 0.32, places=6)
        self.assertAlmostEqual(n[0], 1.0, places=6)               # away from the wall = forward
        xw, yw, _, _, _, _, code = self.filter_at_origin()
        self.assertEqual(code, feg.clr.CODE_PUSH)                 # inside hard_m 0.40
        self.assertGreater(yw, 0.0)                               # pushed forward (world +y)
        self.assertAlmostEqual(xw, 0.0, places=6)
        # the same wall with the flag off: on hard_m exactly, no push
        g = self.center_setup(False)
        self.scan_live(self.wall_line('rear', 0.40))
        self.assertIsNone(self.filter_at_origin()[6])

    def test_center_front_wall_040_is_048_and_side_unchanged(self):
        g = self.center_setup(True)
        self.scan_live(self.wall_line('front', 0.40))
        self.assertAlmostEqual(g.clearance_near[0], 0.48, places=6)
        for kind in ('left', 'right'):                           # first order: the line slides
            g = self.center_setup(True)
            self.scan_live(self.wall_line(kind, 0.40))
            self.assertAlmostEqual(g.clearance_near[0], 0.40, places=3)   # 2.5 cm point spacing
        # the airmouse's own offset: the IMU is also 0.023 m left of base_link
        g = self.center_setup(True, self.AM_OFF)
        self.scan_live(self.wall_line('left', 0.40))
        self.assertAlmostEqual(g.clearance_near[0], 0.40 + 0.02329, places=3)
        g = self.center_setup(True, self.AM_OFF)
        self.scan_live(self.wall_line('rear', 0.40))
        self.assertAlmostEqual(g.clearance_near[0], 0.40 - 0.08014, places=4)

    def test_center_sectors_and_feed_from_base(self):
        g = self.center_setup(True)
        self.scan_live(np.concatenate([self.wall_line('rear', 0.50), self.wall_line('front', 0.70)]))
        ds = sorted(round(d, 3) for d, n in g.clearance_sectors if n is not None and abs(n[1]) < 1e-6)
        self.assertIn(0.42, ds)                                   # rear 0.50 - 0.08
        self.assertIn(0.78, ds)                                   # front 0.70 + 0.08
        snap = g.clearance_snapshot()
        self.assertAlmostEqual(snap['d'], 0.42, places=3)
        self.assertAlmostEqual(abs(snap['bear']), 180.0, places=1)

    def test_center_memories_stay_in_imu_frame(self):
        g = self.center_setup(True, self.AM_OFF)
        g.clearance_memory_s = 1.0
        pts = self.wall_line('rear', 0.40)
        self.scan_live(pts)
        np.testing.assert_allclose(g.clearance_memory[-1][1], pts)        # stored unshifted
        np.testing.assert_allclose(g.clearance_live_pts, pts + np.array(self.AM_OFF[:2]))
        # rear memory: world voxels at the IMU pose = the unshifted points (pose at the origin)
        mem = g.clr_rear_mem
        if mem.size():
            body = feg.clr._world_to_body(mem.xy, g._body_pose_c())
            self.assertLess(float(np.abs(body[:, 0] + 0.40).max()), 1e-6)

    def test_center_pose_is_base_link(self):
        g = self.center_setup(True, self.AM_OFF)
        self.pose_yaw(0.0, 0.0, 1.5, 0.7)
        x, y, yaw = g._clr_pose_c()
        bx, by = self.AM_OFF[:2]
        bp = g._body_pose_c()
        self.assertAlmostEqual(x, bp[0] - (math.cos(0.7) * bx - math.sin(0.7) * by), places=9)
        self.assertAlmostEqual(y, bp[1] - (math.sin(0.7) * bx + math.cos(0.7) * by), places=9)
        self.assertEqual(yaw, bp[2])
        g.clearance_center_on_base = False
        self.assertEqual(g._clr_pose_c(), g._body_pose_c())

    def test_center_setpoint_conversion_unchanged(self):
        # free space (wall 1.5 m away): the sent position is FUEL's minus R(yaw) b either way
        out = {}
        for on in (False, True):
            g = self.center_setup(on, self.AM_OFF)
            self.scan_live(self.wall_line('front', 1.5))
            m = self.cmd(0.10, 0.20, 1.5)
            m.yaw = 0.7
            g.fuel_cb(m)
            t = self.all_sent[-1]
            out[on] = (t.position.x, t.position.y, t.position.z)
        self.assertEqual(out[False], out[True])
        bx, by, bz = self.AM_OFF
        c, s = math.cos(0.7), math.sin(0.7)
        self.assertAlmostEqual(out[True][0], 0.20 - (c * bx - s * by), places=6)
        self.assertAlmostEqual(out[True][1], -0.10 - (s * bx + c * by), places=6)

    def test_center_rear_approach_stops_base_link_outside_hard_m(self):
        """Backward at a wall seen before a 180 deg turn (rear memory on), LiDAR 0.08 m ahead of
        base_link. dmin is from the odometry body; base_link is bx closer to a wall behind."""
        bx, by = self.AM_OFF[:2]
        for v0 in (0.6, 1.0):
            off = self.rear_approach(mem=True, v0=v0, body_off=(bx, by), center=False)
            on = self.rear_approach(mem=True, v0=v0, body_off=(bx, by), center=True)
            base_off, base_on = off['dmin'] - bx, on['dmin'] - bx
            self.assertLess(base_off, 0.40, msg='flag off, v0=%.1f: base %.3f' % (v0, base_off))
            self.assertGreaterEqual(base_on, 0.40, msg='flag on, v0=%.1f: base %.3f' % (v0, base_on))
            self.assertGreater(base_on, base_off + 0.05)

    # -- 2026-11-27 strike fix F1: boundary clamp vs the clearance push / brake ----------------
    # maze15 strikes (nidar_analysis/strike_rca/report.md): outermost corridor, interior wall face
    # on the arena-centre side, real outer wall 1.039 m away beyond the eff_x fence; the corridor
    # centre is inside the 0.3 m boundary band, where the clamp zeroed the outward push / brake.
    # Here eff_xw_max = 7.0 (setUp), vehicle at x = eff - 0.2; yaw 0: body left = world -x.
    @staticmethod
    def _w_vel(msg):
        """World (x, y) velocity / acceleration of a sent PositionTarget (camera x = world y)."""
        return ((-msg.velocity.y, msg.velocity.x),
                (-msg.acceleration_or_force.y, msg.acceleration_or_force.x))

    def _strike_one(self, yield_on, walls, vel_w, cmd_w, pose_w=(6.8, 0.0), n=5,
                    fuel_v_w=(0.0, 0.0), fuel_a_w=(0.0, 0.0), ws2=True):
        self.setUp()
        g = self.g
        self.stopfix_on(True)
        if not ws2:
            g.clearance_ws2_enable = False
        g.clearance_boundary_yield = yield_on
        for _ in range(n):
            self.t += 0.05
            g.last_vision_time = g.last_range_time = rospy.Time.from_sec(self.t)
            self.world_pose(pose_w[0], pose_w[1], 1.5)
            self.set_vel(vel_w[1], -vel_w[0])
            self.scan_pts(self.walls_body(walls))
            m = self.cmd(cmd_w[0], cmd_w[1], 1.5)
            m.velocity.x, m.velocity.y = fuel_v_w[1], -fuel_v_w[0]
            m.acceleration.x, m.acceleration.y = fuel_a_w[1], -fuel_a_w[0]
            g.fuel_cb(m)
        return self.all_sent[-1]

    def test_strike_fix_class_default_on(self):
        self.assertTrue(feg.FlightEnvelopeGuard.clearance_boundary_yield)
        self.assertIn('clearance_boundary_yield', feg.FlightEnvelopeGuard._BOUNDARY_YIELD_PARAMS)

    def test_strike_fix_obstacle_toward(self):
        pts = np.array([[0.0, 0.30], [1.0, 0.0]])
        self.assertTrue(feg.obstacle_toward(pts, (0.0, 1.0), 0.45, 0.5))     # left, 0.30 m
        self.assertFalse(feg.obstacle_toward(pts, (0.0, -1.0), 0.45, 0.5))   # nothing right
        self.assertFalse(feg.obstacle_toward(pts, (1.0, 0.0), 0.45, 0.5))    # ahead but 1.0 m
        self.assertTrue(feg.obstacle_toward(pts, (1.0, 0.0), 1.05, 0.5))
        self.assertFalse(feg.obstacle_toward(np.array([[0.30, 0.30]]), (0.0, 1.0), 0.45, 0.8))  # 45 deg off
        self.assertTrue(feg.obstacle_toward(np.array([[0.30, 0.30]]), (0.0, 1.0), 0.45, 0.5))
        self.assertFalse(feg.obstacle_toward(np.zeros((0, 2)), (1.0, 0.0), 0.45, 0.5))

    def test_strike_fix_push_toward_boundary_not_zeroed(self):
        """Interior wall 0.25 m on the arena-centre side (world -x), outer wall 0.79 m on the
        boundary side (beyond hard_m + release_m), vehicle drifting toward the interior wall."""
        walls = [('left', 0.25), ('right', 0.79)]
        old = self._strike_one(False, walls, (-0.1, 0.0), (6.8, 0.0))
        new = self._strike_one(True, walls, (-0.1, 0.0), (6.8, 0.0))
        (ov, oa), (nv, na) = self._w_vel(old), self._w_vel(new)
        self.assertLessEqual(ov[0], 1e-9)                    # before: push velocity zeroed
        self.assertLessEqual(oa[0], 1e-9)                    # before: brake zeroed
        need = min(0.3, 1.2 * (0.45 - 0.25) + 0.5 * 0.1)     # push_velocity, latched r_push 0.45
        self.assertAlmostEqual(nv[0], need, places=6)        # now: the outward push is sent
        self.assertGreater(na[0], 0.0)                       # and the outward brake
        self.assertGreater(-new.position.y, 6.8)             # push point outward ...
        self.assertLessEqual(-new.position.y, 7.0 + 1e-9)    # ... never beyond the fence

    def test_strike_fix_push_toward_lower_boundary_mirrored(self):
        walls = [('right', 0.25), ('left', 0.79)]            # right = world +x (arena centre)
        new = self._strike_one(True, walls, (0.1, 0.0), (-6.8, 0.0), pose_w=(-6.8, 0.0))
        old = self._strike_one(False, walls, (0.1, 0.0), (-6.8, 0.0), pose_w=(-6.8, 0.0))
        (ov, oa), (nv, na) = self._w_vel(old), self._w_vel(new)
        self.assertGreaterEqual(ov[0], -1e-9)
        self.assertGreaterEqual(oa[0], -1e-9)
        self.assertAlmostEqual(nv[0], -min(0.3, 1.2 * 0.20 + 0.5 * 0.1), places=6)
        self.assertLess(na[0], 0.0)
        self.assertGreaterEqual(-new.position.y, -7.0 - 1e-9)

    def test_strike_fix_fuel_toward_boundary_still_zeroed(self):
        """No push (no wall near): FUEL's velocity / accel toward the boundary is still removed."""
        walls = [('left', 2.0)]
        for on in (True, False):
            sent = self._strike_one(on, walls, (0.0, 0.0), (6.9, 0.0),
                                    fuel_v_w=(0.4, 0.0), fuel_a_w=(0.3, 0.0))
            v, a = self._w_vel(sent)
            self.assertLessEqual(v[0], 1e-9, msg='yield %s' % on)
            self.assertLessEqual(a[0], 1e-9, msg='yield %s' % on)

    def test_strike_fix_push_does_not_carry_fuel_toward_boundary(self):
        """During a push FUEL's own feed-forward toward the boundary stays removed: only the
        guard's push (<= clearance_push_vel_max) goes out."""
        walls = [('left', 0.25), ('right', 0.79)]
        sent = self._strike_one(True, walls, (-0.1, 0.0), (6.9, 0.0), fuel_v_w=(0.5, 0.0))
        v, _ = self._w_vel(sent)
        self.assertAlmostEqual(v[0], min(0.3, 1.2 * 0.20 + 0.5 * 0.1), places=6)
        self.assertLessEqual(v[0], self.g.clearance_push_vel_max + 1e-9)

    def test_strike_fix_outer_wall_in_push_zone_keeps_clamp(self):
        """The real wall on the boundary side within hard_m + release_m: no yield, as before."""
        walls = [('left', 0.25), ('right', 0.42)]
        sent = self._strike_one(True, walls, (-0.1, 0.0), (6.8, 0.0))
        v, a = self._w_vel(sent)
        self.assertLessEqual(v[0], 1e-9)
        self.assertLessEqual(a[0], 1e-9)

    def test_strike_fix_position_never_beyond_fence(self):
        """Push point beyond eff_xw_max (wall 0.12 m on the centre side: push point ~0.28 m past
        the vehicle): the sent position stays on the fence, with WS-2 position protection and
        without it (a PUSH bypasses _smooth_position's backstop there). FUEL points beyond the
        fence are rejected by validate_command, as before."""
        for ws2 in (True, False):
            for pose_x, cmd_x in ((6.95, 6.95), (6.95, 7.0), (6.8, 7.0)):
                sent = self._strike_one(True, [('left', 0.12), ('right', 2.0)], (-0.1, 0.0),
                                        (cmd_x, 0.0), pose_w=(pose_x, 0.0), ws2=ws2)
                self.assertLessEqual(-sent.position.y, 7.0 + 1e-9,
                                     msg='ws2 %s pose %.2f cmd %.2f' % (ws2, pose_x, cmd_x))

    def test_strike_fix_no_yield_while_landing_or_without_scan(self):
        walls = [('left', 0.25), ('right', 0.79)]
        self.setUp()
        g = self.g
        self.stopfix_on(True)
        self.world_pose(6.8, 0.0, 1.5)
        self.scan_pts(self.walls_body(walls))
        g._clr_pos_ctx = None                                # clearance inactive this cycle
        self.assertEqual(g._boundary_yield_sides(feg.clr.CODE_PUSH), frozenset())
        g._clr_pos_ctx = (0.0, 1.0, [], (0.0, 0.0), 0.85, [])   # c, s of yaw_w = pi/2 (yaw 0)
        # -x: interior wall at 0.25; +-y: that wall's points 30-60 deg off within 0.45 m count too
        self.assertEqual(g._boundary_yield_sides(feg.clr.CODE_PUSH), frozenset({'x_max'}))
        self.assertEqual(g._boundary_yield_sides(None), frozenset())   # neither push nor brake
        self.assertEqual(g._boundary_yield_sides(None, (0.5, 0.0)), frozenset({'x_max'}))
        g.landing = True
        self.assertEqual(g._boundary_yield_sides(feg.clr.CODE_PUSH), frozenset())

    # -- 2026-11-28 strike fix F3: push / brake closed on the scanned distance -----------------
    # Run 20261128_191917 (batch 7 run 3): the guard saw the wall (scan 0.07-0.09 m below truth)
    # and pushed, but EKF velocity drifted 0.34 m/s AWAY from the wall; PX4 tracked that biased
    # velocity to the pushed setpoint, so the true motion stayed toward the wall (contact at true
    # 0.23 m, prop circle 0.2435). Geometry as F1: interior wall on the world -x side (body left
    # at yaw 0), push toward +x; eff_xw_max 7.0 (setUp).
    F3_WALL_X = 6.33

    def closed_loop_bias(self, steps=600, bias=0.34, dist=0.0, d0=0.47, scan_off=0.08,
                         noise=0.01, tau=0.3, kp=0.0, seed=7, f3=True, land_at=None,
                         stale_after=None):
        """Guard in the loop. True x position p (wall at F3_WALL_X: true d = p - wall). PX4 model
        (velocity loop on the biased EKF velocity): v_ekf -> v_sp = v_ff + kp (p_sp - p) with a
        first-order lag tau, plus the accel feed-forward; true v = v_ekf - bias (outward) - dist
        (inward drift). The guard measures v_ekf; the scan (10 Hz) gives d_true - scan_off + noise
        (Gaussian, sigma noise). kp 0: the position push is neutralised (fence-capped in the run),
        only the velocity / accel feed-forward acts. FUEL: hover point 0.3 m along the wall.
        Returns dict(t, d_true, d_scan, esc, sent_vx, brake_x), one entry per step."""
        g = self.g
        self.stopfix_on(True)
        self.state()
        g.clearance_scan_closure = f3
        rng = np.random.default_rng(seed)
        p = np.array([self.F3_WALL_X + d0, 0.0])
        ve = np.zeros(2)
        out = dict(t=[], d_true=[], d_scan=[], esc=[], sent_vx=[], brake_x=[])
        d_scan = None
        for i in range(steps):
            self.t += 0.01
            g.last_vision_time = g.last_range_time = rospy.Time.from_sec(self.t)
            if land_at is not None and i * 0.01 >= land_at:
                g.landing = True
            self.world_pose(p[0], p[1], 1.5)
            self.set_vel(ve[1], -ve[0])
            d_true = p[0] - self.F3_WALL_X
            if i % 10 == 0 and (stale_after is None or i * 0.01 < stale_after):
                d_scan = d_true - scan_off + (rng.normal(0.0, noise) if noise else 0.0)
                self.scan_pts(self.walls_body([('left', d_scan)]))
            m = self.cmd(p[0], p[1] + 0.3, 1.5)
            g.fuel_cb(m)
            t = self.all_sent[-1]
            psp = np.array([-t.position.y, t.position.x])
            vff = np.array([-t.velocity.y, t.velocity.x])
            aff = np.array([-t.acceleration_or_force.y, t.acceleration_or_force.x])
            vsp = vff + kp * (psp - p)
            ve = ve + ((vsp - ve) / tau + aff) * 0.01
            vt = ve - np.array([bias + dist, 0.0])
            p = p + vt * 0.01
            out['t'].append(i * 0.01)
            out['d_true'].append(d_true)
            out['d_scan'].append(d_scan)
            out['sent_vx'].append(vff[0])
            out['brake_x'].append(g.clr_brake_w[0])
            out['esc'].append(max([tr['esc'] for tr in g.clr_closure.tracks], default=0.0))
        return {k: np.array(v, dtype=float) for k, v in out.items()}

    def test_f3_run191917_ekf_bias_keeps_true_clearance(self):
        # EKF velocity +0.34 m/s away from the wall, scanned d = true d - 0.08 (+ 1-2 cm noise).
        for seed, noise in ((7, 0.01), (3, 0.02)):
            on = self.closed_loop_bias(seed=seed, noise=noise, f3=True)
            self.setUp()
            off = self.closed_loop_bias(seed=seed, noise=noise, f3=False)
            self.setUp()
            self.assertGreater(on['d_true'].min(), 0.30, msg=seed)      # prop circle 0.2435
            self.assertGreater(on['d_true'][-100:].min(), 0.38, msg=seed)   # pushed back out
            self.assertGreater(on['esc'].max(), 0.0, msg=seed)
            self.assertLessEqual(on['sent_vx'].max(), 0.6 + 1e-9, msg=seed)  # push_vel_max_scan
            # flag off (= before F3): the push (cap 0.3 m/s) is absorbed by the bias -> contact
            self.assertLess(off['d_true'].min(), 0.2435, msg=seed)
            self.assertEqual(off['esc'].max(), 0.0, msg=seed)
            self.assertLessEqual(off['sent_vx'].max(), 0.3 + 1e-9, msg=seed)

    def test_f3_flag_off_never_uses_the_scan_closure(self):
        from unittest import mock

        def boom(*a, **k):
            raise AssertionError('F3 path used with clearance_scan_closure False')
        with mock.patch.object(feg.clr, 'push_velocity_scan', boom), \
                mock.patch.object(feg.clr, 'raise_toward_speed', boom), \
                mock.patch.object(feg.clr.ClosureTracker, 'update', boom):
            r = self.closed_loop_bias(steps=200, f3=False)
        self.assertEqual(self.g.clr_closure.tracks, [])
        self.assertEqual(self.g.clr_f3_diag, (None, 0.0))
        self.assertLess(r['d_true'].min(), 0.40)                     # the push did act

    def test_f3_brake_uses_scanned_closing_speed(self):
        # EKF says 0.3 m/s away from the left wall, the scan closes at 0.1 m/s inside r_push.
        for f3 in (True, False):
            self.setUp()
            g = self.g
            self.stopfix_on(True)
            self.state()
            g.clearance_scan_closure = f3
            self.world_pose(0.0, 0.0, 1.5)
            for i in range(80):
                self.t += 0.01
                g.last_vision_time = g.last_range_time = rospy.Time.from_sec(self.t)
                self.set_vel(0.0, -0.3)
                if i % 10 == 0:
                    self.scan_pts(self.walls_body([('left', 0.39 - 0.01 * (i // 10))]))
                g.fuel_cb(self.cmd(0.0, 0.3, 1.5))
            vm = g._clr_brake_ctx[3]
            vt = feg.clr.toward_speed(vm, (0.0, -1.0))               # toward the left wall
            if f3:
                self.assertAlmostEqual(g.clr_f3_diag[0], 0.1, places=2)
                self.assertAlmostEqual(vt, 0.1, places=2)
            else:
                self.assertEqual(vt, 0.0)
                self.assertAlmostEqual(vm[1], -0.3, places=6)

    def test_f3_escalation_dropped_on_landing_and_stale_scan(self):
        r = self.closed_loop_bias(steps=400, land_at=2.5)
        self.assertGreater(r['esc'][(r['t'] > 1.0) & (r['t'] < 2.5)].max(), 0.0)
        self.assertEqual(r['esc'][r['t'] >= 2.5].max(), 0.0)
        self.assertEqual(self.g.clr_closure.tracks, [])
        self.setUp()
        r = self.closed_loop_bias(steps=400, stale_after=2.5)
        self.assertGreater(r['esc'][(r['t'] > 1.0) & (r['t'] < 2.5)].max(), 0.0)
        self.assertEqual(r['esc'][r['t'] > 2.5 + 0.3 + 0.05].max(), 0.0)   # clearance_stale_s 0.3

    def test_f3_scan_closure_step_needs_armed_offboard(self):
        g = self.g
        self.stopfix_on(True)
        g.clearance_scan_closure = True
        g.clr_closure.update(1.0, [(0.3, (1.0, 0.0))])
        for armed, mode in ((False, 'OFFBOARD'), (True, 'POSCTL')):
            self.state(armed=armed, mode=mode)
            g.clr_closure.update(2.0, [(0.3, (1.0, 0.0))])
            self.assertIsNone(g._scan_closure_step(1.0, 0.0, []))
            self.assertEqual(g.clr_closure.tracks, [])
            self.assertEqual(g.clr_f3_diag, (None, 0.0))
        g.current_state = None
        self.assertIsNone(g._scan_closure_step(1.0, 0.0, []))

    def test_f3_scan_window_below_lost_s_is_clamped_no_index_error(self):
        g = self.g
        g.clearance_scan_window_s = 0.2
        r = self.closed_loop_bias(steps=300)
        self.assertGreaterEqual(g.clr_closure.window_s, g.clr_closure.lost_s)
        self.assertGreater(r['d_true'].min(), 0.30)

    def test_f3_escalation_decays_when_opening(self):
        g = self.g
        self.stopfix_on(True)
        self.state()
        g.clearance_scan_closure = True
        g.clearance_scan_time = rospy.Time.from_sec(0.0)
        self.world_pose(0.0, 0.0, 1.5)
        for i in range(8):                            # closing inside hard_m: esc builds
            self.t += 0.1
            g.clearance_scan_time = rospy.Time.from_sec(self.t)
            g.clearance_near = (0.30 - 0.02 * i, (1.0, 0.0))
            g._scan_closure_step(1.0, 0.0, [])
        e0 = g.clr_closure.tracks[0]['esc']
        self.assertGreater(e0, 0.0)
        for i in range(8):                            # opening at 0.5 m/s: esc released
            self.t += 0.1
            g.clearance_scan_time = rospy.Time.from_sec(self.t)
            g.clearance_near = (0.17 + 0.05 * i, (1.0, 0.0))
            g._scan_closure_step(1.0, 0.0, [])
        self.assertLess(g.clr_closure.tracks[0]['esc'], e0)

    def test_f3_shipped_config_matches_mission_config(self):
        import yaml
        with open(self.GUARD_YAML) as fh:
            cfg = yaml.safe_load(fh)['flight_envelope_guard']
        with open(self.MISSION_YAML) as fh:
            cl = yaml.safe_load(fh)['nidar']['guard']['clearance']
        for k in feg.FlightEnvelopeGuard._SCAN_CLOSURE_PARAMS:
            self.assertEqual(cl[k[len('clearance_'):]], cfg[k], msg=k)
            if k != 'clearance_scan_closure':   # class default stays True; the yaml switches F3 off
                self.assertEqual(getattr(feg.FlightEnvelopeGuard, k), cfg[k], msg=k)   # class default
        # F3 was rolled back on 28 Nov (door-jamb contacts in batch 9); re-enabling
        # needs a doorway-aware redesign. Shipped value must be False until then.
        self.assertIs(cfg['clearance_scan_closure'], False)
        self.assertEqual(cfg['clearance_push_vel_max_scan'], 0.6)
        self.assertGreater(cfg['clearance_push_vel_max_scan'], cfg['clearance_push_vel_max'])
        self.assertEqual((cfg['clearance_hard_m'], cfg['clearance_slow_m']), (0.4, 0.85))


if __name__ == '__main__':
    unittest.main()
