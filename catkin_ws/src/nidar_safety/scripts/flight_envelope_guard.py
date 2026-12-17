#!/usr/bin/env python3
"""
Flight Envelope Guard Node (Production Grade)
=============================================
Project: NIDAR 2026 AirMouse

Responsibility:
1. Make World-frame validation authoritative using verified TF transform:
   X_world = -Y_camera_init
   Y_world =  X_camera_init - 6.5
   Z_world =  Z_camera_init + 0.1
2. Separate position and velocity safety:
   - Directionally clamp velocity components near boundary margins.
   - Force VX = VY = VZ = 0 and set IGNORE_VX|VY|VZ when holding position.
3. Safe HOLD state:
   - Stream last safe world position at 20 Hz when FUEL is replanning.
   - Preserves PX4 OFFBOARD state without triggering failsafe landing.
4. Strengthened Guard Diagnostics:
   - Publish explicit rejection reasons (OUT_OF_BOUNDS_X, OUT_OF_BOUNDS_Y, OUT_OF_BOUNDS_Z, BOUNDARY_CROSSING, etc.).
   - Log both camera_init and world frame coordinates for 100% auditability.
"""

import sys
import os
if '/opt/ros/noetic/lib/python3/dist-packages' not in sys.path:
    sys.path.insert(0, '/opt/ros/noetic/lib/python3/dist-packages')
catkin_py = '/home/developer/NIDAR/catkin_ws/devel/lib/python3/dist-packages'
if os.path.exists(catkin_py) and catkin_py not in sys.path:
    sys.path.insert(0, catkin_py)

import csv
import json
import math
import time
import numpy as np
import rospy
from quadrotor_msgs.msg import PositionCommand
from mavros_msgs.msg import PositionTarget, State
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped, TwistStamped
from sensor_msgs.msg import PointCloud2, Range
from std_msgs.msg import Bool, String

# Launched through the catkin devel relay, sys.path[0] is devel/lib/nidar_safety, not scripts/,
# so add this file's own directory before importing the sibling module.
_HERE = os.path.dirname(os.path.abspath(__file__))
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)
import clearance as clr   # same directory as this script (scripts/), pure numpy


def limit_setpoint_step(cur_xy, req_xy, max_step_m):
    """Bound the horizontal step from cur_xy to req_xy to at most max_step_m.

    Pure function (no rospy/ROS message dependency) so the step math can be
    unit tested directly -- same idiom as _slew_limit_yaw's rate limiting, but
    stateless: the caller supplies "current" each call instead of this function
    remembering the last output.

    Returns ((x, y), limited): req_xy unchanged if it is already within
    max_step_m of cur_xy (limited=False), otherwise cur_xy moved max_step_m
    straight toward req_xy (limited=True). max_step_m <= 0 disables limiting
    (always returns req_xy unchanged) so the param can be used as a kill switch.
    """
    cx, cy = cur_xy
    rx, ry = req_xy
    if max_step_m <= 0:
        return (rx, ry), False
    dx, dy = rx - cx, ry - cy
    dist = math.hypot(dx, dy)
    if dist <= max_step_m:
        return (rx, ry), False
    scale = max_step_m / dist
    return (cx + dx * scale, cy + dy * scale), True


def obstacle_toward(pts, u, r, cos_min):
    """2026-11-27 strike fix F1. True when any 2-D point of pts (N x 2, relative to the vehicle) lies
    closer than r and within acos(cos_min) of the unit direction u. Pure function (unit tested)."""
    p = np.asarray(pts, dtype=np.float64).reshape(-1, 2)
    if p.shape[0] == 0:
        return False
    d = np.hypot(p[:, 0], p[:, 1])
    near = d < r
    if not near.any():
        return False
    p, d = p[near], d[near]
    proj = p[:, 0] * u[0] + p[:, 1] * u[1]
    return bool(np.any(proj >= cos_min * d))


_PF_DTYPES = {1: 'i1', 2: 'u1', 3: 'i2', 4: 'u2', 5: 'i4', 6: 'u4', 7: 'f4', 8: 'f8'}


def cloud_to_xyz(msg):
    """PointCloud2 -> (N,3) float64 x,y,z, without the per-point python loop of read_points."""
    fields = {f.name: f for f in msg.fields}
    n = msg.width * msg.height
    if n == 0 or not all(k in fields for k in 'xyz'):
        return np.zeros((0, 3))
    order = '>' if msg.is_bigendian else '<'
    dt = np.dtype({
        'names': ['x', 'y', 'z'],
        'formats': [order + _PF_DTYPES[fields[k].datatype] for k in 'xyz'],
        'offsets': [fields[k].offset for k in 'xyz'],
        'itemsize': msg.point_step,
    })
    a = np.frombuffer(msg.data, dtype=dt, count=n)
    return np.stack([a['x'], a['y'], a['z']], axis=1).astype(np.float64)


def euler_from_quaternion(q):
    x, y, z, w = q[0], q[1], q[2], q[3]
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)
    sinp = 2.0 * (w * y - z * x)
    if abs(sinp) >= 1.0:
        pitch = math.copysign(math.pi / 2.0, sinp)
    else:
        pitch = math.asin(sinp)
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


class FlightEnvelopeGuard:
    def __init__(self):
        rospy.init_node('flight_envelope_guard', anonymous=False)

        # Load parameters
        param_ns = '~'
        if not rospy.has_param('~x_min') and rospy.has_param('~flight_envelope_guard/x_min'):
            param_ns = '~flight_envelope_guard/'
        elif not rospy.has_param('~x_min') and rospy.has_param('/flight_envelope_guard/x_min'):
            param_ns = '/flight_envelope_guard/'

        # World Frame Authoritative Boundaries (Gazebo World Frame)
        self.world_x_min = rospy.get_param(param_ns + 'world_x_min', -7.0)
        self.world_x_max = rospy.get_param(param_ns + 'world_x_max', 7.0)
        self.world_y_min = rospy.get_param(param_ns + 'world_y_min', -7.0)
        self.world_y_max = rospy.get_param(param_ns + 'world_y_max', 7.0)
        self.world_z_min = rospy.get_param(param_ns + 'world_z_min', 1.45)
        self.world_z_max = rospy.get_param(param_ns + 'world_z_max', 1.55)

        # Spawn pose in world coordinates. FAST-LIO plants camera_init wherever the vehicle
        # sits when it initialises, so the camera_init <-> world transform below is entirely
        # determined by this. It used to be the bare literal 6.5 inside camera_to_world(),
        # which silently became wrong the moment the vehicle stopped spawning at (0, -6.5) --
        # e.g. moving it onto a launch pad outside the arena. Defaults preserve the historical
        # in-arena spawn so behaviour is unchanged when the params are absent.
        # Populated from nidar/launch_pad/center in mission_config.yaml.
        self.spawn_world_x = rospy.get_param(param_ns + 'spawn_world_x', 0.0)
        self.spawn_world_y = rospy.get_param(param_ns + 'spawn_world_y', -6.5)
        self.spawn_world_z = rospy.get_param(param_ns + 'spawn_world_z', 0.1)

        self.boundary_margin = rospy.get_param(param_ns + 'boundary_margin', 0.2)
        self.boundary_margin_z = rospy.get_param(param_ns + 'boundary_margin_z', 0.2)
        self.publish_rate = rospy.get_param(param_ns + 'publish_rate', 20.0)
        self.default_altitude = rospy.get_param(param_ns + 'default_altitude', 1.5)

        # Max commanded yaw rate (rad/s). Generously above normal exploration turning
        # (heading_planner/max_yaw_rate is ~0.175 rad/s) so legitimate maneuvers are never
        # slowed down, but far below the ~20+ rad/s spikes FUEL's yaw-trajectory generator can
        # produce when it hits its own known "Yaw change rapidly!" case (planner_manager.cpp) —
        # that condition is currently only logged upstream, never clamped, so this is the last
        # line of defense against an unflyable yaw command reaching PX4.
        self.max_yaw_rate = rospy.get_param(param_ns + 'max_yaw_rate', 1.5)

        # Setpoint step limiter. traj_server.cpp jumps straight to a new trajectory's final
        # control point (zero velocity) when its start_time has already passed by the time the
        # message is received -- e.g. a replan whose planning + publish latency ran long against
        # a short bspline duration (logs/runs/20261029_120516: traj 46->47, a 3.8 m instant jump
        # to world (6.08,-1.45), PX4 then flying it straight-line at ~2.5 m/s past a wall at
        # 0.25 m clearance). Nothing upstream of this guard currently re-validates that case, so
        # it is the last line of defense: horizontally, move the forwarded setpoint toward the
        # requested one by at most this distance per accepted command instead of forwarding the
        # jump verbatim. Z is untouched -- vertical motion (takeoff climb, landing descent) is not
        # what this incident was about, and limiting it here would fight _z_floor()/land_zw_min.
        self.max_setpoint_step_m = rospy.get_param(param_ns + 'max_setpoint_step_m', 0.5)
        # Body-frame clearance guard (wall-strike fix P2, 2026-11-12;
        # PLANNING_DOCS/wall_strike_fix_proposal_2026-11-12.md). Last line of defense that needs
        # neither FUEL's map nor localisation: the current FAST-LIO body-frame scan, cropped to a
        # slab around the sensor, bounds every accepted setpoint to >= clearance_hard_m from any
        # return, pushes the setpoint out if the vehicle is already inside that radius, and caps
        # the velocity toward the wall at clearance_gain * (d - hard) below clearance_slow_m. A
        # scan older than clearance_stale_s disables it (the pre-existing behaviour).
        self.clearance_enable = bool(rospy.get_param(param_ns + 'clearance_enable', True))
        self.clearance_hard_m = rospy.get_param(param_ns + 'clearance_hard_m', 0.32)
        self.clearance_slow_m = rospy.get_param(param_ns + 'clearance_slow_m', 0.60)
        self.clearance_gain = rospy.get_param(param_ns + 'clearance_gain', 1.2)
        self.clearance_stale_s = rospy.get_param(param_ns + 'clearance_stale_s', 0.3)
        # 2026-11-22: a scan that is sim-time stale must stay stale this long in WALL time before
        # the check turns off. A sim /clock freeze+jump makes the last scan look > 0.3 s old on the
        # first tick after the jump, before the queued scans are delivered (run 20261122_115641).
        # On the real drone ROS time is wall time: clearance stays on this much longer on the last
        # scan. 0 = the old behaviour.
        self.clearance_stale_wall_s = rospy.get_param(param_ns + 'clearance_stale_wall_s', 0.25)
        # Scan crop: own-body box half-width and minimum range (FAST-LIO blind radius 0.2 m).
        self.clearance_body_half_m = rospy.get_param(param_ns + 'clearance_body_half_m', 0.12)
        self.clearance_r_min_m = rospy.get_param(param_ns + 'clearance_r_min_m', 0.20)
        # Asymmetric body-z crop band (LiDAR body frame): the rotors are ~0.20 m below the sensor.
        # Below clearance_low_alt_m above the takeoff height z_min is raised to
        # -(height - 0.10) so floor returns are never kept.
        self.clearance_z_min_m = rospy.get_param(param_ns + 'clearance_z_min_m', -0.30)
        self.clearance_z_max_m = rospy.get_param(param_ns + 'clearance_z_max_m', 0.15)
        # Wall-contact fixes (2026-11-12, issue 2). Braking accel from the MEASURED speed toward
        # each obstacle sector (own cap, applied after the feed-forward cap); toward-wall speed
        # cap evaluated lookahead_s ahead; short memory of body-frame points (rear sensing hole);
        # push/clamp hysteresis; yaw-rate cap near walls.
        self.clearance_brake_acc_max = rospy.get_param(param_ns + 'clearance_brake_acc_max', 2.0)
        self.clearance_lookahead_s = rospy.get_param(param_ns + 'clearance_lookahead_s', 0.3)
        self.clearance_memory_s = rospy.get_param(param_ns + 'clearance_memory_s', 1.0)
        self.clearance_release_m = rospy.get_param(param_ns + 'clearance_release_m', 0.05)
        self.clearance_yaw_rate_max = rospy.get_param(param_ns + 'clearance_yaw_rate_max', 0.5)
        # The yaw-rate cap acts only when the nearest return is closer than this (absolute, m).
        self.clearance_yaw_cap_m = rospy.get_param(param_ns + 'clearance_yaw_cap_m', 0.55)
        self.clearance_low_alt_m = rospy.get_param(param_ns + 'clearance_low_alt_m', 0.60)
        # Acceleration feed-forward magnitude limits (horizontal norm, vertical abs), m/s^2.
        self.max_accel_ff_xy = rospy.get_param(param_ns + 'max_accel_ff_xy', 1.0)
        self.max_accel_ff_z = rospy.get_param(param_ns + 'max_accel_ff_z', 0.5)
        self.clearance_cloud_topic = rospy.get_param(param_ns + 'clearance_cloud_topic',
                                                     '/cloud_registered_body')
        # 2026-11-17 smooth B: smoothing of the clearance layer (jerky-motion diagnosis causes 2
        # and 3). The class attributes below are the defaults (= 12 Nov behaviour); the yaml
        # (nidar/guard/clearance in mission_config.yaml) turns the smoothing on.
        for name in self._SMOOTH_B_PARAMS:
            setattr(self, name, rospy.get_param(param_ns + name, getattr(type(self), name)))
        # 2026-11-18 rear: rear blind spot of the pitched Mid-360 (class defaults below = off).
        for name in self._REAR_PARAMS:
            setattr(self, name, rospy.get_param(param_ns + name, getattr(type(self), name)))
        # 2026-11-20 WS-2: guard mechanism (wall-normal-only limits, C1 cap, protective position
        # smoothing). clearance_ws2_enable false = the behaviour before WS-2.
        for name in self._WS2_PARAMS:
            setattr(self, name, rospy.get_param(param_ns + name, getattr(type(self), name)))
        # 2026-11-21 jerk fix: brake stopping-distance floor (class default 0 = off).
        for name in self._JERK_PARAMS:
            setattr(self, name, rospy.get_param(param_ns + name, getattr(type(self), name)))
        # 2026-11-22 stop fix: stopping-distance position limit + PUSH velocity (class default off).
        for name in self._STOP_PARAMS:
            setattr(self, name, rospy.get_param(param_ns + name, getattr(type(self), name)))
        # 2026-11-25 centre: clearance measured from base_link (class default off).
        for name in self._CENTER_PARAMS:
            setattr(self, name, bool(rospy.get_param(param_ns + name, getattr(type(self), name))))
        # 2026-11-27 strike fix F1: boundary clamp yields to the clearance push/brake (class default ON).
        for name in self._BOUNDARY_YIELD_PARAMS:
            setattr(self, name, bool(rospy.get_param(param_ns + name, getattr(type(self), name))))
        # 2026-11-28 strike fix F3: push / brake closed on the scanned distance (class default ON).
        for name in self._SCAN_CLOSURE_PARAMS:
            val = rospy.get_param(param_ns + name, getattr(type(self), name))
            setattr(self, name, bool(val) if name == 'clearance_scan_closure' else float(val))
        self.clearance_pts = np.zeros((0, 2))
        self.clearance_near = (float('inf'), None)   # nearest_obstacle(clearance_pts), per scan
        self.clearance_sectors = []                  # clr.sector_obstacles, per scan
        self.clearance_scan_time = rospy.Time(0)
        self.clearance_z_min_used = None             # effective z_min of the last crop (diag)
        self.clearance_state = 'OK'    # OK | OFF | NO_SCAN | STALE (NO_SCAN/STALE only in flight)
        self.clearance_event_count = 0
        self._init_clearance_runtime()
        # Odometry body in base_link (FLU), metres. FUEL plans for the odometry body (FAST-LIO's
        # IMU); PX4 flies base_link to whatever it is sent. With the flight-controller IMU these
        # coincide (0,0,0). With the Mid-360's built-in IMU (x500_mid360) the body is ~8 cm above
        # base_link, so each accepted setpoint is shifted by -R_z(yaw).b before it reaches PX4,
        # or the IMU would fly that far from where FUEL put it. Generated by
        # apply_mission_config.py. With clearance_center_on_base (2026-11-25) its x/y also move the
        # clearance origin to base_link (_clr_center_xy).
        self.body_offset = [float(v) for v in rospy.get_param(param_ns + 'body_offset_in_base', [0.0, 0.0, 0.0])]
        self.commanded_yaw = None
        self.commanded_yaw_time = rospy.Time(0)

        # Vision (FAST-LIO) staleness watchdog. FAST-LIO/vision is PX4's *only* position-aiding
        # source here (GPS and baro-position are both off) -- if it stops updating (LiDAR
        # processing stall, CPU contention, scan degeneracy, anything), PX4's EKF free-integrates
        # on IMU alone with nothing to correct it, and can silently run away while we keep
        # forwarding "fresh" climb commands on top of an increasingly wrong internal state. This
        # tracks the age of the raw /Fast_LIO/odometry feed directly (not the EKF-fused pose,
        # which is exactly what can't be trusted once aiding is lost) and refuses to forward new
        # commands once it's stale, falling back to the existing safe-hold path instead.
        self.vision_timeout = rospy.get_param(param_ns + 'vision_timeout', 1.0)
        self.last_vision_time = rospy.Time(0)

        # Range (TFmini) staleness watchdog -- same idiom as vision_timeout above, required now
        # that TFmini is PX4's sole height reference (EKF2_HGT_REF=2): a stale/bad range reading
        # is exactly as serious a failure mode as a vision stall, since nothing inside PX4
        # automatically falls back to another height source.
        self.range_timeout = rospy.get_param(param_ns + 'range_timeout', 1.0)
        self.last_range_time = rospy.Time(0)

        # Effective World Boundaries incorporating safety margin
        self.eff_xw_min = self.world_x_min + self.boundary_margin
        self.eff_xw_max = self.world_x_max - self.boundary_margin
        self.eff_yw_min = self.world_y_min + self.boundary_margin
        self.eff_yw_max = self.world_y_max - self.boundary_margin
        self.eff_zw_min = self.world_z_min + self.boundary_margin_z
        self.eff_zw_max = self.world_z_max - self.boundary_margin_z

        # Camera-frame bounds are derived at runtime via world_to_camera()
        # No separate camera-frame config needed — world bounds are the single source of truth

        rospy.loginfo(
            f"[FlightEnvelopeGuard] Production Envelope Initialized (World Frame Authoritative):\n"
            f"  World X: [{self.eff_xw_min:.2f}, {self.eff_xw_max:.2f}] m\n"
            f"  World Y: [{self.eff_yw_min:.2f}, {self.eff_yw_max:.2f}] m\n"
            f"  World Z: [{self.eff_zw_min:.2f}, {self.eff_zw_max:.2f}] m\n"
            f"  Margin XY: {self.boundary_margin:.2f} m | Margin Z: {self.boundary_margin_z:.2f} m | Rate: {self.publish_rate:.1f} Hz"
        )

        # State tracking
        self.current_state = None
        self.current_pose = None
        self.last_valid_command = None
        self.last_valid_pos_camera = None  # (x_c, y_c, z_c)
        self.last_valid_pos_world = None   # (x_w, y_w, z_w)
        self.last_valid_time = rospy.Time(0)

        # Command lease. /planning/pos_cmd has two publishers: FUEL's traj_server and the mission
        # tree. Once the tree (active mode) announces the owner on /mission/cmd_owner, only the
        # owner's commands are forwarded. Until then (old EDM, tree in shadow) every publisher is
        # accepted as before. On 2026-10-16 a dead exploration_node left traj_server streaming its
        # last hover point at 100 Hz, which out-voted the tree's 20 Hz return commands.
        self.cmd_owner = None             # 'mission' | 'planner' | None (no lease announced)
        self.owner_nodes = {
            'mission': rospy.get_param('~mission_node', '/mission_bt'),
            'planner': rospy.get_param('~planner_node', '/traj_server'),
        }
        self.not_owner_count = 0

        # Mission landing (latched /mission/landing, from the tree's safety branch). PX4 1.14's
        # AUTO.LAND lands at the global position, which this GPS-free stack never has, so it flies
        # back to the takeoff pad (ULogs 20261018_142616/150819/150011: 1.5-3.6 m/s, through walls).
        # Safety landings away from the pad therefore descend in OFFBOARD, commanded by the tree.
        # While the flag is set, and only for the mission's own commands, the Z floor drops to
        # land_zw_min so the vehicle can reach the ground. Every X/Y limit and check is unchanged.
        self.landing = False
        self.land_zw_min = rospy.get_param(param_ns + 'land_zw_min', -0.5)
        # Landing safety (2026-11-09). While landing the guard never commands a Z above the
        # current pose (no climb back to default_altitude when the rangefinder or vision drops
        # out near the floor), a descent at the current X/Y passes even close to a wall, and
        # stale range does not block a descent. landing_xy_tol: how far from the current X/Y a
        # command may be and still count as "descend in place".
        self.landing_xy_tol = rospy.get_param(param_ns + 'landing_xy_tol', 0.35)
        self.landing_z_tol = rospy.get_param(param_ns + 'landing_z_tol', 0.05)
        # Landing with vision lost for this long beyond vision_timeout: stop streaming so PX4's
        # offboard-loss failsafe (COM_OBL_RC_ACT Land) takes over.
        self.landing_vision_stop_s = rospy.get_param(param_ns + 'landing_vision_stop_s', 1.0)
        # Command-loss watchdog: once the guard has seen valid commands and the vehicle is armed
        # in OFFBOARD, stop publishing setpoints when none has arrived for this long (mission
        # node or traj_server died) so PX4 sees offboard loss and lands. <= 0 disables.
        self.cmd_loss_stream_stop_s = rospy.get_param(param_ns + 'cmd_loss_stream_stop_s', 3.0)
        self.stream_stopped = False
        self.last_cmd_rx_time = rospy.Time(0)   # last command from the lease owner (any verdict)
        self.offboard_since = rospy.Time(0)

        # Mission-node watchdog (fault test M, 2026-11-12). The mission tree (active mode) publishes
        # /mission/bt_heartbeat at 5 Hz. FUEL keeps streaming commands when the tree is killed, so
        # command-loss never fires and the vehicle flew on for minutes. Armed only after the first
        # heartbeat (setups without the tree are unaffected). When it then goes silent for
        # mission_heartbeat_timeout_s while airborne in OFFBOARD: latch MISSION_LOST, drop planner
        # commands, hold the pose for mission_lost_hold_s, then stop streaming so PX4's
        # offboard-loss failsafe lands (same path as the command-loss watchdog). Never un-latches
        # until disarm: a restarted tree must not take over mid-air. <= 0 disables.
        self.mission_hb_timeout = rospy.get_param(param_ns + 'mission_heartbeat_timeout_s', 1.0)
        self.mission_lost_hold_s = rospy.get_param(param_ns + 'mission_lost_hold_s', 1.5)
        self.mission_lost_min_alt_m = 0.5        # airborne: camera_init z (above spawn) over this
        self.last_mission_hb = rospy.Time(0)
        self.mission_lost = False
        self.mission_lost_since = rospy.Time(0)
        self.mission_lost_hold = None            # (x, y, z, yaw) camera_init, captured at the trip

        # An accepted command is published by fuel_cb with velocity feed-forward; timer_cb skips
        # its position-only re-send while the last one is younger than this (P1).
        self.ff_fresh_s = rospy.get_param(param_ns + 'ff_fresh_s', 0.15)

        # Diagnostics counters
        self.accepted_count = 0
        self.rejected_count = 0

        # Full-fidelity per-command diagnostic log (unthrottled, unlike the loginfo/logwarn
        # above which drop most messages). This is what lets us reconstruct exactly which
        # FUEL waypoint (raw camera_init position/velocity) triggered a given boundary event,
        # instead of inferring it from throttled console output after the fact.
        log_dir = os.path.expanduser(
            rospy.get_param(param_ns + 'diag_log_dir', '/home/developer/NIDAR/logs'))
        os.makedirs(log_dir, exist_ok=True)
        log_path = os.path.join(log_dir, 'flight_envelope_guard_%d.csv' % int(time.time()))
        self.diag_file = open(log_path, 'w', newline='')
        self.diag_writer = csv.writer(self.diag_file)
        self.diag_writer.writerow([
            'ros_time', 'decision', 'code',
            'fuel_xc', 'fuel_yc', 'fuel_zc', 'fuel_vxc', 'fuel_vyc', 'fuel_vzc',
            'world_xw', 'world_yw', 'world_zw',
            'sent_xc', 'sent_yc', 'sent_zc', 'sent_vxc', 'sent_vyc', 'sent_vzc',
            'pose_world_xw', 'pose_world_yw', 'pose_world_zw',
            'sent_axc', 'sent_ayc', 'sent_azc',
            'clr_dmin', 'clr_nx', 'clr_ny', 'clr_scan_age_s', 'clr_npts',
            'clr_brake_ax', 'clr_brake_ay', 'clr_vn',
            'fuel_yaw', 'sent_yaw', 'gap_hold', 'clr_brake_urgent', 'clr_pos_off_m',
            'clr_rear_mem_n', 'clr_rear_cap',
        ])
        rospy.loginfo(f"[FlightEnvelopeGuard] Diagnostic log: {log_path}")

        # ROS Subscribers
        self.sub_state = rospy.Subscriber('/mavros/state', State, self.state_cb, queue_size=1)
        self.sub_pose = rospy.Subscriber('/mavros/local_position/pose', PoseStamped, self.pose_cb, queue_size=1)
        self.sub_vision = rospy.Subscriber('/Fast_LIO/odometry', Odometry, self.vision_cb, queue_size=1)
        # Vehicle velocity for the clearance braking. mavros publishes velocity_local in the same
        # frame as local_position/pose (one ENU conversion of the EKF2 state), which this stack
        # keeps aligned with camera_init (see _current_pose_world); so it is used as camera_init
        # axes, exactly like the pose. Finite difference of the pose is the fallback.
        self.sub_vel = rospy.Subscriber('/mavros/local_position/velocity_local', TwistStamped,
                                        self.velocity_cb, queue_size=1)
        self.sub_range = rospy.Subscriber('/tfmini/range', Range, self.range_cb, queue_size=1)
        self.sub_fuel = rospy.Subscriber('/planning/pos_cmd', PositionCommand, self.fuel_cb, queue_size=10)
        self.sub_owner = rospy.Subscriber('/mission/cmd_owner', String, self.owner_cb, queue_size=1)
        self.sub_landing = rospy.Subscriber('/mission/landing', Bool, self.landing_cb, queue_size=1)
        self.sub_heartbeat = rospy.Subscriber('/mission/bt_heartbeat', Bool, self.heartbeat_cb,
                                              queue_size=1)
        if self.clearance_enable:
            self.sub_cloud = rospy.Subscriber(self.clearance_cloud_topic, PointCloud2,
                                              self.cloud_cb, queue_size=1, buff_size=2 ** 24)

        # ROS Publishers
        self.pub_target = rospy.Publisher('/mavros/setpoint_raw/local', PositionTarget, queue_size=10)
        self.pub_status = rospy.Publisher('/flight_envelope_guard/status', String, queue_size=10)
        # 2026-11-18 GCS wall-closeness feed: small JSON String at 5 Hz, read-only view of the
        # clearance state (never feeds back into any command). Separate timer, own try/except.
        self.pub_clearance = rospy.Publisher('/nidar/guard/clearance', String, queue_size=1)
        self.clearance_pub_rate = float(rospy.get_param(param_ns + 'clearance_pub_rate', 5.0))
        if self.clearance_pub_rate > 0.0:
            self.clearance_pub_timer = rospy.Timer(
                rospy.Duration(1.0 / self.clearance_pub_rate), self._clearance_pub_cb)

        # 20 Hz streaming timer for continuous PX4 OFFBOARD lock
        timer_period = 1.0 / self.publish_rate if self.publish_rate > 0 else 0.05
        self.timer = rospy.Timer(rospy.Duration(timer_period), self.timer_cb)

        rospy.on_shutdown(self.diag_file.close)

    # 2026-11-17 smooth B parameter defaults: every one of these values reproduces the 12 Nov
    # behaviour (legacy brake law, on/off accel cut, unfiltered cap, no position blend, no FF
    # rate limit). __init__ overrides them from the yaml.
    clearance_brake_v_dead = 0.05        # m/s dead band on the measured speed toward a wall
    clearance_brake_dead_s_m = 0.0       # m before hard_m over which the dead band shrinks to 0
    clearance_brake_a_on = 0.0           # m/s^2 stopping decel at which the ramped brake starts
    clearance_brake_a_full = 0.0         # m/s^2 full brake (= stopping decel); 0 = legacy law
    clearance_brake_t_lag_s = 0.0        # s latency allowance in the stopping distance
    clearance_brake_tau_s = 0.0          # s low-pass on the brake vector; 0 = off
    clearance_brake_jerk_on = 0.0        # m/s^3 brake onset rate; 0 = off
    clearance_brake_jerk_off = 0.0       # m/s^3 brake release rate; 0 = off
    clearance_brake_urgent_ttc_s = 0.35  # s; a wall closer than this in time bypasses the filter
    clearance_brake_ahead_cos0 = 0.0     # direction weight 0 at cos(angle) <= cos0 ...
    clearance_brake_ahead_cos1 = 0.0     # ... and 1 at >= cos1; cos1 <= cos0 = off
    clearance_accel_ramp = False         # accel FF toward a wall: fade between slow and hard
    clearance_cap_rise_mps = 0.0         # m/s max rise of the filtered wall distance; 0 = no filter
    clearance_cap_alpha_up = 0.3         # fraction of a distance increase taken per scan
    clearance_cap_hyst_m = 0.0           # m beyond slow_m an engaged sector stays engaged
    clearance_pos_lead_s = 0.1           # s; toward-wall position offset = capped speed * this
    clearance_pos_blend_tau_s = 0.0      # s blend of the sent position; 0 = off
    clearance_ff_vel_rate = 0.0          # m/s^2 max change of the velocity FF (not into walls)
    clearance_ff_jerk = 0.0              # m/s^3 max change of the accel FF (not into walls)
    _SMOOTH_B_PARAMS = (
        'clearance_brake_v_dead', 'clearance_brake_dead_s_m', 'clearance_brake_a_on',
        'clearance_brake_a_full', 'clearance_brake_t_lag_s', 'clearance_brake_tau_s',
        'clearance_brake_jerk_on', 'clearance_brake_jerk_off', 'clearance_brake_urgent_ttc_s',
        'clearance_brake_ahead_cos0', 'clearance_brake_ahead_cos1', 'clearance_accel_ramp',
        'clearance_cap_rise_mps', 'clearance_cap_alpha_up', 'clearance_cap_hyst_m',
        'clearance_pos_lead_s', 'clearance_pos_blend_tau_s', 'clearance_ff_vel_rate',
        'clearance_ff_jerk')
    # 2026-11-18 rear: rear blind spot (Mid-360 pitched 20 deg nose-down: behind the vehicle the
    # lowest ray is ~+13 deg, so a wall 0.45-0.85 m behind leaves no point in the z band). The
    # defaults are neutral (= 17 Nov behaviour); the yaml turns the layers on. See clearance.py.
    clearance_rear_cone_deg = 110.0      # |bearing| from the nose at which "rear" starts
    clearance_rear_z_max_m = 0.15        # band top in the rear cone; <= z_max = off
    clearance_rear_mem_s = 0.0           # s world-frame rear memory retention; 0 = off
    clearance_rear_mem_voxel_m = 0.05    # m memory cell
    clearance_rear_mem_radius_m = 2.0    # m kept around the vehicle
    clearance_rear_mem_max = 4000        # cells, newest kept
    clearance_rear_mem_clear_m = 0.10    # m a live return must lie beyond a cell to clear it
    clearance_rear_cap_mps = 0.0         # m/s backward speed cap into a blind sector; 0 = off
    clearance_rear_cap_deg = 110.0       # command direction this far off the heading = backward
    _REAR_PARAMS = (
        'clearance_rear_cone_deg', 'clearance_rear_z_max_m', 'clearance_rear_mem_s',
        'clearance_rear_mem_voxel_m', 'clearance_rear_mem_radius_m', 'clearance_rear_mem_max',
        'clearance_rear_mem_clear_m', 'clearance_rear_cap_mps', 'clearance_rear_cap_deg')
    # 2026-11-20 WS-2 (PLANNING_DOCS/autonomy_fix_plan_2026-11-20.md, WS-2). The master flag's
    # class default is off (= the 18 Nov behaviour, which the older unit tests exercise); the
    # shipped yaml (nidar/guard/clearance in mission_config.yaml) turns it on. With the flag on,
    # each item can still be switched off on its own (0 / false). hard_m / slow_m unchanged.
    clearance_ws2_enable = False         # master flag; false = behaviour before WS-2
    clearance_wall_fit_m = 0.25          # m: wall-normal sectors (line fit radius, clr.wall_normal_sectors); 0 = off
    clearance_cap_knee_m = 0.05          # m: quadratic knee of the speed cap at hard_m (C1); 0 = off
    clearance_cap_blend_m = 0.20         # m: below slow_m the cap rises smoothly to no limit; 0 = old on/off
    clearance_cap_soft_mps = 0.05        # m/s: soft-min half-width of the cap; 0 = plain min
    clearance_push_normal = True         # PUSH / CLAMP change only wall-normal components
    clearance_pos_protect = True         # position smoothing never moves toward walls < slow_m / unseen bins
    clearance_pos_rate_mps = 1.0         # m/s: max rate of the smoothed position offset (non-protective); 0 = off
    clearance_unseen_min_pts = 3         # points per 30 deg bin below which the bin counts as unseen
    clearance_brake_in_stop_s = 0.2      # s: inside hard_m the brake removes a creep within ~this; 0 = off
    clearance_fit_margin_m = 0.0         # m added to hard_m for the velocity cap on line-fitted walls; 0 = off (follow-up 2)
    _WS2_PARAMS = (
        'clearance_ws2_enable', 'clearance_wall_fit_m', 'clearance_cap_knee_m',
        'clearance_cap_blend_m', 'clearance_cap_soft_mps', 'clearance_push_normal',
        'clearance_pos_protect', 'clearance_pos_rate_mps', 'clearance_unseen_min_pts',
        'clearance_brake_in_stop_s', 'clearance_fit_margin_m')
    # 2026-11-21 jerk fix (/home/developer/nidar_analysis/fix_2026-11-21/jerk/NOTES.md): floor
    # of the brake's stopping distance at v_n * t_min (clr.brake_accel_smooth t_min), so the
    # brake cannot ask more than v_n / (2 t_min) of a slow creep at the hard line. 0 = off.
    clearance_brake_t_min_s = 0.0
    # 2026-12-04 squeeze fix (nidar_analysis/guard_squeeze_20261204): the brake never accelerates
    # toward another wall closer than this (clr.squeeze_limit); 0 = off (the brake unchanged).
    clearance_brake_squeeze_m = 0.0
    clearance_brake_squeeze_verr_mps = 0.15   # m/s measured-velocity error budget (clr.squeeze_limit)
    clearance_brake_squeeze_t_s = 0.25        # s within which a measured motion may be cancelled
    _JERK_PARAMS = ('clearance_brake_t_min_s', 'clearance_brake_squeeze_m',
                    'clearance_brake_squeeze_verr_mps', 'clearance_brake_squeeze_t_s')
    # 2026-11-22 stop fix (/home/developer/nidar_analysis/p1_2026-11-22/guardfix/).
    # (1) clearance_pos_stop: for EVERY wall sector within slow_m, the toward-wall part of the
    # sent position's displacement from the vehicle is limited to
    # d - hard_m - (v t_lat + v^2 / (2 a_stop)), v = max(measured, feed-forward) speed toward that
    # wall (clr.cap_displacement_stop). The older cap_displacement_sectors only acts when FUEL's
    # feed-forward toward the wall exceeds the speed cap, so a FUEL hover point ahead with zero
    # velocity was limited by the clamp alone, which puts the setpoint ON hard_m.
    # (2) clearance_push_vel: on a PUSH, the velocity feed-forward gets an outward component of at
    # least min(push_vel_max, gain (r_push - d) + push_vel_damp x measured toward speed) along the
    # normal of every wall inside r_push (clr.push_velocity) instead of FUEL's zero velocity, so
    # PX4's velocity loop brakes the inward motion instead of a soft position-only correction.
    # Both need clearance_ws2_enable (wall-normal sectors). Class defaults off (= behaviour
    # before); the shipped yaml turns both on. hard_m / slow_m unchanged; no extra margin
    # (clearance_pos_stop_margin_m 0).
    clearance_pos_stop = False           # (1) on/off
    clearance_pos_stop_acc = 0.5         # m/s^2: decel assumed for the stopping distance
    clearance_pos_stop_lat_s = 0.3       # s: latency term of the stopping distance (EKF, PX4, scan)
    clearance_pos_stop_margin_m = 0.0    # m: extra distance beyond hard_m (needs user approval)
    clearance_push_vel = False           # (2) on/off
    clearance_push_vel_damp = 0.5        # x measured toward speed added to the outward speed
    clearance_push_vel_max = 0.3         # m/s: max outward feed-forward on a PUSH
    _STOP_PARAMS = ('clearance_pos_stop', 'clearance_pos_stop_acc', 'clearance_pos_stop_lat_s',
                    'clearance_pos_stop_margin_m', 'clearance_push_vel', 'clearance_push_vel_damp',
                    'clearance_push_vel_max')
    # 2026-11-25 centre (/home/developer/nidar_analysis/airmouse_center/README.md). The scan
    # (/cloud_registered_body) is in FAST-LIO's body frame: origin at the odometry body (Mid-360
    # IMU), axes those of base_link (imu_to_body_R undoes the mount pitch). So the clearance
    # distances were measured from the IMU, not from the vehicle centre; with the AirMouse's
    # LiDAR 0.08 m ahead of base_link the rear gap at hard_m was 0.08 m smaller (front larger).
    # With this flag a body-frame point p is used as p + (bx, by) (body_offset_in_base, the IMU in
    # base_link), i.e. relative to base_link, by every clearance layer after the crop and the two
    # point memories (which stay in the IMU frame: sensor coverage and ray clearing are about the
    # sensor). Setpoints, velocities and accelerations are displacements / rates, unchanged by the
    # shift, and leave in the same frames as before. Class default False = byte-identical.
    clearance_center_on_base = False
    _CENTER_PARAMS = ('clearance_center_on_base',)
    # 2026-11-27 strike fix F1 (/home/developer/nidar_analysis/strike_rca/report.md,
    # /home/developer/nidar_analysis/strike_fix/README.md). The world-boundary feed-forward clamp
    # (no velocity / accel toward a boundary within 0.3 m of eff_*) zeroed the clearance guard's
    # own outward push and brake in maze15's outermost corridors, where the corridor centre lies
    # inside that 0.3 m band. Now FUEL's feed-forward is clamped BEFORE the clearance filter, and
    # after it the clamp lets through, on a side, the push / brake toward that side when the scan
    # shows nothing within hard_m + release_m toward it (_boundary_yield_sides). The position fence
    # (eff_*) is unchanged and re-applied last. False = the behaviour before (clamp after only).
    clearance_boundary_yield = True
    _BOUNDARY_YIELD_PARAMS = ('clearance_boundary_yield',)
    BOUNDARY_YIELD_COS = 0.5             # cone half-angle 60 deg for "an obstacle toward that side"
    # 2026-11-28 strike fix F3 (run 20261128_191917, user-approved). All 5 maze strikes: the
    # guard saw the wall and pushed, but the push damping and the brake used PX4's EKF velocity,
    # which drifted 0.1-0.34 m/s AWAY from the wall (optical flow); PX4 tracked that biased
    # velocity to the pushed setpoint, so the vehicle kept closing while the scanned distance
    # fell below hard_m (run 20261128_191917: 0.374 -> 0.136 m in ~2.5 s, brake zero, EKF vy 0.30
    # vs true -0.08). Now, per wall the guard pushes off (inside r_push), the inward speed of
    # push and brake is max(EKF speed toward it, scanned closing rate) (least squares over
    # clearance_scan_window_s of scans, per wall track keyed by its world normal;
    # clr.ClosureTracker), and while that wall's scanned distance is < hard_m and not growing
    # (rate >= -clearance_scan_close_mps) an outward escalation grows at clearance_scan_esc_rate
    # (m/s^2) on top of the push, total <= clearance_push_vel_max_scan; it is held while the
    # distance grows inside hard_m, decays at clearance_scan_esc_decay at d >= hard_m or on an
    # untrusted track, and is dropped with a lost track, a stale scan or landing. Needs
    # clearance_push_vel (WS-2). hard_m / slow_m and the fence unchanged. False = commands
    # identical to before.
    clearance_scan_closure = True        # on/off
    clearance_scan_window_s = 0.5        # s: closing-rate window (~5 scans at 10 Hz)
    clearance_scan_close_mps = 0.01      # m/s: rate dead band (closing / growing distance)
    clearance_scan_esc_rate = 0.3        # m/s^2: escalation growth inside hard_m, d not growing
    clearance_scan_esc_decay = 0.6       # m/s^2: escalation decay at d >= hard_m
    clearance_push_vel_max_scan = 0.6    # m/s: cap of push + escalation (> clearance_push_vel_max)
    _SCAN_CLOSURE_PARAMS = ('clearance_scan_closure', 'clearance_scan_window_s',
                            'clearance_scan_close_mps', 'clearance_scan_esc_rate',
                            'clearance_scan_esc_decay', 'clearance_push_vel_max_scan')

    def _init_clearance_runtime(self):
        """Runtime state of the wall-contact fixes (also called by the unit tests)."""
        self.pose_vel_c = None          # (vx, vy) camera_init, low-passed d/dt of the local pose (fallback)
        self.pose_vel_time = rospy.Time(0)
        self._pose_prev = None          # (t_s, x, y)
        self.clearance_memory = []      # (stamp_s, cropped pts body frame, (x, y, yaw)), oldest first
        self.vel_msg_c = None           # (vx, vy) camera_init from /mavros/local_position/velocity_local
        self.vel_msg_time = rospy.Time(0)
        self.clr_latched = False        # PUSH hysteresis (FUEL/accepted-command path)
        self.clr_hold_latched = False   # PUSH hysteresis of the hold paths (separate state)
        self._clr_brake_ctx = None      # (c, s, sectors, vm_b) of the last accepted-path filter call
        self._clr_brake_margins = None  # 2026-11-20 WS-2: fit margins aligned with the brake ctx
        self.clr_near_wall = False      # d_min < slow_m on the last filter call (yaw-rate cap)
        self.clr_brake_w = (0.0, 0.0)   # braking accel (world), added after the FF cap
        self.clr_diag_brake = None      # (brake_ax_c, brake_ay_c, max toward speed) of the last call
        # 2026-11-17 smooth B runtime state
        self.clearance_sectors_cap = []   # filtered sectors for the velocity cap (per scan)
        self.clearance_sectors_brake = []  # 2026-11-20 WS-2: brake/cap list (fit margin applied)
        self.clearance_brake_margins = None  # per-entry margins of clearance_sectors_brake
        self._cap_prev = None             # (stamp_s, (x, y, yaw), filtered sectors) of the last scan
        self._clr_pos_ctx = None          # (c, s, cap sectors, vel_b, r_slow_cap) of the last filter call
        self.clr_pos_off = None           # world (dx, dy): sent position - FUEL position (blend state)
        self.clr_pos_time = None
        self.clr_brake_sm = clr.VectorSmoother()
        self.clr_brake_time = None
        self.clr_brake_urgent = False
        self.ff_vel_sm = clr.VectorSmoother()
        self.ff_acc_sm = clr.VectorSmoother()
        self.ff_time = None
        # 2026-11-18 rear runtime state
        self.clearance_live_pts = np.zeros((0, 2))   # live crop of the last scan (before memories)
        self.clr_rear_mem = clr.RearMemory()
        self._rear_mem_last = None        # (stamp_s, (x, y, yaw)) of the last memory update
        self.clr_rear_mem_n = 0           # remembered points merged into the last scan (diag)
        self.clr_rear_cap = False         # backward cap applied on the last filter call (diag)
        self.clr_code_last = None         # raw clearance code of the last accepted command (GCS feed)
        self.clr_code_time = None         # rospy.Time of that command
        # 2026-11-28 F3 runtime state
        self.clr_closure = clr.ClosureTracker()   # per-wall scanned distance history + escalation
        self._clr_f3_time = None          # time of the last escalation integration (FUEL path)
        self._clr_in_hold = False         # True during a hold-path filter call (no F3 there)
        self.clr_f3_diag = (None, 0.0)    # (max trusted closing rate, max escalation) last call

    @staticmethod
    def _sector_mins(pts, n=12):
        """Min range per sector, n sectors of 360/n deg, sector 0 centred on the nose, index
        increasing counter-clockwise (towards the left, +y body). inf where a sector is empty."""
        out = np.full(n, np.inf)
        if pts is None or pts.shape[0] == 0:
            return out
        d = np.hypot(pts[:, 0], pts[:, 1])
        k = np.floor(((np.arctan2(pts[:, 1], pts[:, 0]) + math.pi / n) % (2 * math.pi))
                     / (2 * math.pi) * n).astype(int) % n
        np.minimum.at(out, k, d)
        return out

    def clearance_snapshot(self):
        """Dict for /nidar/guard/clearance (JSON). Read-only view of the clearance state:
        d (nearest wall m or None), bear (deg, body frame, 0 = nose, +90 = left, None),
        age (scan age s or None), active (clearance enabled and scan fresh), state, hard/slow,
        cap/push/clamp/urgent/rear_cap flags, brake (m/s^2 magnitude), rear_n (remembered points
        merged into the scan), sec (12 min ranges, sector 0 at the nose, +30 deg each, None =
        nothing seen), mem (12 flags: that sector's minimum comes from the rear memory)."""
        now = rospy.Time.now()
        t = getattr(self, 'clearance_scan_time', None)
        age = None if t is None or t.to_sec() == 0.0 else round((now - t).to_sec(), 3)
        d, nrm = getattr(self, 'clearance_near', (float('inf'), None))
        finite = d is not None and math.isfinite(d)
        bear = None
        if finite and nrm is not None:
            bear = round(math.degrees(math.atan2(-nrm[1], -nrm[0])), 1)   # n_away -> to the wall
        enable = bool(getattr(self, 'clearance_enable', True))
        state = getattr(self, 'clearance_state', 'OK')
        active = bool(enable and self._clr_scan_fresh(age) and state == 'OK')
        sec, mem = [None] * 12, [0] * 12
        if active:
            comb = self._sector_mins(self.clearance_pts)
            live = self._sector_mins(getattr(self, 'clearance_live_pts', None))
            sec = [round(float(v), 2) if math.isfinite(v) else None for v in comb]
            mem = [int(math.isfinite(c) and c < l - 1e-3) for c, l in zip(comb, live)]
        code, ct = getattr(self, 'clr_code_last', None), getattr(self, 'clr_code_time', None)
        code_fresh = code is not None and ct is not None and (now - ct).to_sec() < 0.5
        bw = getattr(self, 'clr_brake_w', (0.0, 0.0))
        return {
            'd': round(d, 3) if finite else None, 'bear': bear, 'age': age,
            'active': active, 'enabled': enable, 'state': state,
            'hard': float(self.clearance_hard_m), 'slow': float(self.clearance_slow_m),
            'cap': bool(active and (self.clearance_sectors or getattr(self, 'clr_near_wall', False))),
            'push': bool(getattr(self, 'clr_latched', False) or getattr(self, 'clr_hold_latched', False)
                         or (code_fresh and code == 'CLEARANCE_PUSH')),
            'clamp': bool(code_fresh and code == 'CLEARANCE_CLAMP'),
            'urgent': bool(getattr(self, 'clr_brake_urgent', False)),
            'brake': round(math.hypot(bw[0], bw[1]), 3),
            'rear_n': int(getattr(self, 'clr_rear_mem_n', 0)),
            'rear_cap': bool(getattr(self, 'clr_rear_cap', False)),
            'sec': sec, 'mem': mem,
        }

    def _clearance_pub_cb(self, _event):
        try:
            self.pub_clearance.publish(String(data=json.dumps(self.clearance_snapshot(),
                                                              separators=(',', ':'))))
        except Exception as exc:   # never let a display feed disturb the guard
            rospy.logwarn_throttle(30.0, f"[FlightEnvelopeGuard] clearance feed: {exc}")

    _DIAG_BASE_COLS = 24     # columns before the clr_* ones; short REJECT rows are padded to it

    def _clr_diag_fields(self):
        """[clr_dmin, clr_nx, clr_ny, clr_scan_age_s, clr_npts, clr_brake_ax, clr_brake_ay,
        clr_vn]; all blank with no scan. The brake (camera_init axes, like sent_a*c) and the
        max speed toward a wall (clr_vn) are those of the last clearance filter call."""
        t = getattr(self, 'clearance_scan_time', None)
        if t is None or t.to_sec() == 0.0:
            return [''] * 8
        age = round((rospy.Time.now() - t).to_sec(), 3)
        d, n = self.clearance_near
        npts = int(self.clearance_pts.shape[0])
        b = getattr(self, 'clr_diag_brake', None)
        tail = [round(b[0], 3), round(b[1], 3), round(b[2], 3)] if b is not None else ['', '', '']
        if n is None or not math.isfinite(d):
            return ['', '', '', age, npts] + tail
        return [round(d, 4), round(n[0], 4), round(n[1], 4), age, npts] + tail

    def _diag_row(self, row, fuel_yaw='', sent_yaw='', gap_hold=0):
        """Base columns (padded), clr_* fields, then (2026-11-17 smooth B) fuel_yaw, sent_yaw,
        gap_hold (1 = timer_cb hold publish), clr_brake_urgent, clr_pos_off_m, and (2026-11-18
        rear) clr_rear_mem_n, clr_rear_cap."""
        row = list(row) + [''] * (self._DIAG_BASE_COLS - len(row))
        off = getattr(self, 'clr_pos_off', None)
        tail = [round(fuel_yaw, 4) if fuel_yaw != '' else '',
                round(sent_yaw, 4) if sent_yaw != '' else '',
                int(gap_hold),
                int(bool(getattr(self, 'clr_brake_urgent', False))),
                round(math.hypot(*off), 4) if off is not None else '',
                int(getattr(self, 'clr_rear_mem_n', 0)),           # 2026-11-18 rear
                int(bool(getattr(self, 'clr_rear_cap', False)))]
        self.diag_writer.writerow(row + self._clr_diag_fields() + tail)

    def camera_to_world(self, xc, yc, zc):
        """Rigid transformation from camera_init to Gazebo world frame.

        camera_init is planted by FAST-LIO at the spawn pose, with the vehicle facing
        world +Y (spawn yaw = pi/2), so camera_init +x points along world +y and
        camera_init +y points along world -x. The offsets are the spawn position, which
        is a parameter rather than a literal -- see spawn_world_* in __init__.
        """
        xw = self.spawn_world_x - yc
        yw = self.spawn_world_y + xc
        zw = self.spawn_world_z + zc
        return xw, yw, zw

    def world_to_camera(self, xw, yw, zw):
        """Inverse rigid transformation from Gazebo world to camera_init frame."""
        xc = yw - self.spawn_world_y
        yc = self.spawn_world_x - xw
        zc = zw - self.spawn_world_z
        return xc, yc, zc

    def _slew_limit_yaw(self, raw_yaw):
        """Rate-limit the commanded yaw so a single upstream command can never hand PX4 a
        discontinuous jump. Steps toward raw_yaw by at most max_yaw_rate * dt per call, taking
        the shorter angular direction. First call passes through unmodified (nothing to slew
        from yet)."""
        now = rospy.Time.now()
        if self.commanded_yaw is None:
            out_yaw = raw_yaw
        else:
            dt = max(1e-3, (now - self.commanded_yaw_time).to_sec())
            delta = raw_yaw - self.commanded_yaw
            while delta > math.pi:
                delta -= 2 * math.pi
            while delta < -math.pi:
                delta += 2 * math.pi
            rate = self.max_yaw_rate
            if getattr(self, 'clr_near_wall', False) and self.clearance_yaw_rate_max > 0.0:
                rate = min(rate, self.clearance_yaw_rate_max)   # turning near a wall swings the props
            max_step = rate * dt
            if abs(delta) > max_step:
                out_yaw = self.commanded_yaw + math.copysign(max_step, delta)
            else:
                out_yaw = raw_yaw
        self.commanded_yaw = out_yaw
        self.commanded_yaw_time = now
        return out_yaw

    def state_cb(self, msg):
        was_offboard = self.current_state is not None and self.current_state.mode == 'OFFBOARD'
        self.current_state = msg
        if msg.mode == 'OFFBOARD' and not was_offboard:
            self.offboard_since = rospy.Time.now()

    def pose_cb(self, msg):
        self.current_pose = msg
        # Fallback velocity (used only while /mavros/local_position/velocity_local is silent):
        # finite difference of this pose, low-passed with tau 0.1 s. camera_init axes.
        t = msg.header.stamp.to_sec() if msg.header.stamp.to_sec() > 0.0 else rospy.Time.now().to_sec()
        x, y = msg.pose.position.x, msg.pose.position.y
        prev = self._pose_prev
        if prev is None or t - prev[0] > 0.5 or t < prev[0]:
            self._pose_prev = (t, x, y)          # gap / clock jump: restart, keep the last estimate
            return
        dt = t - prev[0]
        if dt < 0.01:
            return                               # too close for a usable difference: skip the sample
        self._pose_prev = (t, x, y)
        vx, vy = (x - prev[1]) / dt, (y - prev[2]) / dt
        if self.pose_vel_c is not None:
            a = dt / (0.1 + dt)
            vx = self.pose_vel_c[0] + a * (vx - self.pose_vel_c[0])
            vy = self.pose_vel_c[1] + a * (vy - self.pose_vel_c[1])
        self.pose_vel_c = (vx, vy)
        self.pose_vel_time = rospy.Time.now()

    def velocity_cb(self, msg):
        v = msg.twist.linear
        if math.isfinite(v.x) and math.isfinite(v.y):
            self.vel_msg_c = (v.x, v.y)
            self.vel_msg_time = rospy.Time.now()

    def _measured_velocity_c(self):
        """Measured (vx, vy) in camera_init axes: velocity_local if fresh, else the pose
        difference, else None."""
        now = rospy.Time.now()
        if self.vel_msg_c is not None and (now - self.vel_msg_time).to_sec() < 0.3:
            return self.vel_msg_c
        if self.pose_vel_c is not None and (now - self.pose_vel_time).to_sec() < 0.3:
            return self.pose_vel_c
        return None

    def vision_cb(self, msg):
        self.last_vision_time = rospy.Time.now()

    def range_cb(self, msg):
        self.last_range_time = rospy.Time.now()

    def cloud_cb(self, msg):
        """Cache the cropped body-frame scan (done once per scan, not per command)."""
        # Crop is in the LiDAR body frame (/cloud_registered_body: x fwd, y left, z up, rolls and
        # pitches with the vehicle). Height above the takeoff point = camera_init pose z.
        h = self.current_pose.pose.position.z if self.current_pose is not None else None
        self.clearance_z_min_used = clr.effective_z_min(
            self.clearance_z_min_m, h, self.clearance_low_alt_m)
        # 2026-11-18 rear: in the rear cone the band top is clearance_rear_z_max_m (crop_scan_rear;
        # equal to crop_scan while that is <= z_max).
        live = clr.crop_scan_rear(cloud_to_xyz(msg), math.radians(self.clearance_rear_cone_deg),
                                  self.clearance_rear_z_max_m,
                                  body_half_m=self.clearance_body_half_m,
                                  z_min_m=self.clearance_z_min_used,
                                  z_max_m=self.clearance_z_max_m,
                                  r_min_m=self.clearance_r_min_m)
        stamp = msg.header.stamp
        self.clearance_scan_time = stamp if stamp.to_sec() > 0.0 else rospy.Time.now()
        self._process_scan(live)

    def _process_scan(self, live):
        """Per-scan work after the crop: 1 s scan memory, 2026-11-18 rear memory, nearest point,
        sectors. live: (M,2) cropped body-frame points of this scan (stamp already set)."""
        self.clearance_live_pts = live
        self.clearance_pts = live
        self._remember_and_merge_scan()
        self._rear_memory_merge()
        # 2026-11-25 centre: from here on the points are relative to base_link (flag on). The
        # memories above stored / merged IMU-frame points; new arrays, nothing stored is shifted.
        off = self._clr_center_xy()
        if off is not None:
            sh = np.array(off, dtype=np.float64)
            self.clearance_live_pts = np.asarray(live, dtype=np.float64).reshape(-1, 2) + sh
            self.clearance_pts = np.asarray(self.clearance_pts, dtype=np.float64).reshape(-1, 2) + sh
        self.clearance_near = clr.nearest_obstacle(self.clearance_pts)
        self._update_sectors()

    def _clr_center_xy(self):
        """2026-11-25 centre: (bx, by) added to body-frame scan points so the clearance layers
        measure from base_link (body_offset_in_base: the odometry body in base_link, same axes,
        so p_base = p_body + b). None when clearance_center_on_base is off or the offset is 0."""
        if not getattr(self, 'clearance_center_on_base', False):
            return None
        b = getattr(self, 'body_offset', None) or (0.0, 0.0, 0.0)
        bx, by = float(b[0]), float(b[1])
        if bx == 0.0 and by == 0.0:
            return None
        return bx, by

    def _clr_pose_c(self):
        """Pose (x, y, yaw, camera_init) of the clearance frame's origin: the odometry body
        (_body_pose_c), or with clearance_center_on_base base_link = body - R(yaw) (bx, by). Used
        where per-scan clearance results (filtered cap sectors) are carried between scans."""
        pose = self._body_pose_c()
        off = self._clr_center_xy()
        if pose is None or off is None:
            return pose
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        return (x - (c * off[0] - s * off[1]), y - (s * off[0] + c * off[1]), yaw)

    def _rear_memory_merge(self):
        """2026-11-18 rear. Update the world-frame rear memory (clr.RearMemory) with this scan's
        live in-band points at the LIO pose and append the remembered points for the rear-cone
        bins the live scan has no point in. Reset on a pose jump (_pose_consistent), on a scan gap
        over 1 s and without a pose. clearance_rear_mem_s <= 0 = off."""
        mem = self.clr_rear_mem
        self.clr_rear_mem_n = 0
        pose = self._body_pose_c()
        if self.clearance_rear_mem_s <= 0.0 or pose is None:
            mem.reset()
            self._rear_mem_last = None
            return
        mem.keep_s = self.clearance_rear_mem_s
        mem.voxel_m = self.clearance_rear_mem_voxel_m
        mem.radius_m = self.clearance_rear_mem_radius_m
        mem.max_voxels = int(self.clearance_rear_mem_max)
        mem.clear_margin_m = self.clearance_rear_mem_clear_m
        mem.cone_rad = math.radians(self.clearance_rear_cone_deg)
        mem.body_half_m = self.clearance_body_half_m
        now_s = self.clearance_scan_time.to_sec()
        last = self._rear_mem_last
        if last is not None and (not 0.0 <= now_s - last[0] <= 1.0
                                 or not self._pose_consistent(last[1], last[0], pose, now_s)):
            mem.reset()
        self._rear_mem_last = (now_s, pose)
        live = self.clearance_live_pts
        mem.update(live, pose, now_s)
        extra = mem.points_body(pose, live, now_s)
        self.clr_rear_mem_n = int(extra.shape[0])
        if extra.shape[0]:
            self.clearance_pts = np.concatenate([self.clearance_pts, extra], axis=0)

    def _update_sectors(self):
        """Per-scan sector obstacles. clearance_sectors (raw, d < slow_m) feed the clamp, brake,
        accel cap and yaw cap exactly as before. 2026-11-17 smooth B: with clearance_cap_rise_mps
        > 0 the velocity cap uses clearance_sectors_cap instead, filtered scan to scan
        (clr.filter_sectors: a closer wall at once, a farther one slowly; engage/release
        hysteresis clearance_cap_hyst_m beyond slow_m)."""
        hyst = max(0.0, self.clearance_cap_hyst_m) if self.clearance_cap_rise_mps > 0.0 else 0.0
        margin = 0.0
        if self._ws2_on('clearance_wall_fit_m'):
            # 2026-11-20 WS-2: wall normals instead of radial directions in the oblique sectors
            # of a flat wall (those limited motion ALONG the wall); edges / pillars unchanged.
            margin = max(0.0, float(getattr(self, 'clearance_fit_margin_m', 0.0)))
            wide3 = clr.wall_normal_sectors(self.clearance_pts,
                                            self.clearance_slow_m + hyst + margin,
                                            fit_r=float(self.clearance_wall_fit_m),
                                            with_fitted=True)
            wide = [(d, n) for d, n, _ in wide3 if d < self.clearance_slow_m + hyst]
        else:
            wide = clr.sector_obstacles(self.clearance_pts, self.clearance_slow_m + hyst)
        self.clearance_sectors = [(d, n) for d, n in wide if d < self.clearance_slow_m]
        # 2026-11-20 WS-2 fit margin: the brake and the velocity cap see line-fitted walls
        # clearance_fit_margin_m closer (= they stop / cap at hard_m + margin there); clamp, push,
        # accel cap and radial entries (jambs, posts, corners) keep the true distance / hard_m.
        # The wider search (slow_m + margin) keeps the cap continuous where a shifted wall enters.
        if margin > 0.0:
            shifted = [(max(d - margin, 1e-3) if f else d, n, margin if f else 0.0)
                       for d, n, f in wide3
                       if (d - margin if f else d) < self.clearance_slow_m + hyst]
            wide = [(d, n) for d, n, _ in shifted]
            keep = [e for e in shifted if e[0] < self.clearance_slow_m]
            self.clearance_sectors_brake = [(d, n) for d, n, _ in keep]
            self.clearance_brake_margins = [m for _, _, m in keep]
        else:
            self.clearance_sectors_brake = self.clearance_sectors
            self.clearance_brake_margins = None
        # One atomic attribute for the FUEL thread: list and margins always from the same scan.
        self.clearance_brake_pair = (self.clearance_sectors_brake, self.clearance_brake_margins)
        if self.clearance_cap_rise_mps <= 0.0:
            self.clearance_sectors_cap = self.clearance_sectors_brake
            self._cap_prev = None
            return
        pose = self._clr_pose_c()          # 2026-11-25 centre: the sectors' own origin
        now_s = self.clearance_scan_time.to_sec()
        prev = None
        if pose is not None and self._cap_prev is not None:
            t0, pose0, sec0 = self._cap_prev
            if 0.0 <= now_s - t0 <= 0.5 and self._pose_consistent(pose0, t0, pose, now_s):
                prev = clr.transform_sectors(sec0, pose0, pose,
                                             as_lines=self._ws2_on('clearance_wall_fit_m'))
            dt = now_s - t0
        else:
            dt = 0.0
        filt = clr.filter_sectors(wide, prev, self.clearance_slow_m, hyst,
                                  self.clearance_cap_alpha_up, self.clearance_cap_rise_mps,
                                  dt)
        self.clearance_sectors_cap = filt
        self._cap_prev = (now_s, pose, filt) if pose is not None else None

    def _pose_consistent(self, last, last_t, pose, now_s):
        """False on a pose jump (LIO reset / correction) between two scans: more than 0.3 m beyond
        the expected v*dt, or more than 0.15 rad of yaw. Stored body-frame data no longer lines up."""
        v = self._measured_velocity_c()
        spd = math.hypot(*v) if v is not None else 0.0
        dt = max(0.0, now_s - last_t)
        dyaw = abs((pose[2] - last[2] + math.pi) % (2 * math.pi) - math.pi)
        return not (math.hypot(pose[0] - last[0], pose[1] - last[1]) > 0.3 + spd * dt
                    or dyaw > 0.15)

    def _body_pose_c(self):
        """(x, y, yaw) of the vehicle in camera_init, None without a pose."""
        if self.current_pose is None:
            return None
        p = self.current_pose.pose
        _, _, yaw = euler_from_quaternion([p.orientation.x, p.orientation.y,
                                           p.orientation.z, p.orientation.w])
        return (p.position.x, p.position.y, yaw)

    def _remember_and_merge_scan(self):
        """Rear-gap memory: store this cropped scan with the pose it was taken at and merge in the
        earlier ones (last clearance_memory_s) moved into the current body frame. The Mid-360's
        20 deg forward tilt leaves a hole behind the vehicle; a wall seen 0.5 s ago is still there.
        Only live (unmerged) points are stored, so nothing is re-transformed twice."""
        if self.clearance_memory_s <= 0.0:
            self.clearance_memory = []
            return
        pose = self._body_pose_c()
        now_s = self.clearance_scan_time.to_sec()
        mem = [m for m in self.clearance_memory if 0.0 <= now_s - m[0] <= self.clearance_memory_s]
        if pose is not None and mem:
            last = mem[-1][2]
            if last is None:
                mem = []
            else:
                # Pose jump (LIO reset / correction): the stored points no longer line up. Expected
                # travel is v*dt; allow 0.3 m beyond it, and 0.15 rad of yaw between scans.
                v = self._measured_velocity_c()
                spd = math.hypot(*v) if v is not None else 0.0
                dt = max(0.0, now_s - mem[-1][0])
                dyaw = abs((pose[2] - last[2] + math.pi) % (2 * math.pi) - math.pi)
                if (math.hypot(pose[0] - last[0], pose[1] - last[1]) > 0.3 + spd * dt
                        or dyaw > 0.15):
                    mem = []
        live = self.clearance_pts
        if pose is not None:
            self.clearance_pts = clr.merge_memory(live, mem, now_s, pose, self.clearance_memory_s,
                                                  self.clearance_body_half_m)
        mem.append((now_s, live, pose))
        self.clearance_memory = mem

    def _sectors(self):
        """Per-sector obstacles for the caps; falls back to the nearest one alone."""
        sec = getattr(self, 'clearance_sectors', None)
        if sec:
            return sec
        d, n = self.clearance_near
        return [(d, n)] if n is not None else []

    def _ws2_on(self, item=None):
        """2026-11-20 WS-2: master flag and, with item given, that item's own key (truthy)."""
        if not getattr(self, 'clearance_ws2_enable', False):
            return False
        return True if item is None else bool(getattr(self, item, False))

    def _ws2_cap_shape(self):
        """(knee_m, blend_m, soft_mps) for clr.cap_velocity_sectors_smooth, None = old cap."""
        if not self._ws2_on():
            return None
        shape = (max(0.0, float(self.clearance_cap_knee_m)),
                 max(0.0, float(self.clearance_cap_blend_m)),
                 max(0.0, float(self.clearance_cap_soft_mps)))
        return shape if any(v > 0.0 for v in shape) else None

    def _clr_scan_fresh(self, age):
        """clr.scan_is_fresh(age, clearance_stale_s), except that a scan older than
        clearance_stale_s counts as fresh until it has been stale for clearance_stale_wall_s of
        wall time (time.monotonic), so a sim /clock jump does not drop the check for one tick.
        No scan (None) or a negative age is stale at once, as before."""
        if age is not None and age > self.clearance_stale_s:
            hold = float(getattr(self, 'clearance_stale_wall_s', 0.0) or 0.0)
            if hold > 0.0:
                now = time.monotonic()
                t0 = getattr(self, '_clr_stale_wall0', None)
                if t0 is None:
                    self._clr_stale_wall0 = t0 = now
                return now - t0 < hold
            return False
        self._clr_stale_wall0 = None
        return clr.scan_is_fresh(age, self.clearance_stale_s)

    def _clearance_filter(self, pose_w, xw, yw, vx_w, vy_w, ax_w=0.0, ay_w=0.0):
        """Apply the body-frame clearance rules to a world-frame setpoint and velocity.

        Returns (xw, yw, vx_w, vy_w, ax_w, ay_w, code); the acceleration loses its component
        toward the wall below clearance_slow_m. code is None (inputs returned unchanged) or
        CLEARANCE_CLAMP / CLEARANCE_PUSH. Inactive (no change) while landing, with no pose, or
        with a missing/stale scan.
        """
        self.clr_near_wall = False
        self.clr_brake_w = (0.0, 0.0)
        self.clr_diag_brake = None
        self._clr_brake_ctx = None
        self._clr_brake_margins = None
        self._clr_pos_ctx = None
        self._clr_stop_v = None
        if not self.clearance_enable:
            self.clearance_state = 'OFF'
            self.clr_latched = False
            return xw, yw, vx_w, vy_w, ax_w, ay_w, None
        if self.landing or pose_w is None or self.current_pose is None:
            self._scan_closure_reset()
            return xw, yw, vx_w, vy_w, ax_w, ay_w, None
        st = self.current_state
        in_flight = st is not None and st.armed and st.mode == 'OFFBOARD'
        if self.clearance_scan_time.to_sec() == 0.0:
            age = None
        else:
            age = (rospy.Time.now() - self.clearance_scan_time).to_sec()
        if not self._clr_scan_fresh(age):
            self.clearance_state = ('NO_SCAN' if age is None else 'STALE') if in_flight else 'OK'
            if in_flight:
                what = ("no scan ever received on " + self.clearance_cloud_topic if age is None else
                        f"scan stale ({age:.2f}s > {self.clearance_stale_s:.2f}s)")
                rospy.logwarn_throttle(
                    10.0, f"[FlightEnvelopeGuard] CLEARANCE INACTIVE: {what} -- armed in OFFBOARD "
                          f"without the wall-clearance check")
            self.clr_latched = False
            self._scan_closure_reset()
            return xw, yw, vx_w, vy_w, ax_w, ay_w, None
        self.clearance_state = 'OK'
        q = self.current_pose.pose.orientation
        _, _, yaw_c = euler_from_quaternion([q.x, q.y, q.z, q.w])
        yaw_w = yaw_c + math.pi / 2.0      # camera_init +x is world +y (see camera_to_world)
        c, s = math.cos(yaw_w), math.sin(yaw_w)
        dx, dy = xw - pose_w[0], yw - pose_w[1]
        cmd_b = (c * dx + s * dy, -s * dx + c * dy)
        vel_b = (c * vx_w + s * vy_w, -s * vx_w + c * vy_w)
        # Measured vehicle velocity (/mavros/local_position/velocity_local, see velocity_cb),
        # rotated camera_init -> world -> body. None when unknown/stale: no prediction, no braking.
        vm_b = None
        vm_c = self._measured_velocity_c()
        if vm_c is not None:
            vm_w = (-vm_c[1], vm_c[0])
            vm_b = (c * vm_w[0] + s * vm_w[1], -s * vm_w[0] + c * vm_w[1])
        sectors = self._sectors()
        # 2026-11-20 WS-2 fit margin (default 0 since follow-up 2): only the velocity cap uses the
        # margin-shifted list; the brake always uses the true-distance sectors.
        sectors_bc, margins_bc = sectors, None
        if (self._ws2_on('clearance_wall_fit_m') and getattr(self, 'clearance_fit_margin_m', 0.0) > 0.0
                and getattr(self, 'clearance_brake_pair', (None, None))[0]):
            sectors_bc, margins_bc = self.clearance_brake_pair
        # 2026-11-17 smooth B: the velocity cap runs on the scan-filtered sectors (with the
        # engage/release hysteresis beyond slow_m) when enabled; the clamp/push are unchanged.
        r_slow_cap = self.clearance_slow_m
        cap_base = sectors_bc
        if self.clearance_cap_rise_mps > 0.0 and getattr(self, 'clearance_sectors_cap', None):
            cap_base = self.clearance_sectors_cap
            r_slow_cap = self.clearance_slow_m + max(0.0, self.clearance_cap_hyst_m)
        cap_sectors = clr.predict_sectors(cap_base, vm_b, self.clearance_lookahead_s)
        # 2026-11-18 rear: backward-motion limit. A command more than clearance_rear_cap_deg off
        # the heading into a sector with no live in-band data (and no remembered wall beyond
        # slow_m there) gets a virtual cap sector: speed along it <= clearance_rear_cap_mps. Speed
        # cap only (velocity FF, position lead, FF limiter); never the clamp, push or brake; not
        # while a push is due (motion away from a wall inside hard_m is never capped).
        r_push = self.clearance_hard_m + (self.clearance_release_m if self.clr_latched else 0.0)
        rear_cap = []
        if self.clearance_rear_cap_mps > 0.0 and self.clearance_near[0] >= r_push:
            rear_cap = clr.rear_cap_sectors(
                vel_b, getattr(self, 'clearance_live_pts', self.clearance_pts), self.clearance_pts,
                self.clearance_hard_m, self.clearance_slow_m, self.clearance_gain,
                self.clearance_rear_cap_mps, math.cos(math.radians(self.clearance_rear_cap_deg)))
        self.clr_rear_cap = bool(rear_cap)
        if rear_cap:
            cap_sectors = list(cap_sectors) + rear_cap
        cmd_o, vel_o, code = clr.apply_clearance(
            self.clearance_pts, cmd_b, vel_b,
            self.clearance_hard_m, r_slow_cap, self.clearance_gain,
            near=self.clearance_near, sectors=cap_sectors,
            release_m=self.clearance_release_m, latched=self.clr_latched,
            cap_shape=self._ws2_cap_shape(),
            walls=list(sectors) if self._ws2_on('clearance_push_normal') else None)
        self._clr_pos_ctx = (c, s, cap_sectors, vel_b, r_slow_cap, list(sectors) + rear_cap)
        # 2026-11-28 F3: scanned closing rate / escalation per wall (None = off: as before).
        f3_rot = self._scan_closure_step(c, s, sectors)
        if code == clr.CODE_PUSH and self._ws2_on('clearance_push_vel'):
            # 2026-11-22 stop fix (2): outward velocity feed-forward plus damping of the measured
            # inward speed on every wall inside r_push (the nearest one always included).
            d0, n0 = self.clearance_near
            inside = [(d0, n0)] + [(d, n) for d, n in sectors if n is not None and d < r_push]
            if f3_rot is None:
                vel_o = clr.push_velocity(vel_o, inside, r_push, self.clearance_gain,
                                          self.clearance_push_vel_damp, self.clearance_push_vel_max,
                                          vm_b)
            else:
                v_close, esc = self._scan_closure_lookup(inside, f3_rot)
                vel_o = clr.push_velocity_scan(
                    vel_o, inside, r_push, self.clearance_gain, self.clearance_push_vel_damp,
                    self.clearance_push_vel_max, vm_b, v_close, esc,
                    self.clearance_push_vel_max_scan)
                if max(esc, default=0.0) > 0.0:
                    rospy.logwarn_throttle(
                        1.0, f"[FlightEnvelopeGuard] F3 SCAN-CLOSED PUSH: d={d0:.3f} m, scanned "
                             f"closing {max([v for v in v_close if v is not None], default=0.0):.3f}"
                             f" m/s, escalation {max(esc):.2f} m/s")
        # 2026-11-22 stop fix (1): measured and sent (capped) velocity for _pos_stop_b.
        self._clr_stop_v = (vm_b, vel_o)
        self.clr_latched = code == clr.CODE_PUSH      # only the push is latched (doors stay passable)
        self.clr_near_wall = self.clearance_near[0] < self.clearance_yaw_cap_m
        if code is not None:
            xw = pose_w[0] + c * cmd_o[0] - s * cmd_o[1]
            yw = pose_w[1] + s * cmd_o[0] + c * cmd_o[1]
            self.clearance_event_count += 1
            rospy.logwarn_throttle(
                1.0, f"[FlightEnvelopeGuard] {code}: requested body=({cmd_b[0]:.2f},{cmd_b[1]:.2f}) "
                     f"-> ({cmd_o[0]:.2f},{cmd_o[1]:.2f}); {self.clearance_event_count} so far")
        acc_b = (c * ax_w + s * ay_w, -s * ax_w + c * ay_w)
        acc_o = clr.cap_accel_sectors(acc_b, sectors, self.clearance_slow_m,
                                      self.clearance_hard_m if self.clearance_accel_ramp else None)
        if acc_o != acc_b:
            ax_w = c * acc_o[0] - s * acc_o[1]
            ay_w = s * acc_o[0] + c * acc_o[1]
        # Braking accel from the measured speed toward each wall is NOT added here: the caller
        # adds it (clearance_brake) after the feed-forward cap, from the post-cap accel, so that
        # cap cannot clip it.
        # 2026-11-20 WS-2 follow-up 2 (batch s4): the brake is the round-B (17 Nov) smoothed brake
        # again, on the wall-normal sectors at their TRUE distances: no fit margin, no scan-age
        # prediction (both made it engage far from walls in s4). Only addition kept: the minimum
        # decel inside hard_m (clearance_brake_in_stop_s), which never acts outside hard_m.
        brake_sectors = sectors
        vm_brake = vm_b
        if f3_rot is not None:
            # 2026-11-28 F3: the brake's inward speed toward a wall inside r_push is at least its
            # scanned closing rate (the EKF velocity can say "moving away" while it closes).
            d0, n0 = self.clearance_near
            walls_in = [(d, n) for d, n in [(d0, n0)] + list(sectors) if n is not None and d < r_push]
            v_close, _ = self._scan_closure_lookup(walls_in, f3_rot)
            if any(v is not None for v in v_close):
                vm_brake = clr.raise_toward_speed(vm_b, walls_in, v_close)
        self._clr_brake_ctx = (c, s, brake_sectors, vm_brake)
        self._clr_brake_vmeas = vm_b               # 2026-12-04 squeeze: measured, not F3-raised
        self._clr_brake_margins = None             # follow-up 2: the brake gets no fit margin
        vn = clr.max_toward_speed(vm_brake, sectors) if vm_brake is not None else 0.0
        self.clr_diag_brake = (0.0, 0.0, vn)
        if vel_o != vel_b:
            vx_w = c * vel_o[0] - s * vel_o[1]
            vy_w = s * vel_o[0] + c * vel_o[1]
        return xw, yw, vx_w, vy_w, ax_w, ay_w, code

    # -- 2026-11-28 strike fix F3: push / brake closed on the scanned distance ------------------
    def _scan_closure_reset(self):
        """F3: forget the wall tracks and escalations (stale scan, landing, no pose); not on a
        hold-path call (that has its own state and must not touch the FUEL path's)."""
        if getattr(self, '_clr_in_hold', False) or not hasattr(self, 'clr_closure'):
            return
        self.clr_closure.reset()
        self._clr_f3_time = None
        self.clr_f3_diag = (None, 0.0)

    def _scan_closure_step(self, c, s, sectors):
        """F3, once per FUEL-path filter call with a fresh scan: feed a new scan's walls closer
        than slow_m (sectors + nearest point, world normals) to the tracker and integrate every
        track's escalation. Returns the body->world normal rotation, or None when F3 is off
        (flag off, push_vel / WS-2 off, or a hold-path call), leaving the commands as before."""
        if not getattr(self, 'clearance_scan_closure', False) or getattr(self, '_clr_in_hold', False):
            return None
        st = getattr(self, 'current_state', None)
        if not self._ws2_on('clearance_push_vel') or st is None or not st.armed \
                or st.mode != 'OFFBOARD':
            self._scan_closure_reset()               # off the ground / not under our control
            return None

        def rot(n):
            return (c * n[0] - s * n[1], s * n[0] + c * n[1])
        trk = self.clr_closure
        trk.window_s = max(0.2, trk.lost_s, float(self.clearance_scan_window_s))
        d0, n0 = self.clearance_near
        walls = [(d, rot(n)) for d, n in [(d0, n0)] + list(sectors)
                 if n is not None and d < self.clearance_slow_m]
        trk.update(self.clearance_scan_time.to_sec(), walls)
        now_s = rospy.Time.now().to_sec()
        last = self._clr_f3_time
        dt = 0.0 if last is None else min(max(now_s - last, 0.0), 0.2)
        self._clr_f3_time = now_s
        thr = max(0.0, self.clearance_scan_close_mps)
        cap = max(0.0, self.clearance_push_vel_max_scan)
        r_max, e_max = None, 0.0
        for tr in trk.tracks:
            d = tr['samples'][-1][1]
            rate = trk.rate_of(tr)
            if d >= self.clearance_hard_m or rate is None:
                tr['esc'] = max(0.0, tr['esc'] - max(0.0, self.clearance_scan_esc_decay) * dt)
            elif rate >= -thr:                       # inside hard_m and not getting away
                tr['esc'] = min(cap, tr['esc'] + max(0.0, self.clearance_scan_esc_rate) * dt)
            else:                                    # opening faster than thr: release
                # (quarter of the decay rate: the push fades at r_push, no step; a faster
                # release limit-cycles back toward the wall under an EKF bias)
                tr['esc'] = max(0.0, tr['esc'] - 0.25 * max(0.0, self.clearance_scan_esc_decay) * dt)
            if rate is not None and (r_max is None or rate > r_max):
                r_max = rate
            e_max = max(e_max, tr['esc'])
        self.clr_f3_diag = (r_max, e_max)
        return rot

    def _scan_closure_lookup(self, walls, rot):
        """F3: per body-frame wall (d, n): (trusted closing rate above clearance_scan_close_mps
        or None, escalation m/s) of its track; aligned lists."""
        thr = max(0.0, self.clearance_scan_close_mps)
        v_close, esc = [], []
        for _, n in walls:
            tr = None if n is None else self.clr_closure.track_for(rot(n))
            rate = self.clr_closure.rate_of(tr)
            v_close.append(rate if rate is not None and rate > thr else None)
            esc.append(tr['esc'] if tr is not None else 0.0)
        return v_close, esc

    def clearance_brake(self, ax_w, ay_w):
        """Braking accel (world) given the final (post feed-forward cap) accel, using the context
        of the last _clearance_filter call. Updates clr_brake_w / the diag fields."""
        ctx = self._clr_brake_ctx
        now_s = rospy.Time.now().to_sec()
        self.clr_brake_urgent = False
        if ctx is None:
            self.clr_brake_sm.reset()
            self.clr_brake_time = None
            return 0.0, 0.0
        c, s, sectors, vm_b = ctx
        acc_b = (c * ax_w + s * ay_w, -s * ax_w + c * ay_w)
        if self.clearance_brake_a_full > 0.0:
            # 2026-11-17 smooth B: bounded ramped stopping law (clr.brake_accel_smooth).
            bx, by, urgent = clr.brake_accel_smooth(
                acc_b, vm_b, sectors, self.clearance_hard_m, self.clearance_brake_acc_max,
                self.clearance_brake_a_on, self.clearance_brake_a_full,
                t_lag=self.clearance_brake_t_lag_s, v_dead=self.clearance_brake_v_dead,
                dead_s_m=self.clearance_brake_dead_s_m, cos0=self.clearance_brake_ahead_cos0,
                cos1=self.clearance_brake_ahead_cos1, urgent_ttc=self.clearance_brake_urgent_ttc_s,
                in_stop_s=(max(0.0, float(self.clearance_brake_in_stop_s))
                           if self._ws2_on() else 0.0),
                margins=getattr(self, '_clr_brake_margins', None),
                t_min=getattr(self, 'clearance_brake_t_min_s', 0.0))
            br = (bx, by)
        else:
            br = clr.brake_accel(acc_b, vm_b, sectors, self.clearance_hard_m,
                                 self.clearance_brake_acc_max, v_dead=self.clearance_brake_v_dead)
            urgent = False
        # 2026-12-04 squeeze fix: the brake toward another wall within squeeze_m is capped
        # (clr.squeeze_limit; in a 0.83 m gap the brake from one wall drove the vehicle into the other)
        sq = float(getattr(self, 'clearance_brake_squeeze_m', 0.0))
        if sq > 0.0:
            bx_, by_, removed = clr.squeeze_limit(
                br, sectors, sq, self.clearance_hard_m, getattr(self, '_clr_brake_vmeas', None),
                float(getattr(self, 'clearance_brake_squeeze_verr_mps', 0.15)),
                float(getattr(self, 'clearance_brake_squeeze_t_s', 0.25)))
            if removed > 0.1:
                rospy.logwarn_throttle(
                    2.0, '[FlightEnvelopeGuard] brake squeeze: %.2f m/s^2 toward an opposite wall '
                    'removed (brake %.2f -> %.2f m/s^2, urgent %s)'
                    % (removed, math.hypot(*br), math.hypot(bx_, by_), urgent))
            br = (bx_, by_)
        raw_w = (c * br[0] - s * br[1], s * br[0] + c * br[1])
        sm = self.clr_brake_sm
        sm.tau_s = self.clearance_brake_tau_s
        sm.rate_on, sm.rate_off = self.clearance_brake_jerk_on, self.clearance_brake_jerk_off
        smoothing = sm.tau_s > 0.0 or sm.rate_on > 0.0 or sm.rate_off > 0.0
        last = self.clr_brake_time
        fresh = last is None or not 0.0 <= now_s - last <= 0.5
        if not smoothing:
            out = raw_w
        elif urgent:
            out = sm.reset(raw_w)       # genuine stop (inside hard_m / within urgent_ttc_s): at once
        elif fresh:
            sm.reset((0.0, 0.0))        # (re)start from no brake, one command period
            out = sm.step(raw_w, 0.01)
        else:
            out = sm.step(raw_w, now_s - last)
        self.clr_brake_time = now_s
        self.clr_brake_urgent = urgent
        self.clr_brake_w = (out[0], out[1])
        vn = self.clr_diag_brake[2] if self.clr_diag_brake is not None else 0.0
        self.clr_diag_brake = (self.clr_brake_w[1], -self.clr_brake_w[0], vn)
        return self.clr_brake_w

    def _pos_stop_b(self, b):
        """2026-11-22 stop fix (1): clr.cap_displacement_stop on the body-frame displacement b
        (vehicle -> setpoint), on the raw wall sectors of the last filter call, with the measured
        velocity and the sent (capped) feed-forward. Unchanged when off or without that context."""
        ctx = getattr(self, '_clr_brake_ctx', None)
        sv = getattr(self, '_clr_stop_v', None)
        # WS-2 only: the old (pre WS-2) sectors are the nearest points per 30 deg bin, so a side
        # wall shows up as oblique "obstacles ahead" and the limit would cut along-wall motion.
        if not self._ws2_on('clearance_pos_stop') or ctx is None or sv is None:
            return b
        return clr.cap_displacement_stop(
            b, ctx[2], sv[0], sv[1], self.clearance_hard_m, self.clearance_slow_m,
            self.clearance_pos_stop_acc, self.clearance_pos_stop_lat_s,
            self.clearance_pos_stop_margin_m)

    def _smooth_position(self, pose_w, p_fuel, p_clr, code):
        """2026-11-17 smooth B (item 4). Continuous sent position for accepted commands.

        p_fuel: FUEL's position after the bounds clamp and step limiter; p_clr: the clearance
        filter's result (FUEL's position, or the CLAMP point). The target is p_clr with the
        toward-wall part of its displacement from the vehicle limited to the capped toward speed
        x clearance_pos_lead_s (clr.cap_displacement_sectors: PX4's position term no longer pushes
        into a wall the velocity cap is holding the vehicle off). The sent position is
        p_fuel + offset, the offset blending toward (target - p_fuel) with
        clearance_pos_blend_tau_s, so it neither jumps between "near the vehicle" and "FUEL's
        point" nor lags FUEL while the offset is zero. Then, as a hard backstop, the blended point
        is clamped exactly like apply_clearance does (segment from the vehicle never closer than
        hard_m) and step-limited to max_setpoint_step_m from the vehicle.
        PUSH (inside hard_m) is returned unchanged, at once; off / inactive: p_clr unchanged."""
        tau = self.clearance_pos_blend_tau_s
        ctx = getattr(self, '_clr_pos_ctx', None)
        now_s = rospy.Time.now().to_sec()
        if tau <= 0.0 or ctx is None or pose_w is None:
            self.clr_pos_off = None
            self.clr_pos_time = None
            return p_clr
        if self._ws2_on('clearance_pos_protect'):
            return self._smooth_position_ws2(pose_w, p_fuel, p_clr, code, ctx, tau, now_s)
        if code == clr.CODE_PUSH:
            # Emergency: the push point as is; the blend continues from it afterwards.
            self.clr_pos_off = (p_clr[0] - p_fuel[0], p_clr[1] - p_fuel[1])
            self.clr_pos_time = now_s
            return p_clr
        c, s, cap_sectors, vel_b, r_slow_cap, _ = ctx
        dx, dy = p_clr[0] - pose_w[0], p_clr[1] - pose_w[1]
        cmd_b = (c * dx + s * dy, -s * dx + c * dy)
        cmd_b = clr.cap_displacement_sectors(cmd_b, vel_b, cap_sectors, self.clearance_hard_m,
                                             r_slow_cap, self.clearance_gain,
                                             self.clearance_pos_lead_s)
        cmd_b = self._pos_stop_b(cmd_b)
        tx = pose_w[0] + c * cmd_b[0] - s * cmd_b[1]
        ty = pose_w[1] + s * cmd_b[0] + c * cmd_b[1]
        o_tgt = (tx - p_fuel[0], ty - p_fuel[1])
        o_prev = self.clr_pos_off
        last = self.clr_pos_time
        if o_prev is None or last is None or not 0.0 <= now_s - last <= 0.5:
            o_prev = (0.0, 0.0)          # (re)start on FUEL's point; the clamp below still binds
            dt = 0.01
        else:
            dt = now_s - last
        k = dt / (tau + dt) if dt > 0.0 else 0.0
        o = (o_prev[0] + (o_tgt[0] - o_prev[0]) * k, o_prev[1] + (o_tgt[1] - o_prev[1]) * k)
        px, py = p_fuel[0] + o[0], p_fuel[1] + o[1]
        # Backstop 1: same clamp as apply_clearance (never trade protection for smoothness).
        dx, dy = px - pose_w[0], py - pose_w[1]
        b = (c * dx + s * dy, -s * dx + c * dy)
        b_st = self._pos_stop_b(b)           # 2026-11-22 stop fix (1) backstop
        if b_st != b:
            b = b_st
            px = pose_w[0] + c * b[0] - s * b[1]
            py = pose_w[1] + s * b[0] + c * b[1]
        b2, clamped = clr.clamp_segment(self.clearance_pts, b, self.clearance_hard_m)
        if clamped:
            px = pose_w[0] + c * b2[0] - s * b2[1]
            py = pose_w[1] + s * b2[0] + c * b2[1]
        # Backstop 2: world bounds and the 0.5 m step limiter.
        px = min(max(px, self.eff_xw_min), self.eff_xw_max)
        py = min(max(py, self.eff_yw_min), self.eff_yw_max)
        (px, py), _ = limit_setpoint_step((pose_w[0], pose_w[1]), (px, py),
                                          self.max_setpoint_step_m)
        self.clr_pos_off = (px - p_fuel[0], py - p_fuel[1])
        self.clr_pos_time = now_s
        return px, py

    def _smooth_position_ws2(self, pose_w, p_fuel, p_clr, code, ctx, tau, now_s):
        """2026-11-20 WS-2 version of _smooth_position (clearance_pos_protect, Opus MAJOR-5).

        Target: p_clr, with the toward-wall displacement cap (cap_displacement_sectors, C1 cap
        shape) except on a PUSH. The offset (sent - FUEL) follows the target's offset through a
        first-order blend (clearance_pos_blend_tau_s) whose step is rate-limited to
        clearance_pos_rate_mps; along every wall normal (sector walls < slow_m, the rear-cap
        direction, and on a PUSH the nearest wall) on which the target is further out, the
        target's component is taken at once (clr.blend_protective). This now includes the PUSH:
        its outward correction is immediate, its along-wall part and its release are smoothed.
        MAJOR-5: the deviation of the result from the target never points toward a wall closer
        than slow_m nor toward a 30 deg bin with fewer than clearance_unseen_min_pts recent
        in-band returns (live + memories: rear blind spot, nothing in range); such components are
        removed (clr.restrict_deviation). Then the same hard backstops as _smooth_position."""
        c, s, cap_sectors, vel_b, r_slow_cap, walls = ctx
        rot = lambda v: (c * v[0] - s * v[1], s * v[0] + c * v[1])     # body -> world
        if code == clr.CODE_PUSH:
            tx, ty = float(p_clr[0]), float(p_clr[1])
        else:
            dx, dy = p_clr[0] - pose_w[0], p_clr[1] - pose_w[1]
            cmd_b = (c * dx + s * dy, -s * dx + c * dy)
            cmd_b = clr.cap_displacement_sectors(cmd_b, vel_b, cap_sectors, self.clearance_hard_m,
                                                 r_slow_cap, self.clearance_gain,
                                                 self.clearance_pos_lead_s,
                                                 cap_shape=self._ws2_cap_shape())
            cmd_b = self._pos_stop_b(cmd_b)
            tx = pose_w[0] + c * cmd_b[0] - s * cmd_b[1]
            ty = pose_w[1] + s * cmd_b[0] + c * cmd_b[1]
        normals = [rot(n) for _, n in walls if n is not None]
        near_n = self.clearance_near[1]
        if code == clr.CODE_PUSH and near_n is not None:
            normals.append(rot(near_n))
        o_tgt = (tx - p_fuel[0], ty - p_fuel[1])
        o_prev = self.clr_pos_off
        last = self.clr_pos_time
        if o_prev is None or last is None or not 0.0 <= now_s - last <= 0.5:
            o_prev = (0.0, 0.0)          # (re)start on FUEL's point; the protective restore binds
            dt = 0.01
        else:
            dt = now_s - last
        k = dt / (tau + dt) if dt > 0.0 else 0.0
        rate = max(0.0, float(self.clearance_pos_rate_mps)) * dt
        o = clr.blend_protective(o_prev, o_tgt, k, normals, rate)
        dev = (p_fuel[0] + o[0] - tx, p_fuel[1] + o[1] - ty)
        unseen = [rot(u) for u in clr.unseen_dirs(self.clearance_pts, 12,
                                                    int(self.clearance_unseen_min_pts))]
        dev = clr.restrict_deviation(dev, normals, unseen)
        px, py = tx + dev[0], ty + dev[1]
        # Backstop 1: same clamp as apply_clearance (never trade protection for smoothness). On a
        # PUSH the vehicle is inside hard_m: the segment may not come closer than it already is,
        # and if the smoothed point fails that, the push point itself is sent (shortening it
        # could cut its outward part).
        dx, dy = px - pose_w[0], py - pose_w[1]
        b = (c * dx + s * dy, -s * dx + c * dy)
        if code == clr.CODE_PUSH:
            r_cur = max(self.clearance_near[0] - 0.005, 0.0)
            _, clamped = clr.clamp_segment(self.clearance_pts, b, r_cur)
            if clamped:
                px, py = tx, ty
        else:
            b_st = self._pos_stop_b(b)       # 2026-11-22 stop fix (1) backstop
            if b_st != b:
                b = b_st
                px = pose_w[0] + c * b[0] - s * b[1]
                py = pose_w[1] + s * b[0] + c * b[1]
            b2, clamped = clr.clamp_segment(self.clearance_pts, b, self.clearance_hard_m)
            if clamped:
                px = pose_w[0] + c * b2[0] - s * b2[1]
                py = pose_w[1] + s * b2[0] + c * b2[1]
        # Backstop 2: world bounds and (not on a PUSH, as before) the 0.5 m step limiter.
        px = min(max(px, self.eff_xw_min), self.eff_xw_max)
        py = min(max(py, self.eff_yw_min), self.eff_yw_max)
        if code != clr.CODE_PUSH:
            (px, py), _ = limit_setpoint_step((pose_w[0], pose_w[1]), (px, py),
                                              self.max_setpoint_step_m)
        self.clr_pos_off = (px - p_fuel[0], py - p_fuel[1])
        self.clr_pos_time = now_s
        return px, py

    def _world_sectors(self):
        """Raw sector walls (d < slow_m) of the last filter call with normals in world axes, plus
        (2026-11-18 rear) the virtual backward-cap sector when it applied, so the FF limiter passes
        that slow-down at once like any other protective change."""
        ctx = getattr(self, '_clr_pos_ctx', None)
        if ctx is None:
            return []
        c, s, _, _, _, sectors = ctx
        return [(d, (c * n[0] - s * n[1], s * n[0] + c * n[1])) for d, n in sectors
                if n is not None]

    def _limit_ff(self, vx_w, vy_w, ax_w, ay_w, code):
        """2026-11-17 smooth B (item 5). Rate limits on the horizontal feed-forward the guard
        sends (PX4 offboard applies none): velocity change <= clearance_ff_vel_rate m/s^2,
        acceleration change <= clearance_ff_jerk m/s^3. clr.limit_toward then restores every
        component that is protective (less speed / accel toward a wall within slow_m, more
        away), so slowing for a wall, the velocity cap and the brake onset are never delayed;
        only motion into walls, release and along-wall changes are smoothed.
        Only with a live clearance check (scan fresh, not landing): otherwise, and on a PUSH,
        the command passes unchanged and the limiter restarts from it."""
        now_s = rospy.Time.now().to_sec()
        on = ((self.clearance_ff_vel_rate > 0.0 or self.clearance_ff_jerk > 0.0)
              and getattr(self, '_clr_pos_ctx', None) is not None and not self.landing)
        last = self.ff_time
        self.ff_time = now_s
        if (not on or code == clr.CODE_PUSH or last is None
                or not 0.0 <= now_s - last <= 0.5):
            self.ff_vel_sm.reset((vx_w, vy_w))
            self.ff_acc_sm.reset((ax_w, ay_w))
            return vx_w, vy_w, ax_w, ay_w
        dt = now_s - last
        walls = self._world_sectors()
        vs, as_ = self.ff_vel_sm, self.ff_acc_sm
        vs.tau_s = as_.tau_s = 0.0
        vs.rate_on = vs.rate_off = self.clearance_ff_vel_rate
        as_.rate_on = as_.rate_off = self.clearance_ff_jerk
        v = clr.limit_toward(vs.step((vx_w, vy_w), dt), (vx_w, vy_w), walls)
        a = clr.limit_toward(as_.step((ax_w, ay_w), dt), (ax_w, ay_w), walls)
        vs.reset(v)
        as_.reset(a)
        return v[0], v[1], a[0], a[1]

    def _boundary_ff_clamp(self, xw, yw, vx_w, vy_w, ax_w, ay_w, yield_sides=frozenset()):
        """Directional feed-forward clamp near the world-frame boundary margins: within 0.3 m of an
        eff_* bound no velocity / acceleration toward that bound, except on the sides listed in
        yield_sides ('x_min', 'x_max', 'y_min', 'y_max'; see _boundary_yield_sides). Velocity only:
        the position fence (eff_*) is applied elsewhere and never relaxed."""
        if xw <= self.eff_xw_min + 0.3:
            if 'x_min' not in yield_sides:
                vx_w, ax_w = max(0.0, vx_w), max(0.0, ax_w)
        elif xw >= self.eff_xw_max - 0.3:
            if 'x_max' not in yield_sides:
                vx_w, ax_w = min(0.0, vx_w), min(0.0, ax_w)
        if yw <= self.eff_yw_min + 0.3:
            if 'y_min' not in yield_sides:
                vy_w, ay_w = max(0.0, vy_w), max(0.0, ay_w)
        elif yw >= self.eff_yw_max - 0.3:
            if 'y_max' not in yield_sides:
                vy_w, ay_w = min(0.0, vy_w), min(0.0, ay_w)
        return vx_w, vy_w, ax_w, ay_w

    _BOUNDARY_SIDES = (('x_min', (-1.0, 0.0)), ('x_max', (1.0, 0.0)),
                       ('y_min', (0.0, -1.0)), ('y_max', (0.0, 1.0)))

    def _boundary_yield_sides(self, code, brake_w=(0.0, 0.0)):
        """2026-11-27 strike fix F1. The world sides on which the boundary feed-forward clamp lets the
        clearance guard's own output through this cycle. A side yields only when ALL hold:
        * clearance_boundary_yield is on and the clearance check is live this cycle (fresh scan,
          not landing: _clr_pos_ctx set by _clearance_filter);
        * the guard is protecting: a PUSH (code CLEARANCE_PUSH: push position / velocity) or a
          brake (brake_w, world) with a component toward that side;
        * the scan (live + remembered points, clearance_pts) has no point within
          clearance_hard_m + clearance_release_m (the push zone) toward that side (cone of
          acos(BOUNDARY_YIELD_COS)): the real wall on that side is not itself one to push off.
        FUEL's own feed-forward toward a boundary is clamped before the clearance filter, so what
        a yielding side lets through is the guard's push / brake (and the FF limiter's bounded
        decay of it). Returns a frozenset of side names."""
        if not getattr(self, 'clearance_boundary_yield', False) or self.landing:
            return frozenset()
        ctx = getattr(self, '_clr_pos_ctx', None)
        if ctx is None:
            return frozenset()
        push = code == clr.CODE_PUSH
        if not push and math.hypot(brake_w[0], brake_w[1]) <= 1e-9:
            return frozenset()
        c, s = ctx[0], ctx[1]
        r_gate = self.clearance_hard_m + max(0.0, self.clearance_release_m)
        out = []
        for side, (ux, uy) in self._BOUNDARY_SIDES:
            if not push and brake_w[0] * ux + brake_w[1] * uy <= 1e-9:
                continue
            u_b = (c * ux + s * uy, -s * ux + c * uy)      # world -> body (same rotation as cmd_b)
            if not obstacle_toward(self.clearance_pts, u_b, r_gate, self.BOUNDARY_YIELD_COS):
                out.append(side)
        return frozenset(out)

    def _clearance_hold_xy(self, pose_w, xw, yw):
        """Clearance (clamp / push) for a position-only hold point, world frame, zero velocity.
        Never while landing (the filter returns unchanged there); callers skip stop states."""
        st = self.current_state
        if self.landing or st is None or not (st.armed and st.mode == 'OFFBOARD'):
            return xw, yw          # on the ground / not flying: the pre-flight stream is untouched
        # Own state: a hold call must not touch the FUEL path's latch / near-wall / brake state.
        keep = (self.clr_latched, self.clr_near_wall, self.clr_brake_w, self.clr_diag_brake,
                self._clr_brake_ctx, getattr(self, '_clr_pos_ctx', None),
                getattr(self, 'clr_rear_cap', False), getattr(self, '_clr_stop_v', None),
                getattr(self, '_clr_brake_vmeas', None))
        self.clr_latched = self.clr_hold_latched
        self._clr_in_hold = True                   # 2026-11-28 F3: no tracker / escalation update
        try:
            xw2, yw2, _, _, _, _, _ = self._clearance_filter(pose_w, xw, yw, 0.0, 0.0)
            self.clr_hold_latched = self.clr_latched
        finally:
            self._clr_in_hold = False
            (self.clr_latched, self.clr_near_wall, self.clr_brake_w, self.clr_diag_brake,
             self._clr_brake_ctx, self._clr_pos_ctx, self.clr_rear_cap, self._clr_stop_v,
             self._clr_brake_vmeas) = keep
        # A push must not move the hold point past the world envelope.
        xw2 = min(max(xw2, self.eff_xw_min), self.eff_xw_max)
        yw2 = min(max(yw2, self.eff_yw_min), self.eff_yw_max)
        return xw2, yw2

    def _clearance_hold_adjust(self, target):
        """timer_cb gap hold: re-send the last accepted position, but through the clearance check
        against the CURRENT scan (it used to bypass it: wall-pinned hovers of 65 s, run 061927)."""
        if self.last_valid_pos_world is None or self.landing:
            return
        pose_w = self._current_pose_world()
        if pose_w is None:
            return
        xw, yw, zw = self.last_valid_pos_world
        xw2, yw2 = self._clearance_hold_xy(pose_w, xw, yw)
        if xw2 == xw and yw2 == yw:
            return
        x0, y0, _ = self.world_to_camera(xw, yw, zw)
        x1, y1, _ = self.world_to_camera(xw2, yw2, zw)
        p = target.position
        target.position = type(p)(p.x + (x1 - x0), p.y + (y1 - y0), p.z)

    def validate_command(self, cmd):
        """
        Validate position command in Authoritative Gazebo World Frame.
        Returns: (is_valid: bool, code: str, reason: str, (xw, yw, zw))
        """
        xc, yc, zc = cmd.position.x, cmd.position.y, cmd.position.z
        xw, yw, zw = self.camera_to_world(xc, yc, zc)

        # Landing descent in place: the vehicle is where it is, even if that is inside the
        # boundary margin; refusing to descend there would strand it in the air.
        descend_in_place = self._landing_descent_in_place(xw, yw, zw)

        # 1. World Frame X boundary check
        if descend_in_place:
            pass
        elif xw < self.eff_xw_min:
            return False, "OUT_OF_BOUNDS_X_MIN", f"World X below min (xw={xw:.2f}m < {self.eff_xw_min:.2f}m)", (xw, yw, zw)
        elif xw > self.eff_xw_max:
            return False, "OUT_OF_BOUNDS_X_MAX", f"World X above max (xw={xw:.2f}m > {self.eff_xw_max:.2f}m)", (xw, yw, zw)

        # 2. World Frame Y boundary check (South Door / North Wall)
        if descend_in_place:
            pass
        elif yw < self.eff_yw_min:
            return False, "OUT_OF_BOUNDS_Y_MIN", f"World Y below min (South Gate: yw={yw:.2f}m < {self.eff_yw_min:.2f}m)", (xw, yw, zw)
        elif yw > self.eff_yw_max:
            return False, "OUT_OF_BOUNDS_Y_MAX", f"World Y above max (North Wall: yw={yw:.2f}m > {self.eff_yw_max:.2f}m)", (xw, yw, zw)

        # 3. World Frame Z boundary check -- clamped and forwarded, not hard-rejected. X/Y are
        # already confirmed valid above, so the command is otherwise usable; rejecting it outright
        # would freeze last_valid_command at a stale pre-approach position while the vehicle's
        # real (undamped) momentum carries it past that point -- the discontinuity documented in
        # PLANNING_DOCS/fixed_altitude_2d_flight_architecture_2026-09-03.md Sec 1 failure #4 and
        # fixed in Sec 6.3. Traj_server hard-pins Z to a constant now, so this should rarely fire
        # in practice -- it exists as a backstop for whatever bypasses that pin (e.g. the
        # fallback-hold path below, or a future code path that doesn't go through traj_server).
        z_floor = self._z_floor()
        if zw < z_floor:
            return True, "CLAMPED_Z_MIN", f"World Z below min, clamped (zw={zw:.2f}m < {z_floor:.2f}m)", (xw, yw, z_floor)
        if zw > self.eff_zw_max:
            return True, "CLAMPED_Z_MAX", f"World Z above max, clamped (zw={zw:.2f}m > {self.eff_zw_max:.2f}m)", (xw, yw, self.eff_zw_max)

        # 4. Vehicle current pose (actual STATE, not just the command) must also be inside the
        # envelope. This used to warn and fall through to ACCEPT regardless -- meaning a vehicle
        # that had already drifted outside the safe volume (from momentum, wind, or a prior bad
        # command) was never actually stopped: the log said "guiding to safe interior setpoint"
        # but nothing downstream did any guiding. Reject here instead, so fuel_cb's existing
        # REJECT path takes over and timer_cb's fallback-hold (now frame-correct, see
        # _current_pose_world below) drives the vehicle back rather than just logging that it should.
        # X/Y only, deliberately -- NOT Z. Verified live 2026-09-04: gating this on Z as well
        # produced 33 faults in one flight, 100% false positives (X/Y was inside the envelope
        # every single time). eff_zw_min/max is only a 4cm band (1.48-1.52) and normal EKF2
        # height noise (measured sd ~0.02-0.03m) crosses it on ordinary hover jitter -- that's
        # not the same failure mode as spatial excursion into a wall. Z already has independent
        # protection commands never bypass: traj_server hard-pins commanded Z to a constant, and
        # the CLAMPED_Z_MIN/MAX check above (item 3) backstops the command path. Faulting STATE on
        # routine Z noise would make the guard cry wolf continuously and mask real X/Y faults in
        # the noise.
        pose_w = self._current_pose_world()
        if pose_w is not None and not descend_in_place:
            c_xw, c_yw, c_zw = pose_w
            if c_xw < self.eff_xw_min or c_xw > self.eff_xw_max or \
               c_yw < self.eff_yw_min or c_yw > self.eff_yw_max:
                return False, "FAULT_STATE_OUT_OF_ENVELOPE", \
                    f"Vehicle actual XY outside envelope: world=({c_xw:.2f},{c_yw:.2f},{c_zw:.2f})", \
                    (xw, yw, zw)

        return True, "ACCEPT", "Safe setpoint inside arena envelope", (xw, yw, zw)

    def _current_pose_world(self):
        """Actual vehicle pose in world frame. None if no pose yet.

        /mavros/local_position/pose is NOT rotated relative to camera_init in this stack: it is
        PX4's fused EKF2 estimate, and EKF2's position source is /mavros/vision_pose/pose, which
        relay_odometry.py populates from FAST-LIO's camera_init pose UNMODIFIED
        (`pose_msg.pose = msg.pose.pose` in relay_odometry.py -- no rotation applied there either).
        So MAVROS local_position ends up expressed in the same frame as camera_init already, and
        needs to go straight into camera_to_world(), exactly like /planning/pos_cmd does above.
        Confirmed empirically 2026-09-04: /Fast_LIO/odometry and /mavros/local_position/pose read
        near-identical (x,y) at the same instant (e.g. (13.37,-0.58) vs (13.38,-0.62)), and logged
        FASTLIO/EKF divergence stayed under 0.1 m for an entire flight -- both would be impossible
        if a 90-degree rotation existed between them and were being ignored.
        A prior version of this function (and its two duplicate inline copies in validate_command's
        old block 4 and timer_cb's fallback-hold) pre-rotated this pose as if it were standard ENU
        before calling camera_to_world, rotating it TWICE. That made the fallback-hold path -- the
        one that actually commands the vehicle when a command is rejected -- compute a hold point
        up to arena-diagonal distance away from where the vehicle actually was, instead of holding
        station. Every command rejected near a wall (the common case, since that is where frontiers
        cluster against the boundary) triggered one of these large erroneous jumps, which is what
        looked like the vehicle getting stuck/thrown at the walls.
        """
        if self.current_pose is None:
            return None
        return self.camera_to_world(self.current_pose.pose.position.x,
                                     self.current_pose.pose.position.y,
                                     self.current_pose.pose.position.z)

    def _landing_cap_z(self):
        """Highest world Z (odometry-body frame, like commands) a landing may command: the
        current pose Z. None when not landing or no pose."""
        pose_w = self._current_pose_world()
        if not self.landing or pose_w is None:
            return None
        return pose_w[2] + max(self.body_offset[2], 0.0)

    def _landing_descent_in_place(self, xw, yw, zw):
        """True while landing for a command at (about) the current X/Y that does not go up."""
        cap = self._landing_cap_z()
        if cap is None:
            return False
        pose_w = self._current_pose_world()
        return (math.hypot(xw - pose_w[0], yw - pose_w[1]) <= self.landing_xy_tol and
                zw <= cap + self.landing_z_tol)

    def landing_cb(self, msg):
        if msg.data and not self.landing:
            rospy.logwarn(f"[FlightEnvelopeGuard] mission landing: Z floor {self.eff_zw_min:.2f} -> "
                          f"{self.land_zw_min:.2f} m for the mission's commands; X/Y limits unchanged")
        self.landing = bool(msg.data)

    def _z_floor(self):
        """Lowest commanded world Z: the flight floor, or the ground while the mission lands."""
        return self.land_zw_min if self.landing and self.cmd_owner == 'mission' else self.eff_zw_min

    def owner_cb(self, msg):
        if msg.data not in self.owner_nodes:
            rospy.logerr(f"[FlightEnvelopeGuard] unknown command owner {msg.data!r}; lease unchanged")
            return
        if msg.data != self.cmd_owner:
            rospy.loginfo(f"[FlightEnvelopeGuard] command lease -> {msg.data} "
                          f"({self.owner_nodes[msg.data]})")
            # A lease change restarts the command-loss clock: the new owner's first command can arrive
            # (and be rejected as not-owner) just before this message, and the old owner may have been
            # silent for seconds (FUEL stop handshake), which would stop the stream at once.
            self.last_cmd_rx_time = rospy.Time.now()
        self.cmd_owner = msg.data

    def heartbeat_cb(self, msg):
        self.last_mission_hb = rospy.Time.now()

    def _check_mission_lost(self, now):
        """Latch MISSION_LOST when the mission heartbeat (seen before) is silent while airborne
        in OFFBOARD. Returns self.mission_lost."""
        if self.mission_lost:
            return True
        if self.mission_hb_timeout <= 0.0 or self.last_mission_hb.to_sec() == 0.0:
            return False
        st = self.current_state
        if st is None or not st.armed or st.mode != 'OFFBOARD':
            return False
        age = (now - self.last_mission_hb).to_sec()
        if age <= self.mission_hb_timeout:
            return False
        pose = self.current_pose
        if pose is not None and pose.pose.position.z <= self.mission_lost_min_alt_m:
            return False                      # on the ground: nothing to land
        self.mission_lost = True
        self.mission_lost_since = now
        if pose is not None:
            q = pose.pose.orientation
            _, _, yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])
            p = pose.pose.position
            self.mission_lost_hold = (p.x, p.y, p.z, yaw)
        rospy.logerr(f"[FlightEnvelopeGuard] MISSION_LOST: no /mission/bt_heartbeat for {age:.2f}s "
                     f"> {self.mission_hb_timeout:.2f}s while airborne in OFFBOARD -- planner "
                     f"commands dropped, holding {self.mission_lost_hold_s:.1f}s then stopping "
                     f"the stream so PX4 lands")
        self.pub_status.publish(f"FAULT: code=MISSION_LOST | age={age:.2f}s")
        self._diag_row([now.to_sec(), 'FAULT', 'MISSION_LOST'] + [''] * 18)
        self.diag_file.flush()
        return True

    def fuel_cb(self, msg):
        xc, yc, zc = msg.position.x, msg.position.y, msg.position.z
        pose_w = self._current_pose_world()

        if self._check_mission_lost(rospy.Time.now()):
            self.rejected_count += 1
            rospy.logwarn_throttle(
                5.0, "[FlightEnvelopeGuard] REJECT [MISSION_LOST]: mission node is dead; "
                     "planner commands are not forwarded")
            self.pub_status.publish("REJECT: code=MISSION_LOST")
            self._diag_row([
                rospy.Time.now().to_sec(), 'REJECT', 'MISSION_LOST',
                xc, yc, zc, msg.velocity.x, msg.velocity.y, msg.velocity.z,
                '', '', '',
                '', '', '', '', '', '',
                pose_w[0] if pose_w else '', pose_w[1] if pose_w else '', pose_w[2] if pose_w else '',
            ])
            self.diag_file.flush()
            return

        if self.cmd_owner is not None:
            caller = getattr(msg, '_connection_header', {}).get('callerid', '')
            if caller != self.owner_nodes[self.cmd_owner]:
                self.not_owner_count += 1
                rospy.logwarn_throttle(
                    5.0,
                    f"[FlightEnvelopeGuard] REJECT [NOT_OWNER]: {caller} does not hold the command "
                    f"lease ({self.cmd_owner}); {self.not_owner_count} dropped so far")
                self._diag_row([
                    rospy.Time.now().to_sec(), 'REJECT', 'NOT_OWNER',
                    xc, yc, zc, msg.velocity.x, msg.velocity.y, msg.velocity.z,
                    '', '', '',
                    '', '', '', '', '', '',
                    pose_w[0] if pose_w else '', pose_w[1] if pose_w else '', pose_w[2] if pose_w else '',
                ])
                return

        # Liveness of the mission node for the command-loss watchdog: any command from the lease
        # owner counts, whether or not it is later rejected (bounds, stale sensors).
        self.last_cmd_rx_time = rospy.Time.now()

        # NaN/inf anywhere in the command would pass every comparison below (all False) and
        # reach PX4 as a setpoint.
        vals = (xc, yc, zc, msg.velocity.x, msg.velocity.y, msg.velocity.z, msg.yaw,
                msg.acceleration.x, msg.acceleration.y,
                msg.acceleration.z)
        if not all(math.isfinite(v) for v in vals):
            self.rejected_count += 1
            rospy.logwarn_throttle(
                1.0, "[FlightEnvelopeGuard] REJECT [NON_FINITE]: command has a NaN/inf value | "
                     "holding last safe position")
            self.pub_status.publish("REJECT: code=NON_FINITE")
            self._diag_row([
                rospy.Time.now().to_sec(), 'REJECT', 'NON_FINITE',
                xc, yc, zc, msg.velocity.x, msg.velocity.y, msg.velocity.z,
                '', '', '',
                '', '', '', '', '', '',
                pose_w[0] if pose_w else '', pose_w[1] if pose_w else '', pose_w[2] if pose_w else '',
            ])
            self.diag_file.flush()
            return

        vision_age = (rospy.Time.now() - self.last_vision_time).to_sec()
        if self.last_vision_time.to_sec() == 0.0 or vision_age > self.vision_timeout:
            # Vision (FAST-LIO) is stale or never seen -- PX4's EKF has no aiding source and may
            # be free-integrating/diverging. Don't forward a "fresh" command built on that basis;
            # fall back to the existing safe-hold path instead (see timer_cb) until vision resumes.
            self.rejected_count += 1
            rospy.logwarn_throttle(
                1.0,
                f"[FlightEnvelopeGuard] REJECT [VISION_STALE]: /Fast_LIO/odometry age={vision_age:.2f}s "
                f"> {self.vision_timeout:.2f}s | holding last safe position"
            )
            self.pub_status.publish(f"REJECT: code=VISION_STALE | age={vision_age:.2f}s")
            self._diag_row([
                rospy.Time.now().to_sec(), 'REJECT', 'VISION_STALE',
                xc, yc, zc, msg.velocity.x, msg.velocity.y, msg.velocity.z,
                '', '', '',
                '', '', '', '', '', '',
                pose_w[0] if pose_w else '', pose_w[1] if pose_w else '', pose_w[2] if pose_w else '',
            ])
            self.diag_file.flush()
            return

        range_age = (rospy.Time.now() - self.last_range_time).to_sec()
        range_stale = self.last_range_time.to_sec() == 0.0 or range_age > self.range_timeout
        if range_stale and self._landing_descent_in_place(*self.camera_to_world(xc, yc, zc)):
            # The real TFmini drops readings below 0.10 m: a landing descent must not be blocked
            # (or turned into a climb by the fallback hold) by that.
            rospy.logwarn_throttle(
                1.0, f"[FlightEnvelopeGuard] range stale ({range_age:.2f}s) during landing: "
                     f"descent command allowed")
            range_stale = False
        if range_stale:
            # TFmini is PX4's sole height reference (EKF2_HGT_REF=2) -- if it stops updating,
            # PX4's own height estimate has nothing backing it up. Same fallback as VISION_STALE.
            self.rejected_count += 1
            rospy.logwarn_throttle(
                1.0,
                f"[FlightEnvelopeGuard] REJECT [RANGE_STALE]: /tfmini/range age={range_age:.2f}s "
                f"> {self.range_timeout:.2f}s | holding last safe position"
            )
            self.pub_status.publish(f"REJECT: code=RANGE_STALE | age={range_age:.2f}s")
            self._diag_row([
                rospy.Time.now().to_sec(), 'REJECT', 'RANGE_STALE',
                xc, yc, zc, msg.velocity.x, msg.velocity.y, msg.velocity.z,
                '', '', '',
                '', '', '', '', '', '',
                pose_w[0] if pose_w else '', pose_w[1] if pose_w else '', pose_w[2] if pose_w else '',
            ])
            self.diag_file.flush()
            return

        is_valid, code, reason, (xw, yw, zw) = self.validate_command(msg)

        if is_valid:
            self.accepted_count += 1
            target = PositionTarget()
            target.header.frame_id = "map"
            target.coordinate_frame = PositionTarget.FRAME_LOCAL_NED

            # pos + vel + acc (PX4 offboard accepts all three); only yaw rate is ignored.
            target.type_mask = PositionTarget.IGNORE_YAW_RATE

            # Clamp position in world frame (single source of truth)
            xw_clamped = min(max(xw, self.eff_xw_min), self.eff_xw_max)
            yw_clamped = min(max(yw, self.eff_yw_min), self.eff_yw_max)
            zw_clamped = min(max(zw, self._z_floor()), self.eff_zw_max)
            land_cap = self._landing_cap_z()
            if land_cap is not None:
                # Landing never climbs: not above the current pose, whatever the floor says.
                zw_clamped = min(zw_clamped, land_cap)

            # Horizontal setpoint step limiter -- see max_setpoint_step_m above. Only meaningful
            # once we have an actual current position to measure the step from; with none yet
            # (startup, before the first /mavros/local_position/pose) there is nothing to bound
            # against, so pass the boundary-clamped setpoint through unchanged, same as every
            # other pose_w-gated check in this file.
            if pose_w is not None:
                cur_xw, cur_yw, _ = pose_w
                (xw_clamped, yw_clamped), step_limited = limit_setpoint_step(
                    (cur_xw, cur_yw), (xw_clamped, yw_clamped), self.max_setpoint_step_m)
                if step_limited:
                    rospy.logwarn_throttle(
                        1.0,
                        f"[FlightEnvelopeGuard] setpoint step limited to "
                        f"{self.max_setpoint_step_m:.2f} m: requested world=({xw:.2f},{yw:.2f}) "
                        f"from current=({cur_xw:.2f},{cur_yw:.2f})"
                    )

            # Directional velocity clamping below works on world-frame velocities (rotation only,
            # no translation); they are formed here so the clearance guard can cap them first.
            vx_w = -msg.velocity.y
            vy_w = msg.velocity.x
            vz = msg.velocity.z
            ax_w = -msg.acceleration.y
            ay_w = msg.acceleration.x
            az = msg.acceleration.z
            boundary_yield = getattr(self, 'clearance_boundary_yield', False)
            if boundary_yield:
                # 2026-11-27 strike fix F1: FUEL's own feed-forward toward a world boundary is
                # clamped here, before the clearance filter, so that whatever still points toward
                # a boundary after it comes from the guard's push / brake (_boundary_yield_sides).
                vx_w, vy_w, ax_w, ay_w = self._boundary_ff_clamp(
                    xw_clamped, yw_clamped, vx_w, vy_w, ax_w, ay_w)

            # Body-frame clearance guard (P2): after the step limiter, before the velocity clamp.
            p_fuel = (xw_clamped, yw_clamped)
            xw_clamped, yw_clamped, vx_w, vy_w, ax_w, ay_w, clr_code = self._clearance_filter(
                pose_w, xw_clamped, yw_clamped, vx_w, vy_w, ax_w, ay_w)
            clr_code_raw = clr_code
            self.clr_code_last, self.clr_code_time = clr_code, rospy.Time.now()   # GCS feed only
            # 2026-11-17 smooth B: continuous sent position (PUSH passes at once).
            xw_clamped, yw_clamped = self._smooth_position(
                pose_w, p_fuel, (xw_clamped, yw_clamped), clr_code)
            if boundary_yield:
                # 2026-11-27 strike fix F1: the hard arena fence once more, last (a PUSH point
                # bypasses _smooth_position's own world-bounds backstop on the non-WS-2 path).
                xw_clamped = min(max(xw_clamped, self.eff_xw_min), self.eff_xw_max)
                yw_clamped = min(max(yw_clamped, self.eff_yw_min), self.eff_yw_max)
            if clr_code is None and self.clearance_state in ('NO_SCAN', 'STALE'):
                clr_code = 'CLEARANCE_' + self.clearance_state   # diag/status only, not a clamp
            if clr_code is not None:
                code = clr_code if code == "ACCEPT" else f"{code}+{clr_code}"

            # Inverse-transform clamped world position back to camera_init frame
            px_c, py_c, pz_c = self.world_to_camera(xw_clamped, yw_clamped, zw_clamped)

            target.position.x = px_c
            target.position.y = py_c
            target.position.z = pz_c
            if any(self.body_offset):
                bx, by, bz = self.body_offset
                cy, sy = math.cos(msg.yaw), math.sin(msg.yaw)
                target.position.x -= cy * bx - sy * by
                target.position.y -= sy * bx + cy * by
                target.position.z -= bz

            # Directional velocity clamping near world-frame boundary margins (2026-11-27 strike
            # fix F1: except the clearance push toward a side whose real wall is not close).
            vx_w, vy_w, ax_w, ay_w = self._boundary_ff_clamp(
                xw_clamped, yw_clamped, vx_w, vy_w, ax_w, ay_w,
                self._boundary_yield_sides(clr_code_raw))

            # Z velocity clamping near boundaries (world frame Z = camera Z + 0.1, no rotation)
            if self._z_floor() < self.eff_zw_min:
                pass                # Mission landing: descending through the floor is the point
            elif zw_clamped <= self.eff_zw_min + 0.3:
                vz = max(0.0, vz)   # Near floor: only allow upward velocity
                az = max(0.0, az)
            elif zw_clamped >= self.eff_zw_max - 0.3:
                vz = min(0.0, vz)   # Near ceiling: only allow downward velocity
                az = min(0.0, az)

            if land_cap is not None:
                vz = min(vz, 0.0)   # camera_init z is up: no upward feed-forward while landing
                az = min(az, 0.0)

            # Acceleration feed-forward: none while landing; otherwise bounded in magnitude
            # (applied last, after every other accel filter).
            if self.landing or land_cap is not None:
                ax_w = ay_w = az = 0.0
                target.type_mask |= (PositionTarget.IGNORE_AFX | PositionTarget.IGNORE_AFY |
                                     PositionTarget.IGNORE_AFZ)
            else:
                a_xy = math.hypot(ax_w, ay_w)
                if a_xy > self.max_accel_ff_xy:
                    k = self.max_accel_ff_xy / a_xy
                    ax_w, ay_w = ax_w * k, ay_w * k
                az = min(max(az, -self.max_accel_ff_z), self.max_accel_ff_z)
                # Clearance braking has its own cap (clearance_brake_acc_max) and is added after
                # the feed-forward cap, which would otherwise clip it.
                bax, bay = self.clearance_brake(ax_w, ay_w)      # from the post-cap accel
                ax_w += bax
                ay_w += bay
                # The brake must not push toward a world boundary: the directional accel clamp
                # (above, before the FF cap) is applied again to the sum (2026-11-27 strike fix
                # F1: except the push / brake toward a side whose real wall is not close).
                _, _, ax_w, ay_w = self._boundary_ff_clamp(
                    xw_clamped, yw_clamped, 0.0, 0.0, ax_w, ay_w,
                    self._boundary_yield_sides(clr_code_raw, (bax, bay)))

            # 2026-11-17 smooth B: rate-limit the horizontal feed-forward (not into walls, not on
            # a PUSH, not while landing), then the world-boundary directional clamp once more.
            vx_w, vy_w, ax_w, ay_w = self._limit_ff(vx_w, vy_w, ax_w, ay_w, clr_code_raw)
            vx_w, vy_w, ax_w, ay_w = self._boundary_ff_clamp(
                xw_clamped, yw_clamped, vx_w, vy_w, ax_w, ay_w,
                self._boundary_yield_sides(
                    clr_code_raw, (0.0, 0.0) if self.landing or land_cap is not None
                    else self.clr_brake_w))
            if self.landing or land_cap is not None:
                ax_w = ay_w = 0.0

            # Transform velocities back to camera_init frame
            target.velocity.x = vy_w
            target.velocity.y = -vx_w
            target.velocity.z = vz
            target.acceleration_or_force.x = ay_w
            target.acceleration_or_force.y = -ax_w
            target.acceleration_or_force.z = az

            target.yaw = self._slew_limit_yaw(msg.yaw)

            self.last_valid_command = target
            self.last_valid_pos_camera = (px_c, py_c, pz_c)
            self.last_valid_pos_world = (xw_clamped, yw_clamped, zw_clamped)
            self.last_valid_time = rospy.Time.now()
            self.stream_stopped = False

            # Publish each accepted command at once, with its velocity feed-forward (wall-strike
            # fix P1, 2026-11-12). timer_cb used to be the only publisher and re-sent the stored
            # target position-only, so PX4 flew a pure P position loop (~1/MPC_XY_P = 1.05 s lag,
            # 0.46-0.49 m at cruise) and overshot into walls. timer_cb now only fills gaps.
            target.header.stamp = self.last_valid_time
            self.pub_target.publish(target)

            rospy.loginfo_throttle(
                5.0,
                f"[FlightEnvelopeGuard] ACCEPT camera_init=({px_c:.2f},{py_c:.2f},{pz_c:.2f}) -> world=({xw_clamped:.2f},{yw_clamped:.2f},{zw_clamped:.2f})"
            )
            self.pub_status.publish(f"ACCEPT: code={code} | camera=({px_c:.2f},{py_c:.2f},{pz_c:.2f}) world=({xw_clamped:.2f},{yw_clamped:.2f},{zw_clamped:.2f})")

            self._diag_row([
                rospy.Time.now().to_sec(), 'ACCEPT', code,
                xc, yc, zc, msg.velocity.x, msg.velocity.y, msg.velocity.z,
                xw, yw, zw,
                px_c, py_c, pz_c, target.velocity.x, target.velocity.y, target.velocity.z,
                pose_w[0] if pose_w else '', pose_w[1] if pose_w else '', pose_w[2] if pose_w else '',
                target.acceleration_or_force.x, target.acceleration_or_force.y,
                target.acceleration_or_force.z,
            ], fuel_yaw=msg.yaw, sent_yaw=target.yaw)
        else:
            self.rejected_count += 1
            rospy.logwarn_throttle(
                1.0,
                f"[FlightEnvelopeGuard] REJECT [{code}]: {reason} | camera_init=({xc:.2f},{yc:.2f},{zc:.2f}) world=({xw:.2f},{yw:.2f},{zw:.2f}) | holding last safe position"
            )
            self.pub_status.publish(f"REJECT: code={code} | reason={reason}")

            self._diag_row([
                rospy.Time.now().to_sec(), 'REJECT', code,
                xc, yc, zc, msg.velocity.x, msg.velocity.y, msg.velocity.z,
                xw, yw, zw,
                '', '', '', '', '', '',
                pose_w[0] if pose_w else '', pose_w[1] if pose_w else '', pose_w[2] if pose_w else '',
            ])
        self.diag_file.flush()

    def _stop_streaming(self, now):
        """True when the guard should publish nothing so PX4's offboard-loss failsafe lands the
        vehicle. Only ever while armed AND in OFFBOARD AND after valid commands were seen:
        before that PX4 needs the stream to accept the OFFBOARD switch (AUTO.TAKEOFF, arm,
        OFFBOARD), and on the ground nothing must stop."""
        st = self.current_state
        # 2026-11-12: also require `connected`. On an FCU link drop mavros reports
        # connected=False, armed=False; that must not clear the latches mid-air.
        if st is not None and st.connected and not st.armed:
            # Disarmed: forget the previous flight so the next takeoff streams from the start.
            self.stream_stopped = False
            self.last_valid_time = rospy.Time(0)
            self.last_cmd_rx_time = rospy.Time(0)
            self.landing = False    # a latched /mission/landing must not cap the next flight
            self.mission_lost = False
            self.mission_lost_hold = None
            self.last_mission_hb = rospy.Time(0)   # re-arms on the next flight's first heartbeat
            return False
        if self.stream_stopped:
            return True
        if self._check_mission_lost(now):
            if (now - self.mission_lost_since).to_sec() > self.mission_lost_hold_s:
                rospy.logerr("[FlightEnvelopeGuard] MISSION_LOST: hold elapsed, streaming STOPPED "
                             "so PX4 offboard-loss failsafe lands the vehicle")
                self.stream_stopped = True
                return True
            return False
        if st is None or st.mode != 'OFFBOARD' or self.last_valid_time.to_sec() == 0.0:
            return False
        if self.cmd_owner != 'mission':
            # FUEL/traj_server legitimately goes silent for many seconds (before the first
            # bspline, during handover): only the mission tree's silence means it died.
            return False
        lost = False
        if self.cmd_loss_stream_stop_s > 0.0:
            ref = max(self.last_cmd_rx_time.to_sec(), self.offboard_since.to_sec())
            lost = (now.to_sec() - ref) > self.cmd_loss_stream_stop_s
        if self.landing and not lost and self.last_vision_time.to_sec() > 0.0:
            # Landing without vision: PX4 has no aiding either; let its own Land failsafe act.
            vis_age = (now - self.last_vision_time).to_sec()
            lost = vis_age > self.vision_timeout + self.landing_vision_stop_s
        if lost:
            rospy.logerr("[FlightEnvelopeGuard] no valid command (or vision lost while landing): "
                         "streaming STOPPED so PX4 offboard-loss failsafe lands the vehicle")
            self.stream_stopped = True
        return lost

    def timer_cb(self, event):
        now = rospy.Time.now()
        if self._stop_streaming(now):
            return
        target = PositionTarget()
        target.header.stamp = now
        target.header.frame_id = "map"
        target.coordinate_frame = PositionTarget.FRAME_LOCAL_NED

        if self.mission_lost and self.mission_lost_hold is not None:
            # Mission node dead: brake and hold the pose captured at the trip, zero velocity.
            target.type_mask = (
                PositionTarget.IGNORE_VX | PositionTarget.IGNORE_VY | PositionTarget.IGNORE_VZ |
                PositionTarget.IGNORE_AFX | PositionTarget.IGNORE_AFY | PositionTarget.IGNORE_AFZ |
                PositionTarget.IGNORE_YAW_RATE)
            (target.position.x, target.position.y, target.position.z,
             target.yaw) = self.mission_lost_hold
            self.pub_target.publish(target)
            return

        has_recent_valid = (
            self.last_valid_command is not None and
            (now - self.last_valid_time).to_sec() < 2.0
        )

        if has_recent_valid and (now - self.last_valid_time).to_sec() < self.ff_fresh_s:
            # fuel_cb already published this command (with velocity feed-forward) moments ago and
            # streams at the command rate; a position-only re-send now would override it.
            return

        if has_recent_valid:
            # Command stream gap: hold the last safe position with ZERO velocity and strict
            # position type_mask
            target.type_mask = (
                PositionTarget.IGNORE_VX |
                PositionTarget.IGNORE_VY |
                PositionTarget.IGNORE_VZ |
                PositionTarget.IGNORE_AFX |
                PositionTarget.IGNORE_AFY |
                PositionTarget.IGNORE_AFZ |
                PositionTarget.IGNORE_YAW_RATE
            )
            target.position = self.last_valid_command.position
            self._clearance_hold_adjust(target)
            target.velocity.x = 0.0
            target.velocity.y = 0.0
            target.velocity.z = 0.0
            target.yaw = self.last_valid_command.yaw
        else:
            # Fallback safe hover hold
            target.type_mask = (
                PositionTarget.IGNORE_VX |
                PositionTarget.IGNORE_VY |
                PositionTarget.IGNORE_VZ |
                PositionTarget.IGNORE_AFX |
                PositionTarget.IGNORE_AFY |
                PositionTarget.IGNORE_AFZ |
                PositionTarget.IGNORE_YAW_RATE
            )
            pose_w = self._current_pose_world()
            if pose_w is not None:
                # camera_init already -- see _current_pose_world()'s docstring.
                pose_xw, pose_yw, pose_zw = pose_w
                xw_c = min(max(pose_xw, self.eff_xw_min), self.eff_xw_max)
                yw_c = min(max(pose_yw, self.eff_yw_min), self.eff_yw_max)
                if self.landing:
                    # Never climb while landing (a rangefinder/vision dropout near the floor
                    # used to turn this hold into a climb to default_altitude). Hold the current
                    # height, or the last landing command if that is lower; the normal Z band
                    # does not apply.
                    zw_c = pose_zw
                    if self.last_valid_pos_world is not None:
                        zw_c = min(zw_c, self.last_valid_pos_world[2])
                    zw_c = max(zw_c, self.land_zw_min)
                else:
                    target_zw = max(pose_zw, self.default_altitude)
                    zw_c = min(max(target_zw, self.eff_zw_min), self.eff_zw_max)
                if not self.landing:
                    xw_c, yw_c = self._clearance_hold_xy(pose_w, xw_c, yw_c)
                eff_x, eff_y, eff_z = self.world_to_camera(xw_c, yw_c, zw_c)
                target.position.x = eff_x
                target.position.y = eff_y
                target.position.z = eff_z
                q = self.current_pose.pose.orientation
                _, _, yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])
                target.yaw = yaw
            else:
                target.position.x = 0.0
                target.position.y = 0.0
                target.position.z = min(max(self.default_altitude, self.eff_zw_min), self.eff_zw_max)
                target.yaw = 1.5708

            target.velocity.x = 0.0
            target.velocity.y = 0.0
            target.velocity.z = 0.0

        self.pub_target.publish(target)
        # 2026-11-17 smooth B (item 6): log hold publishes while armed (gap_hold = 1), so a batch
        # can measure how often PX4 flies a position-only hold between planner commands.
        st = self.current_state
        if st is not None and st.armed:
            pose_w = self._current_pose_world()
            self._diag_row([
                now.to_sec(), 'HOLD', 'GAP_HOLD' if has_recent_valid else 'FALLBACK_HOLD',
                '', '', '', '', '', '',
                '', '', '',
                target.position.x, target.position.y, target.position.z, 0.0, 0.0, 0.0,
                pose_w[0] if pose_w else '', pose_w[1] if pose_w else '', pose_w[2] if pose_w else '',
            ], sent_yaw=target.yaw, gap_hold=1)


if __name__ == '__main__':
    try:
        node = FlightEnvelopeGuard()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
