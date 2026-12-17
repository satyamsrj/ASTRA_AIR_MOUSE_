#!/usr/bin/env python3
"""nidar_mission_bt: behavior-tree mission manager (BT implementation doc §6, Phases 2-3).

Two modes, chosen by nidar_mission.launch (arg mission_engine) through ~shadow:

  * shadow (Phase 2, mission_engine:=edm): the EDM (mission_manager.py) flies; the tree ticks
    beside it at nidar.mission_bt.tick_hz, commands nothing, and compares its phase with
    /edm/mission_state (per transition and per tick). Summary -> ~/.ros/mission_bt/.
  * active (Phase 3, mission_engine:=bt): the EDM is not started; the tree flies the mission at
    nidar.mission_bt.active_tick_hz (20 Hz, the EDM's rate) through the same interfaces the EDM
    used: /planning/pos_cmd (validated by flight_envelope_guard), /waypoint_generator/waypoints
    (FUEL start), /mission/stop_exploration (FUEL stop), /mavros/set_mode (AUTO.LAND). For the
    GCS it publishes /edm/mission_state and logs transitions as "[EDM] State Transition: ...",
    the strings gcs_ros_bridge.py and test_takeoff.sh already match.

Arming, OFFBOARD and the climb command stay in test_takeoff.sh in Phase 3a (doc §9 3b moves them).
"""
import json
import math
import os
import threading
import time
import traceback
from collections import deque

import rospkg
import rospy
from geometry_msgs.msg import PointStamped, PoseStamped, TwistWithCovarianceStamped
from mavros_msgs.msg import State, ExtendedState, RCIn
from mavros_msgs.srv import SetMode
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from quadrotor_msgs.msg import PositionCommand
from tf2_msgs.msg import TFMessage
from sensor_msgs.msg import BatteryState, PointCloud2, Range
from std_msgs.msg import Bool, Float32, Float64, Float64MultiArray, Int32, String
from tf.transformations import euler_from_quaternion

from nidar_mission_bt import params as params_mod
from nidar_mission_bt.behaviours import MissionContext, NullOutputs
from nidar_mission_bt.cache import StateCache, PILOT_MODES
from nidar_mission_bt.logic import command_owner, TickGuard
from nidar_mission_bt.motion import Motion
from nidar_mission_bt.tree import build, active_leaf

PHASES = ('TAKEOFF', 'ENTRY_SEARCH', 'ENTRY_CONFIRMATION', 'EXPLORATION', 'RETURN',
          'DESCEND', 'LAND')
ENTRY_PHASES = ('IDLE', 'TAKEOFF', 'ENTRY_SEARCH', 'ENTRY_CONFIRMATION')


class _PlanRequest(object):
    """One /planning/plan_home call in flight (ActiveOutputs.plan_home)."""

    def __init__(self):
        self.result = None
        self.error = None
        self.done = False
        self.t0 = time.time()


class ActiveOutputs(NullOutputs):
    """Phase 3: the commands, sent the way the EDM sent them, without blocking a tick."""

    def __init__(self, node):
        super(ActiveOutputs, self).__init__()
        self.node = node
        self.pub_cmd = rospy.Publisher('/planning/pos_cmd', PositionCommand, queue_size=10)
        self.pub_trigger = rospy.Publisher('/waypoint_generator/waypoints', Path, queue_size=1)
        self.pub_stop = rospy.Publisher('/mission/stop_exploration', Bool, queue_size=1,
                                        latch=True)
        self.pub_revive = rospy.Publisher('/mission/revive_retired', Float64, queue_size=1)
        self.pub_trap = rospy.Publisher('/mission/trap_region', PointStamped, queue_size=5)
        self.set_mode = rospy.ServiceProxy('/mavros/set_mode', SetMode)
        self.trigger_left = 0
        self.trigger_msg = None
        self.stop_sent = False
        self.land_thread = None
        self.land_accepted = False
        self.land_last_try = -1e9
        self.land_wanted = False

    def _pilot(self, what):
        """A pilot flying (MANUAL/POSCTL/...) wins: autonomy changes no mode and disarms nothing."""
        if not self.node.c.pilot_latched:
            return False
        if not getattr(self, '_pilot_logged', False):
            self._pilot_logged = True
            rospy.logwarn("[BT] pilot has control: autonomy will not change mode or disarm "
                          "(ignored: %s)", what)
        return True

    def _blocked(self, what):
        """True when the autonomy must not change mode or disarm: a latched pilot, or RC present
        while the mode is one the autonomy does not own (not OFFBOARD / AUTO.LAND): the pilot
        has just changed it and the latch has not caught up yet."""
        if self._pilot(what):
            return True
        c = self.node.c
        owned = c.touched_down or not (c.mode in PILOT_MODES or (
            c.offboard_seen and c.mode not in ('OFFBOARD', 'AUTO.LAND')))
        if owned or not c.rc_present():
            self._mode_logged = False
            return False
        if not getattr(self, '_mode_logged', False):
            self._mode_logged = True
            rospy.logwarn("[BT] RC present and mode %s is not autonomy-owned: refusing %s",
                          c.mode, what)
        return True

    def pos_cmd(self, c):
        m = PositionCommand()
        m.header.stamp = rospy.Time.now()
        m.header.frame_id = 'camera_init'
        m.position.x, m.position.y, m.position.z = c['x'], c['y'], c['z']
        m.velocity.x, m.velocity.y, m.velocity.z = c['vx'], c['vy'], 0.0
        m.yaw = c['yaw']
        m.yaw_dot = 0.0
        m.trajectory_id = c['traj']
        self.pub_cmd.publish(m)

    def fuel_subscribers(self):
        return self.pub_trigger.get_num_connections()

    def plan_home(self, start, goal, service, wait_s, z=None, tolerance=0.0):
        """/planning/plan_home (FUEL's map A*) from a background thread: the tick only polls the
        returned request's .done / .result (list of (x, y) in camera_init, None = no route) /
        .error, so a slow or missing service never stalls the tick or the heartbeat."""
        prev = getattr(self, '_plan_req', None)
        if prev is not None and not prev.done:
            rospy.logwarn("[BT] /planning/plan_home: the previous request is still outstanding "
                          "(%.1f s); sending a new one", time.time() - prev.t0)
        req = self._plan_req = _PlanRequest()

        def run():
            try:
                from nav_msgs.srv import GetPlan
                rospy.wait_for_service(service, timeout=wait_s)
                a, b = PoseStamped(), PoseStamped()
                a.header.frame_id = b.header.frame_id = 'camera_init'
                a.header.stamp = b.header.stamp = rospy.Time.now()
                a.pose.position.x, a.pose.position.y = start
                b.pose.position.x, b.pose.position.y = goal
                if z is not None:               # the flight height: the service plans there
                    a.pose.position.z = b.pose.position.z = z
                a.pose.orientation.w = b.pose.orientation.w = 1.0
                r = rospy.ServiceProxy(service, GetPlan)(start=a, goal=b, tolerance=tolerance)
                pts = [(p.pose.position.x, p.pose.position.y) for p in r.plan.poses]
                req.result = pts or None
                if not pts:
                    req.error = 'empty plan'
            except Exception as e:              # missing service, call failure, shutdown
                req.error = '%s: %s' % (type(e).__name__, e)
            req.done = True

        threading.Thread(target=run, name='plan_home', daemon=True).start()
        return req

    def fuel_trigger(self):
        """EDM trigger_fuel_exploration: a one-pose Path, sent 15 times 50 ms apart (the EDM did
        this with rospy.sleep inside its loop, freezing it for 0.75 s; here a timer sends it)."""
        if self.trigger_msg is not None:
            return
        self._note('fuel_trigger')
        c, p = self.node.c, self.node.p
        path = Path()
        path.header.frame_id = 'camera_init'
        path.header.stamp = rospy.Time.now()
        ps = PoseStamped()
        ps.header = path.header
        ps.pose.position.x = c.pose[0] if c.pose else 0.0
        ps.pose.position.y = c.pose[1] if c.pose else 0.0
        ps.pose.position.z = p.cruise_z_camera_init
        ps.pose.orientation.w = 1.0
        path.poses.append(ps)
        self.trigger_msg = path
        self.trigger_left = 15
        rospy.loginfo("[EDM] ENTRY CONFIRMED! Publishing waypoint path trigger to enable FUEL "
                      "Exploration... (BT)")

    def stop_exploration(self):
        if self.stop_sent:
            return
        self.stop_sent = True
        self._note('stop_exploration')
        rospy.logwarn("[EDM] asking FUEL to stop exploring (BT).")
        self.pub_stop.publish(Bool(data=True))

    def cut_vision(self):
        """Stop relay_odometry passing FAST-LIO's pose to PX4 (latched, rest of the flight)."""
        if self._pilot('cut_vision'):
            return
        self._note('cut_vision')
        self.node.pub_vision_cut.publish(Bool(data=True))

    def height_fault(self):
        """Latched once per flight (the height band rule latches its safety reason)."""
        self._note('height_fault')
        self.node.pub_height_fault.publish(Bool(data=True))

    def landing_mode(self):
        """Tell the guard the mission is landing in OFFBOARD (it lowers its Z floor; latched)."""
        self._note('landing_mode')
        self.node.pub_landing.publish(Bool(data=True))

    def request_disarm(self):
        """Disarm on the ground if PX4 has not done it itself (non-blocking). Forced (param2 21196):
        PX4 refuses a plain disarm while its land detector says IN_AIR, which it can keep saying on
        the ground in OFFBOARD (verify trial 1, 2026-10-22). The tree only asks once the vehicle has
        settled at the floor command (ExecuteFailsafe)."""
        if self._blocked('request_disarm'):
            return
        self._note('request_disarm')

        def call():
            try:
                from mavros_msgs.srv import CommandLong
                rospy.wait_for_service('/mavros/cmd/command', timeout=2.0)
                if self._blocked('request_disarm'):     # the pilot may have acted meanwhile
                    return
                r = rospy.ServiceProxy('/mavros/cmd/command', CommandLong)(
                    broadcast=False, command=400, confirmation=0, param1=0.0, param2=21196.0,
                    param3=0.0, param4=0.0, param5=0.0, param6=0.0, param7=0.0)
                rospy.logwarn("[BT] disarm on the ground: %s", 'accepted' if r.success else 'refused')
            except Exception as e:
                rospy.logerr("[BT] disarm failed: %s", e)
        import threading
        threading.Thread(target=call, daemon=True).start()

    def request_land(self):
        if self._blocked('request_land'):
            self.land_wanted = False
            return
        if not self.land_wanted:
            self._note('request_land')
        self._mark_land()
        self.land_wanted = True

    def rearm_trigger(self):
        self._note('rearm_trigger')
        self.trigger_msg = None
        self.trigger_left = 0

    def revive_retired(self, lookback_s=0.0):
        """29 Nov: FUEL revives the clusters it retired (lookback_s <= 0: all of them)."""
        self._note('revive_retired')
        rospy.logwarn("[BT] asking FUEL to revive its retired clusters (lookback %.0f s).",
                      lookback_s)
        self.pub_revive.publish(Float64(data=float(lookback_s)))

    def mark_trap(self, x, y, z):
        """4 Dec 2026: FUEL bans viewpoints around (x, y) (/mission/trap_region, camera_init)."""
        self._note('mark_trap')
        m = PointStamped()
        m.header.stamp = rospy.Time.now()
        m.header.frame_id = 'camera_init'
        m.point.x, m.point.y, m.point.z = float(x), float(y), float(z)
        rospy.logwarn("[BT] trap region (%.2f, %.2f) sent to FUEL.", x, y)
        self.pub_trap.publish(m)

    def restart_planner(self):
        """Shut down FUEL's traj_server; roslaunch respawns it (nidar_fuel_upstream.launch). A
        respawned exploration_node numbers trajectories from 1 again and the old traj_server
        would drop them as out of order. Off the tick thread: the master call can block."""
        self._note('restart_planner')

        def kill():
            try:
                import rosnode
                ok, bad = rosnode.kill_nodes(['/traj_server'])
                rospy.logwarn("[BT] FUEL recovery: traj_server shutdown %s.",
                              'requested' if ok else 'FAILED (%s)' % bad)
            except Exception as e:                      # noqa: BLE001 - logged, recovery times out
                rospy.logerr("[BT] FUEL recovery: could not restart traj_server: %s", e)
        threading.Thread(target=kill, daemon=True).start()

    def service(self):
        """Called once per tick (20 Hz active, the EDM's 50 ms burst spacing). No timer of its
        own: in SITL every rospy timer thread wakes on each /clock message."""
        if self.trigger_left > 0:
            self.pub_trigger.publish(self.trigger_msg)
            self.trigger_left -= 1
            if self.trigger_left == 0:
                rospy.loginfo("[EDM] FUEL Trigger Published Successfully! (BT)")
        if self._blocked('set_mode') if self.land_wanted else False:
            self.land_wanted = False
        if self.land_wanted and not self.land_accepted:
            busy = self.land_thread is not None and self.land_thread.is_alive()
            now = time.time()
            if not busy and now - self.land_last_try >= 1.0:
                self.land_last_try = now
                self.land_thread = threading.Thread(target=self._land_call, daemon=True)
                self.land_thread.start()

    def _land_call(self):
        try:
            self.set_mode.wait_for_service(timeout=5.0)
            if self._blocked('set_mode'):               # re-check right before the call
                self.land_wanted = False
                return
            if self.set_mode(custom_mode='AUTO.LAND').mode_sent:
                self.land_accepted = True
                rospy.logwarn("[EDM] LAND: AUTO.LAND accepted; waiting for touchdown. (BT)")
            else:
                rospy.logerr("[EDM] LAND: PX4 rejected AUTO.LAND; will retry. (BT)")
        except Exception as exc:
            rospy.logerr("[EDM] LAND: set_mode failed (%s); will retry. (BT)", exc)


class MissionBTNode(object):
    HEARTBEAT_PERIOD_S = 0.2            # /mission/bt_heartbeat, 5 Hz (active mode)
    TICK_WINDOW = 20000                 # tick-time samples kept for the p95 (~33 min at 10 Hz)

    def __init__(self):
        rospy.init_node('mission_bt')
        self.p = params_mod.load(rospy.get_param)
        self.c = StateCache(self.p)
        self.active = not self.p.shadow
        self.detector = None
        self.sub_cloud = None
        motion = Motion(self.p, self.p.entry) if self.active else None
        outputs = ActiveOutputs(self) if self.active else None
        self.ctx = MissionContext(self.p, self.c, outputs, motion, self.entry_gap)
        self.tree = build(self.ctx)

        S = rospy.Subscriber
        S('/mavros/local_position/pose', PoseStamped, self.pose_cb, queue_size=1)
        S('/mavros/state', State, lambda m: self.c.on_state(self.t(), m.armed, m.mode), queue_size=1)
        S('/mavros/extended_state', ExtendedState,
          lambda m: self.c.on_extended_state(self.t(), m.landed_state), queue_size=1)
        S('/mavros/rc/in', RCIn, lambda m: self.c.on_rc(self.t(), any(ch not in (0, 65535) for ch in m.channels),
                                 m.rssi),
          queue_size=1)
        S('/mavros/battery', BatteryState, lambda m: self.c.on_battery(self.t(), m.voltage),
          queue_size=1)
        S('/localization/healthy', Bool, lambda m: self.c.on_healthy(self.t(), m.data),
          queue_size=1)
        S('/Fast_LIO/odometry', Odometry, self.odom_cb, queue_size=1)
        S('/exploration_completed', Bool, lambda m: self.c.on_completed(self.t(), m.data),
          queue_size=1)
        S('/exploration/stuck', Bool, lambda m: self.c.on_fuel_stuck(self.t(), m.data),
          queue_size=1)
        S('/exploration/stuck_clear', Bool,
          lambda m: self.c.on_fuel_stuck_clear(self.t(), m.data), queue_size=1)
        S('/exploration/retired_count', Int32,
          lambda m: self.c.on_retired_count(self.t(), m.data), queue_size=1)
        cs = self.p.camera_search
        if cs['enabled'] and self.active:
            # Camera sweep (CameraSweep leaf): the tracker's JSON Strings, parsed in the cache.
            S(cs['status_topic'], String,
              lambda m: self.c.on_cam_status(self.t(), m.data, cs['frame']), queue_size=1)
            S(cs['goals_topic'], String,
              lambda m: self.c.on_cam_goals(self.t(), m.data, cs['frame']), queue_size=1)
        S('/Fast_LIO/match_frac', Float32, lambda m: self.c.on_match_frac(self.t(), m.data),
          queue_size=5)
        S('/waypoint_generator/waypoints', Path, lambda m: self.c.on_fuel_trigger(self.t()),
          queue_size=1)
        S('/sdf_map/coverage', Float64MultiArray, lambda m: self.c.on_coverage(self.t(), m.data),
          queue_size=1)
        S('/sdf_map/health', String, lambda m: self.c.on_map_health(self.t(), m.data),
          queue_size=1)
        S('/mission/abort', Bool, lambda m: self.c.on_abort(self.t(), m.data), queue_size=1)
        S('/tfmini/range', Range, lambda m: self.c.on_range(self.t(), m.range), queue_size=5)
        # Optical flow (nidar_slam flow_velocity.py), for the FAST-LIO cross-check. Silent when
        # nidar.flow_sensor is disabled, and the check then abstains.
        S(rospy.get_param('/nidar/flow_sensor/velocity_topic', '/flow/velocity'),
          TwistWithCovarianceStamped,
          lambda m: self.c.on_flow(self.t(), m.twist.twist.linear.x, m.twist.twist.linear.y,
                                    math.sqrt(max(m.twist.covariance[0], 0.0))),
          queue_size=5)
        if self.active:
            # The EDM's own LiDAR gap detector, imported (not copied) so the door refinement is
            # the tested code; fed only during TAKEOFF/ENTRY (Phase 1 rule).
            self.detector = self._load_detector()
            self.sub_cloud = S('/cloud_registered', PointCloud2, self.cloud_cb, queue_size=1)
            # Live wall map for the return leg's stuck back-off (walls in camera_init). The grid
            # arrives raw (AnyMsg: no per-message deserialisation) and is only decoded and
            # transformed when a stuck check asks for the walls. /map_2d's frame reaches
            # camera_init through static transforms only, so /tf_static is all that is read.
            import tf2_ros
            self.tf_buf = tf2_ros.Buffer()
            S('/tf_static', TFMessage, self.tf_static_cb, queue_size=10)
            S('/map_2d', rospy.AnyMsg, self.map_cb, queue_size=1, buff_size=2 ** 22)
            self.pub_edm_state = rospy.Publisher('/edm/mission_state', String, queue_size=5)
            self.pub_conf = rospy.Publisher('/edm/confidence_score', Float64, queue_size=5)
            # Command lease for flight_envelope_guard (active mode only: in shadow the EDM flies).
            self.pub_owner = rospy.Publisher('/mission/cmd_owner', String, queue_size=1, latch=True)
            self.pub_vision_cut = rospy.Publisher('/mission/vision_cut', Bool, queue_size=1,
                                                  latch=True)
            self.pub_landing = rospy.Publisher('/mission/landing', Bool, queue_size=1, latch=True)
            # Liveness for flight_envelope_guard (fault test M): it stops and lands the vehicle
            # when this stops while airborne. Published from tick() so a hung tick stops it too.
            # Active mode only: in shadow the EDM flies and this node's death must not land it.
            self.pub_heartbeat = rospy.Publisher('/mission/bt_heartbeat', Bool, queue_size=1)
            # Height band tripped: relay_odometry switches PX4's height to the rangefinder.
            self.pub_height_fault = rospy.Publisher('/localization/height_fault', Bool, queue_size=1,
                                                    latch=True)
            self.owner = None
        else:
            S('/edm/mission_state', String, self.edm_cb, queue_size=5)

        self.last_heartbeat = -1e9
        self.pub_phase = rospy.Publisher('/mission/bt_phase', String, queue_size=1, latch=True)
        self.pub_status = rospy.Publisher('/mission/bt_status', String, queue_size=1)

        self.tick_guard = TickGuard(self.p.tick_fail_max)
        self.phase = None
        self.bt_enter = {}
        self.edm_enter = {}
        self.agree = [0, 0]
        # Last TICK_WINDOW tick durations for the p95; mean and max are exact over the run.
        self.tick_ms = deque(maxlen=self.TICK_WINDOW)
        self.tick_n = 0
        self.tick_sum = 0.0
        self.tick_max = 0.0
        self.cpu0 = (time.process_time(), time.time())
        self.last_status = -1e9
        self.summary_done = False
        self.last_report = None
        # One timer for everything periodic (tick, output service, 30 s report).
        rospy.Timer(rospy.Duration(1.0 / self.p.tick_hz), self.tick)
        rospy.on_shutdown(self.summary)
        rospy.loginfo("[BT] mission_bt up in %s mode: %.0f Hz tick, door line x=%s, "
                      "cruise z=%.2f, clock %.0f s (reserve %.0f s).",
                      'ACTIVE (flying the mission)' if self.active else 'SHADOW',
                      self.p.tick_hz, self.p.entry_line_camera_x, self.p.cruise_z_camera_init,
                      self.p.clock_limit_s, self.p.clock_return_margin_s)

    @staticmethod
    def t():
        return rospy.Time.now().to_sec()

    @staticmethod
    def _load_detector():
        import importlib.util
        path = os.path.join(rospkg.RosPack().get_path('nidar_mission'), 'scripts',
                            'mission_manager.py')
        spec = importlib.util.spec_from_file_location('nidar_edm', path)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)          # defines classes only; main is __name__-guarded
        return mod.MultiCueEntryDetector()

    # -- inputs -------------------------------------------------------------------------------
    def pose_cb(self, m):
        q = m.pose.orientation
        roll, pitch, yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])
        tilt = math.degrees(max(abs(roll), abs(pitch)))
        p = m.pose.position
        if self.c.on_pose(self.t(), p.x, p.y, p.z, yaw, tilt) and self.ctx.motion is not None:
            rospy.logwarn("[EDM] Estimator position reset of %.2f m detected; freezing the "
                          "approach for %.1fs and re-seeding the setpoint. (BT)",
                          self.c.last_jump_size, self.p.settle_time)
            self.ctx.motion.on_jump(p.x, p.y)

    def odom_cb(self, m):
        q, pos = m.pose.pose.orientation, m.pose.pose.position
        if not all(math.isfinite(v) for v in (pos.x, pos.y, pos.z, q.x, q.y, q.z, q.w)):
            self.c.on_odom_nonfinite(self.t())      # 2026-11-22: NaN pose = localisation lost
            rospy.logerr_throttle(2.0, "[BT] FAST-LIO odometry is non-finite (NaN/inf pose); "
                                  "treated as localisation lost (%d msgs)" % self.c.odom_nonfinite_n)
            return
        _, _, yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])
        self.c.on_odom(self.t(), pos.x, pos.y, yaw, m.header.stamp.to_sec())
        if self.detector is not None and self.sub_cloud is not None:
            self.detector.update_odometry(m)

    def tf_static_cb(self, m):
        for t in m.transforms:
            self.tf_buf.set_transform_static(t, 'tf_static')

    def map_cb(self, m):
        """Keep the latest raw /map_2d; decoded on demand by StateCache.wall_push."""
        self.c.on_map_lazy(self.t(), lambda: self.map_points(m._buff))

    def map_points(self, buff):
        """Occupied /map_2d cells -> camera_init (x, y) points for the stuck back-off, or None
        while the TF is missing."""
        import numpy as np
        m = OccupancyGrid()
        m.deserialize(buff)
        try:
            tr = self.tf_buf.lookup_transform('camera_init', m.header.frame_id, rospy.Time(0))
        except Exception as e:
            rospy.logwarn_throttle(30.0, '[BT] /map_2d: no TF %s -> camera_init (%s)',
                                   m.header.frame_id, e)
            return None
        g = np.asarray(m.data, dtype=np.int8).reshape(m.info.height, m.info.width)
        iy, ix = np.nonzero(g >= 50)
        r = m.info.resolution
        mx = m.info.origin.position.x + (ix + 0.5) * r
        my = m.info.origin.position.y + (iy + 0.5) * r
        q, t = tr.transform.rotation, tr.transform.translation
        _, _, yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])
        c, sn = np.cos(yaw), np.sin(yaw)
        px = c * mx - sn * my + t.x
        py = sn * mx + c * my + t.y
        return list(zip(px.tolist(), py.tolist()))

    def cloud_cb(self, m):
        if self.c.pose is not None and self.c.yaw is not None:
            import numpy as np
            self.detector.process_point_cloud(m, np.array(self.c.pose), self.c.yaw)

    def entry_gap(self):
        d = self.detector
        if d is not None and d.opening_detected and d.detected_opening_pos is not None:
            return d.detected_opening_pos[0], d.detected_opening_pos[1]
        return None

    def edm_cb(self, m):
        s = m.data
        if s != self.c.edm_state and s in PHASES and s not in self.edm_enter:
            self.edm_enter[s] = self.t()
            self.compare(s)
        self.c.edm_state = s

    # -- tick -------------------------------------------------------------------------------------
    def tick(self, _evt):
        w0 = time.perf_counter()
        self.c.now = self.t()
        out = self.ctx.out
        self.c.update_pilot(self.ctx.pad_z, self.ctx.mode_land_requested or
                            getattr(out, 'land_wanted', False) or getattr(out, 'land_accepted', False))
        try:
            self.tree.root.tick_once()  # BehaviourTree.tick() would also walk the tree for visitors
            self.tick_guard.ok()
        except Exception as e:          # noqa: BLE001 - a bug in one leaf must not kill the node
            rospy.logerr("[BT] tick exception %d: %s\n%s", self.tick_guard.fails + 1, e,
                         traceback.format_exc())
            if self.tick_guard.failed(self.c.armed) and self.active:
                rospy.logerr("[BT] %d tick exceptions in a row while armed: requesting AUTO.LAND",
                             self.tick_guard.fails)
                self.ctx.out.request_land()
        ms = (time.perf_counter() - w0) * 1e3
        self.tick_ms.append(ms)
        self.tick_n += 1
        self.tick_sum += ms
        if ms > self.tick_max:
            self.tick_max = ms

        for t, text in self.ctx.notes:
            rospy.loginfo("[BT] %s", text)
        del self.ctx.notes[:]

        for t, ph in self.ctx.phase_events:      # every phase entered, even within one tick
            if self.active:
                rospy.loginfo("[EDM] State Transition: %s ---> %s (BT %s)", self.phase, ph,
                              active_leaf(self.tree))
            else:
                rospy.loginfo("[BT] phase %s -> %s (%s)", self.phase, ph, active_leaf(self.tree))
            self.phase = ph
            self.pub_phase.publish(String(data=ph))
            if ph in PHASES and ph not in self.bt_enter:
                self.bt_enter[ph] = t
                self.compare(ph)
        del self.ctx.phase_events[:]
        ph = self.ctx.phase

        if self.active:
            owner = command_owner(ph, self.ctx.fuel_recovering, self.ctx.relocalising,
                                  self.ctx.unsticking, self.ctx.sweeping)
            if owner != self.owner:
                self.owner = owner
                self.pub_owner.publish(String(data=owner))
                rospy.loginfo("[BT] command lease -> %s (phase %s)", owner, ph)
            self.pub_edm_state.publish(String(data=ph if ph in PHASES else 'TAKEOFF'))
            if self.detector is not None:
                if self.sub_cloud is not None:
                    conf, _, _ = self.detector.evaluate_confidence()
                    self.pub_conf.publish(Float64(data=conf))
                    if ph not in ENTRY_PHASES:
                        self.sub_cloud.unregister()       # entry over: no more cloud work
                        self.sub_cloud = None
                        rospy.loginfo("[BT] entry phase over: /cloud_registered unsubscribed.")
        elif self.c.edm_state in PHASES and ph in PHASES:
            self.agree[1] += 1
            self.agree[0] += int(self.c.edm_state == ph)

        if self.active:
            self.ctx.out.service()
            if self.c.now - self.last_heartbeat >= self.HEARTBEAT_PERIOD_S:
                self.last_heartbeat = self.c.now
                self.pub_heartbeat.publish(Bool(data=True))
        if self.last_report is None:
            self.last_report = self.c.now
        elif self.c.now - self.last_report >= 30.0:
            self.last_report = self.c.now
            self.report()
        if self.c.now - self.last_status >= 1.0 / self.p.status_hz:
            self.last_status = self.c.now
            self.pub_status.publish(String(data=json.dumps(self.status())))
        if self.ctx.complete and not self.summary_done:
            if self.active:
                rospy.logwarn("[EDM] LAND: touchdown confirmed (on ground, disarmed). "
                              "Mission complete. (BT)")
            self.summary()

    # -- comparison and reporting -------------------------------------------------------------
    def compare(self, s):
        if s in self.bt_enter and s in self.edm_enter:
            rospy.loginfo("[BT-SHADOW] %-18s edm %.2f  bt %.2f  bt-edm %+.2f s", s,
                          self.edm_enter[s], self.bt_enter[s], self.bt_enter[s] - self.edm_enter[s])

    def tick_stats(self):
        if not self.tick_n:
            return 0.0, 0.0, 0.0
        v = sorted(self.tick_ms)
        return self.tick_sum / self.tick_n, v[int(0.95 * (len(v) - 1))], self.tick_max

    def status(self):
        mean, p95, mx = self.tick_stats()
        c = self.c
        return {
            't': round(c.now, 2), 'mode': 'active' if self.active else 'shadow',
            'phase': self.ctx.phase, 'active': active_leaf(self.tree), 'edm_state': c.edm_state,
            'agree_pct': round(100.0 * self.agree[0] / self.agree[1], 1) if self.agree[1] else None,
            'return_reason': self.ctx.return_reason, 'safety_reason': self.ctx.safety_reason,
            'fuel_recovering': self.ctx.fuel_recovering, 'fuel_restarts': self.ctx.fuel_restarts,
            'crumbs': len(self.ctx.crumbs.crumbs),
            'odom_age_s': None if c.odom_t is None else round(c.now - c.odom_t, 2),
            'lio_flow_err': round(c.lio_flow_err, 2), 'slip_err': round(c.slip_err, 2),
            'relocalising': self.ctx.relocalising, 'slip_trips': self.ctx.slip_trips, 'starve_trips': self.ctx.starve_trips,
            'drift_est': [round(v, 3) for v in c.drift_est()], 'drift_win_err': round(c.drift_win_err, 2),
            'drift_thr': round(c.drift_threshold(), 2), 'dwell_trips': self.ctx.dwell_trips,
            'pad_xy': self.ctx.pad_xy, 'pad_lio': self.ctx.pad_lio,
            'unsticking': self.ctx.unsticking, 'unsticks': self.ctx.unsticks,
            'fuel_stuck': self.c.fuel_stuck, 'fuel_stuck_clear': self.c.fuel_stuck_clear,
            'sweeping': self.ctx.sweeping, 'sweep_goals': self.ctx.sweep_goals,
            'sweep_end': self.ctx.sweep_end_reason,
            'stuck_backoffs': self.ctx.stuck_backoffs,
            'tick_ms': {'mean': round(mean, 3), 'p95': round(p95, 3), 'max': round(mx, 3)},
            'commands': self.ctx.out.would[-5:],
        }

    def report(self):
        mean, p95, mx = self.tick_stats()
        cpu = 100.0 * (time.process_time() - self.cpu0[0]) / max(1e-6, time.time() - self.cpu0[1])
        self.cpu0 = (time.process_time(), time.time())
        rospy.loginfo("[BT] mode=%s phase=%s edm=%s agree=%s tick mean %.2f p95 %.2f max %.2f ms, "
                      "cpu %.1f%%", 'active' if self.active else 'shadow', self.ctx.phase,
                      self.c.edm_state,
                      ('%.1f%%' % (100.0 * self.agree[0] / self.agree[1])) if self.agree[1] else '-',
                      mean, p95, mx, cpu)

    def summary(self):
        if self.summary_done:
            return
        self.summary_done = True
        mean, p95, mx = self.tick_stats()
        rows = {s: {'edm': self.edm_enter.get(s), 'bt': self.bt_enter.get(s),
                    'delta_s': (round(self.bt_enter[s] - self.edm_enter[s], 2)
                                if s in self.bt_enter and s in self.edm_enter else None)}
                for s in PHASES}
        out = {'mode': 'active' if self.active else 'shadow', 'transitions': rows,
               'agree_ticks': self.agree, 'return_reason': self.ctx.return_reason,
               'safety_reason': self.ctx.safety_reason, 'commands': self.ctx.out.would,
               'fuel_restarts': self.ctx.fuel_restarts,
               'fuel_recovery_failed': self.ctx.fuel_recovery_failed,
               'tick_ms': {'mean': mean, 'p95': p95, 'max': mx}, 'n_ticks': self.tick_n}
        rospy.loginfo("[BT-SUMMARY] %s", json.dumps(out))
        try:
            d = os.path.expanduser('~/.ros/mission_bt')
            os.makedirs(d, exist_ok=True)
            with open(os.path.join(d, '%s_%d.json' % (out['mode'], int(time.time()))), 'w') as f:
                json.dump(out, f, indent=1)
        except OSError:
            pass


if __name__ == '__main__':
    MissionBTNode()
    rospy.spin()
