"""StateCache: the latest value of every input, with its receive time.

ROS callbacks only call the `on_*` methods (O(1), no computation beyond what must happen per
message, e.g. the estimator-jump test the EDM does in pose_cb). Behaviours read the cache.
Times are passed in by the caller (ROS time in the node, plain floats in tests).
"""
import json
import collections
import math
from collections import deque

FLOOR_WINDOW_S = 2.0
RANGE_MIN = 0.03    # m: the real MTF-01P reads 0.06 m on the floor; the node's range_min filters first


PILOT_MODES = frozenset(('MANUAL', 'STABILIZED', 'ALTCTL', 'POSCTL', 'ACRO', 'RATTITUDE'))


class StateCache(object):
    def __init__(self, params):
        self.p = params
        self.now = 0.0
        # pose (/mavros/local_position/pose, camera_init)
        self.pose = None              # (x, y, z)
        self.yaw = None
        self.pose_t = None
        self.tilt_deg = None          # from the pose's roll and pitch
        self.range = None             # raw /tfmini/range, m (in band only)
        self.range_t = None
        self.range_pose_z = None      # pose z when the last range sample arrived
        self.range_const_since = None  # since when on_range keeps delivering the exact same value
        self.healthy = None           # /localization/healthy (relay: PX4 is being fed vision)
        self.healthy_t = None
        self.healthy_false_since = None
        self.last_pose_xy = None
        self.last_jump_t = None
        self.last_jump_size = 0.0
        self.vz = 0.0                 # vertical speed, smoothed (m/s), from pose differences
        self.speed = 0.0              # horizontal speed, smoothed (m/s), from pose differences
        # vehicle
        self.armed = False
        self.floor_samples = deque()  # (t, range) while disarmed on the ground, last FLOOR_WINDOW_S
        self.floor_ref = None         # floor reading frozen at arming (median), m
        self.note_cb = None           # set by MissionContext: logs one note
        self.mode = ''
        self.pilot_latched = False
        self.touched_down = False     # the landing leaf saw the floor / ground this flight
        self.offboard_seen = False    # OFFBOARD was active this flight (AUTO.TAKEOFF precedes it)
        self.rc_t = None
        self.armed_since = None       # mission clock anchor (EDM: first armed report)
        self.landed_state = 0         # mavros ExtendedState.landed_state (1 = on ground)
        self.battery_v = None
        # localisation
        self.odom_t = None
        # 2026-11-22: non-finite FAST-LIO odometry (NaN/inf pose, runs 20261122_121913 and
        # 20261120_153024). Such a message is not "fresh odometry": it does not refresh odom_t and
        # is not used as a pose; AnyCritical treats it as localisation lost at once while airborne.
        self.odom_nonfinite_t = None      # receive time of the latest non-finite message
        self.odom_nonfinite_n = 0
        # FAST-LIO vs optical-flow cross-check (on_odom / on_flow). FAST-LIO's own twist is not
        # used: the recorded one is in body axes, and the velocity of the pose itself is what a
        # slide corrupts (2026-10-18: pose-difference velocity matches truth to 0.04 m/s).
        self._lio_last = None         # (t, x, y) of the previous FAST-LIO pose
        self.lio_vel = None           # camera_init (vx, vy), per pose step
        self.lio_yaw = None
        self.flow_vel = None          # body (vx, vy), FAST-LIO's level body axes
        self.flow_t = None
        self.lio_flow_err = 0.0       # smoothed |v_lio - R(yaw) v_flow|, m/s
        self.lio_flow_over_since = None
        self.flow_good_t = collections.deque()   # times of accepted flow samples (fix B)
        self.flow_bad_n = 0                      # samples dropped for high sigma
        # Slow-slip check: FAST-LIO's displacement over slip_window_s against the integrated flow's
        # (same camera_init axes). A slip at 0.1-0.3 m/s never trips the velocity check above.
        self._flow_int = (0.0, 0.0)
        self._flow_path = 0.0         # integrated |v_flow| dt, m (never reset)
        self._slip_hist = deque()     # (t, lio_x, lio_y, flow_int_x, flow_int_y, flow_path), drift window
        self._slip_fast = deque()     # same rows, slip_window_s (the fast 10 s / slip_max_m trip)
        self.slip_err = 0.0           # m, |dLIO - dflow| over the (fast) slip_window_s
        self.drift_win_err = 0.0      # m, |dLIO - dflow| over drift_window_s
        self.drift_win_path = 0.0     # m, flow path length in that window
        self.drift_win_vec = (0.0, 0.0)
        # Running drift estimate: LIO world = truth + drift, so truth = LIO - drift. Started by the
        # first alarm (anchor_drift) at the alarming window, then the per-step (dLIO - dflow) is
        # added only while the 30 s window still disagrees by over half the alarm limit. Integrating
        # it for the whole flight would add the flow's 1-2 % path error without bound (replay of a
        # healthy run: 1.7 m after 650 s), while a slip episode is over a few minutes at most.
        self._drift_on = False
        self._drift_acc = (0.0, 0.0)
        self._drift_prev = None       # (lio_x, lio_y, flow_int_x, flow_int_y) at the previous step
        self.slip_vec = (0.0, 0.0)
        self.drift_win_full = False
        self._live_err = 0.0          # |dLIO - dflow| and flow path over the span so far (>= 1.5 s), for
        self._live_path = 0.0         # the estimate's gate only: it keeps accumulating while a window refills
        self.drift_hard = False       # a hard trip happened: the estimate is believed
        self.drift_confirmed = False  # latched: the estimate has been over drift_apply_m
        self._lio_now = None          # (x, y) latest FAST-LIO pose, camera_init
        self.lio_pose_t = None        # receive time of the latest FAST-LIO pose
        self.flow_lost_since = None
        # FAST-LIO's matched fraction per scan, and since when it has been under starve_frac.
        self.match_frac = None
        self.starved_since = None
        # Live wall map: occupied /map_2d cells as camera_init (x, y), set by the node.
        self.occ_pts = []
        self.occ_t = None
        self._occ_lazy = None         # decoder of the latest raw map, run when the walls are needed
        # FUEL / exploration
        self.exploration_completed = False
        self.fuel_stuck = False
        self.fuel_stuck_since = None
        # 2026-11-28 (wall strike 20261128_191917): /exploration/stuck_clear, true while FUEL only
        # HOLDS the stuck flag for its stuck_min_hold (route found / start clear). None = never
        # heard (a FUEL without the topic: the stuck flag alone counts, as before).
        self.fuel_stuck_clear = None
        # Camera sweep (camera_search): /camera_coverage/status and /goals (JSON Strings, 1 Hz)
        self.cam_status = None        # parsed dict, frame already checked
        self.cam_status_t = None
        self.cam_goals = None         # list of goal dicts, frame already checked
        self.cam_goals_t = None
        self.cam_bad = 0              # unparseable / wrong-frame messages, counted and ignored
        self.cam_bad_why = None
        self.fuel_trigger_t = None    # last /waypoint_generator/waypoints seen (EDM or BT)
        self.coverage = None          # latest /sdf_map/coverage data list
        self.coverage_t = None
        self.retired_count = None     # /exploration/retired_count: clusters FUEL retired to dormant
        self.retired_count_t = None
        # FUEL process identity: /sdf_map/coverage's last field is the map's age (s since that
        # exploration_node started). It runs backwards when roslaunch respawns a dead FUEL,
        # which can happen faster than the silence timeout notices. Counted, never reset.
        self.fuel_epoch = 0
        self._map_age = None
        # /sdf_map/health (JSON String, 1 Hz): the map integrating scans or not
        self.map_frozen = None
        self.map_update_age_s = None
        self.map_health_t = None
        self.map_health_bad = 0       # unparseable messages, counted and ignored
        # ... and whether its CONTENT changes (2026-11-21; None from a FUEL without the fields)
        self.map_content_age_s = None     # s since the box free/occ/unknown counts last changed
        self.map_content_moved_m = None   # path travelled since then, m
        # operator
        self.abort = False
        # EDM state, shadow comparison only (never used for decisions)
        self.edm_state = None

    # -- callbacks ------------------------------------------------------------------------------
    def on_pose(self, t, x, y, z, yaw, tilt_deg=None):
        """Returns True when this sample is an estimator reset (EDM pose_cb jump test)."""
        self.tilt_deg = tilt_deg
        jumped = False
        if self.last_pose_xy is not None:
            step = math.hypot(x - self.last_pose_xy[0], y - self.last_pose_xy[1])
            dt = t - self.pose_t if self.pose_t is not None else 0.0
            if 0.0 < dt < 0.5 and step <= self.p.pose_jump_threshold:
                self.speed += 0.3 * (step / dt - self.speed)
                self.vz += 0.3 * ((z - self.pose[2]) / dt - self.vz)
            if step > self.p.pose_jump_threshold:
                self.last_jump_t = t
                self.last_jump_size = step
                jumped = True
        self.last_pose_xy = (x, y)
        self.pose = (x, y, z)
        self.yaw = yaw
        self.pose_t = t
        return jumped

    def on_state(self, t, armed, mode):
        if armed and not self.armed:
            self._freeze_floor(t)
        if armed and self.armed_since is None:
            self.armed_since = t
        self.armed = armed
        self.mode = mode
        if armed and mode == 'OFFBOARD':
            self.offboard_seen = True
        if not armed:
            self.pilot_latched = False
            self.offboard_seen = False
            self.touched_down = False

    def _freeze_floor(self, t):
        """Arming: freeze the floor reading (median of the last ~2 s of on-ground samples)."""
        vals = sorted(r for st, r in self.floor_samples if t - st <= FLOOR_WINDOW_S)
        self.floor_samples.clear()
        self.floor_ref = None
        if vals:
            n = len(vals)
            self.floor_ref = vals[n // 2] if n % 2 else 0.5 * (vals[n // 2 - 1] + vals[n // 2])
        if self.note_cb is not None:
            if self.floor_ref is None:
                self.note_cb('arming: no floor rangefinder reading; ground threshold %.2f m '
                             '(param)' % self.ground_range())
            else:
                self.note_cb('arming: floor rangefinder %.3f m; ground threshold %.2f m '
                             '(param %.2f m)' % (self.floor_ref, self.ground_range(),
                                                 self.p.land_ground_range))

    def ground_range(self):
        """Rangefinder at or under this is on the floor: the param, tightened to the floor
        reading captured before takeoff plus a margin."""
        if self.floor_ref is None:
            return self.p.land_ground_range
        return min(self.p.land_ground_range, self.floor_ref + self.p.land_ground_margin)

    def range_lost_low(self):
        """A last reading under this, then the range dropping out, means the lens went under the
        sensor minimum on the floor. The window is the ground threshold plus one more margin: the
        last sample before dropout comes from just above the floor, not on it."""
        if self.floor_ref is None:
            return self.p.land_range_lost_low_m
        return min(self.p.land_range_lost_low_m,
                   self.floor_ref + self.p.land_ground_margin + 0.05)

    def on_rc(self, t, any_nonzero, rssi=None):
        """/mavros/rc/in: RC input is present when a fresh message carries a valid channel (not 0,
        not 65535 = unused) and its rssi is not 0. PX4 stops the RC_CHANNELS stream when frames
        stop, and reports rssi 0 when no channel is valid (RCInput.cpp:269-271); a receiver that
        keeps sending failsafe frames is not distinguishable beyond that (no failsafe flag in
        RC_CHANNELS), so a missed stale/failsafe frame errs on the side of the pilot."""
        if any_nonzero and rssi != 0:
            self.rc_t = t

    def rc_present(self):
        return self.rc_t is not None and self.now - self.rc_t <= 1.0

    def update_pilot(self, pad_z=None, land_requested=False):
        """A pilot who takes the sticks wins for the rest of the flight (latched until disarm):
        autonomy then changes no mode, forces no disarm and cuts no vision. A takeover is: armed,
        RC input present and a mode the autonomy did not ask for: a manual mode (any time, also during
        AUTO.TAKEOFF, unless the landing already touched down), or any switch away from OFFBOARD
        after OFFBOARD was seen this flight (Hold, RTL, MISSION, a pilot-chosen AUTO.LAND; the
        commander's AUTO.TAKEOFF/LOITER before OFFBOARD does not count). No airborne check: near the ground the pilot's
        mode change must not be overridden either. `land_requested`: the autonomy itself asked for
        AUTO.LAND, so that mode is not a takeover. Without RC, ALTCTL/POSCTL/... is a PX4
        fallback and all safety logic stays on."""
        if self.pilot_latched or not self.armed or not self.mode:
            return
        if self.mode in PILOT_MODES:
            if self.touched_down:       # PX4's flow-loss fallback after touchdown, not a pilot
                return
        elif self.mode == 'OFFBOARD' or not self.offboard_seen or \
                (land_requested and self.mode.startswith('AUTO.LAND')):
            return
        if self.rc_present():
            self.pilot_latched = True

    def on_extended_state(self, t, landed_state):
        self.landed_state = landed_state

    def on_battery(self, t, voltage):
        self.battery_v = voltage

    def on_healthy(self, t, ok):
        """/localization/healthy from the vision relay."""
        if not ok and self.healthy is not False:
            self.healthy_false_since = t
        if ok:
            self.healthy_false_since = None
        self.healthy, self.healthy_t = bool(ok), t

    def relay_faulted(self):
        """healthy == False, freshly reported, for relay_fault_hold_s. Never received or stale
        = no judgement."""
        return self.healthy is False and self.healthy_false_since is not None and \
            self.now - self.healthy_t <= self.p.relay_healthy_stale_s and \
            self.now - self.healthy_false_since > self.p.relay_fault_hold_s

    def pose_fresh(self):
        return self.pose_t is not None and self.now - self.pose_t <= 0.5

    def on_range(self, t, r):
        """/tfmini/range. Out-of-band readings (no return, underflow) are dropped, as FAST-LIO
        drops them."""
        if math.isfinite(r) and RANGE_MIN <= r <= 12.0:
            if r != self.range or self.range_const_since is None:
                self.range_const_since = t
            self.range, self.range_t = r, t
            self.range_pose_z = self.pose[2] if self.pose is not None else None
            if not self.armed and self.landed_state == 1:
                self.floor_samples.append((t, r))
                while self.floor_samples and t - self.floor_samples[0][0] > FLOOR_WINDOW_S:
                    self.floor_samples.popleft()

    def on_odom(self, t, x=None, y=None, yaw=None, stamp=None):
        """t: receive time. stamp: the scan's own time (pose steps are timed by it, not by the
        callback's jitter); defaults to t."""
        if any(v is not None and not math.isfinite(v) for v in (x, y, yaw, stamp)):
            self.on_odom_nonfinite(t)
            return
        self.odom_t = t
        if x is None:
            return
        ts = t if stamp is None else stamp
        self._lio_now, self.lio_pose_t = (x, y), t
        last, self._lio_last, self.lio_yaw = self._lio_last, (ts, x, y), yaw
        if last is None or not 0.0 < ts - last[0] < 0.5:
            self.lio_vel = None
            self.reset_slip()             # a pose gap shows up as displacement the flow never saw
            self._drift_prev = None
            return
        dt = ts - last[0]
        if math.hypot(x - last[1], y - last[2]) > self.p.pose_jump_threshold:
            # An estimator reset is a jump, not a velocity; pose_settled() handles it.
            self.lio_vel = None
            return
        self.lio_vel = ((x - last[1]) / dt, (y - last[2]) / dt)
        self._update_lio_flow(t, dt)
        self._update_slip(t, x, y, dt)

    def on_odom_nonfinite(self, t):
        """A FAST-LIO odometry message with a NaN/inf field (pose, orientation or stamp)."""
        self.odom_nonfinite_t = t
        self.odom_nonfinite_n += 1

    def on_flow(self, t, vx, vy, sigma=None):
        # 2026-11-22 fix B: a sample whose 1-sigma exceeds lio_flow_max_sigma is not used at all
        # (poor floor texture gives low-quality, wrong flow). No sigma = trusted (tests, old nodes).
        ms = self.p.lio_flow_max_sigma
        if sigma is not None and ms > 0.0 and sigma > ms:
            self.flow_bad_n += 1
            return
        self.flow_vel = (vx, vy)
        self.flow_t = t
        self.flow_good_t.append(t)
        while self.flow_good_t and t - self.flow_good_t[0] > max(self.p.lio_flow_rate_win_s, 0.1):
            self.flow_good_t.popleft()

    def flow_rate_ok(self, t):
        """Enough good flow samples over the last lio_flow_rate_win_s (fix B). Gate off = True."""
        p = self.p
        if p.lio_flow_min_rate_hz <= 0.0 or p.lio_flow_rate_win_s <= 0.0:
            return True
        n = sum(1 for x in self.flow_good_t if t - x <= p.lio_flow_rate_win_s)
        return n >= p.lio_flow_min_rate_hz * p.lio_flow_rate_win_s

    def _update_lio_flow(self, t, dt):
        p = self.p
        if self.flow_t is None or t - self.flow_t > p.lio_flow_stale_s or self.lio_yaw is None \
                or not self.flow_rate_ok(t):
            # No independent velocity to compare against, or too little good flow (fix B): the
            # check abstains (never trips).
            self.lio_flow_err, self.lio_flow_over_since = 0.0, None
            return
        c, s = math.cos(self.lio_yaw), math.sin(self.lio_yaw)
        fx = c * self.flow_vel[0] - s * self.flow_vel[1]
        fy = s * self.flow_vel[0] + c * self.flow_vel[1]
        # Capped so one bad sample cannot hold the smoothed value up for the whole hold time.
        d = min(3.0 * p.lio_flow_max_err, math.hypot(self.lio_vel[0] - fx, self.lio_vel[1] - fy))
        self.lio_flow_err += min(1.0, dt / p.lio_flow_tau_s) * (d - self.lio_flow_err)
        if self.lio_flow_err > p.lio_flow_max_err:
            if self.lio_flow_over_since is None:
                self.lio_flow_over_since = t
        else:
            self.lio_flow_over_since = None

    def _update_slip(self, t, x, y, dt):
        p = self.p
        if self.flow_t is None or t - self.flow_t > p.lio_flow_stale_s or self.lio_yaw is None:
            self.reset_slip()             # no flow, no reference: restart the windows
            self._drift_prev = None       # and do not integrate across the gap
            if self.flow_lost_since is None:
                self.flow_lost_since = t
            return
        self.flow_lost_since = None
        c, s = math.cos(self.lio_yaw), math.sin(self.lio_yaw)
        fx = c * self.flow_vel[0] - s * self.flow_vel[1]
        fy = s * self.flow_vel[0] + c * self.flow_vel[1]
        self._flow_int = (self._flow_int[0] + fx * dt, self._flow_int[1] + fy * dt)
        self._flow_path += math.hypot(fx, fy) * dt
        row = (t, x, y, self._flow_int[0], self._flow_int[1], self._flow_path)
        # Fast window (slip_window_s, slip_max_m)
        h = self._slip_fast
        h.append(row)
        while len(h) > 1 and t - h[1][0] >= p.slip_window_s:
            h.popleft()
        o = h[0]
        if t - o[0] < 0.9 * p.slip_window_s:
            self.slip_err = 0.0           # window not full yet
            self.slip_vec = (0.0, 0.0)
        else:
            self.slip_vec = ((x - o[1]) - (self._flow_int[0] - o[3]),
                             (y - o[2]) - (self._flow_int[1] - o[4]))
            self.slip_err = math.hypot(*self.slip_vec)
        # Drift window (drift_window_s, path-normalised threshold)
        h = self._slip_hist
        h.append(row)
        while len(h) > 1 and t - h[1][0] >= p.drift_window_s:
            h.popleft()
        o = h[0]
        if t - o[0] >= 1.5:
            self._live_err = math.hypot((x - o[1]) - (self._flow_int[0] - o[3]),
                                        (y - o[2]) - (self._flow_int[1] - o[4]))
            self._live_path = self._flow_path - o[5]
        else:
            self._live_err = self._live_path = 0.0
        self.drift_win_full = t - o[0] >= 0.9 * p.drift_window_s
        if not self.drift_win_full:
            self.drift_win_err, self.drift_win_path, self.drift_win_vec = 0.0, 0.0, (0.0, 0.0)
        else:
            self.drift_win_vec = ((x - o[1]) - (self._flow_int[0] - o[3]),
                                  (y - o[2]) - (self._flow_int[1] - o[4]))
            self.drift_win_err = math.hypot(*self.drift_win_vec)
            self.drift_win_path = self._flow_path - o[5]
        pv = self._drift_prev
        if self._drift_on and pv is not None and self._live_err > 0.5 * p.drift_base_m + p.drift_path_gain * self._live_path:
            self._drift_acc = (self._drift_acc[0] + (x - pv[0]) - (self._flow_int[0] - pv[2]),
                               self._drift_acc[1] + (y - pv[1]) - (self._flow_int[1] - pv[3]))
        self._drift_prev = (x, y, self._flow_int[0], self._flow_int[1])
        if self._drift_on and math.hypot(*self._drift_acc) > p.drift_apply_m:
            self.drift_confirmed = True

    def reset_slip(self):
        """Clear the alarm windows only. The running drift estimate (and its last step) is kept."""
        self._slip_hist.clear()
        self._slip_fast.clear()
        self.slip_err = 0.0
        self.slip_vec = (0.0, 0.0)
        self.drift_win_full = False
        self._live_err = self._live_path = 0.0
        self.drift_win_err, self.drift_win_path, self.drift_win_vec = 0.0, 0.0, (0.0, 0.0)

    def drift_threshold(self):
        return self.p.drift_base_m + self.p.drift_path_gain * self.drift_win_path

    def drift_alarm(self):
        """FAST-LIO and the flow disagree over the window by more than base + gain * flow path."""
        return self.p.slip_check and self.drift_win_err > self.drift_threshold()

    def lio_slipped(self):
        """Drift alarm (30 s, path-normalised) or the fast trip (slip_max_m over slip_window_s)."""
        return self.p.slip_check and (self.drift_alarm() or self.slip_err > self.p.slip_max_m)

    def anchor_drift(self):
        """First alarm: start the running estimate with everything the alarming window saw."""
        if self._drift_on:
            return
        self._drift_on = True
        if self.drift_win_err > 0.0:
            self._drift_acc = self.drift_win_vec
        elif self.slip_err > 0.0:
            self._drift_acc = self.slip_vec
        else:
            self._drift_acc = (0.0, 0.0)

    def drift_est(self):
        """(x, y) FAST-LIO drift estimate: truth = LIO - drift_est(). Zero until the first alarm."""
        return self._drift_acc

    def drift_applied(self):
        """The estimate is believed enough to move targets: a hard trip, or it has been over
        drift_apply_m. A single soft alarm of a healthy run (flow error, not slip) is not."""
        return self.p.drift_action == 'react' and self._drift_on and \
            (self.drift_hard or self.drift_confirmed)

    def drift_shift(self):
        """What the pad and the return waypoints are shifted by (truth = LIO - estimate)."""
        return self._drift_acc if self.drift_applied() else (0.0, 0.0)

    def clear_drift(self):
        """The windows agree again after a soft alarm that never grew: it was not a slip."""
        self._drift_on = False
        self._drift_acc = (0.0, 0.0)
        self._drift_prev = None
        self.drift_hard = self.drift_confirmed = False

    def drift_mag(self):
        e = self._drift_acc
        return math.hypot(e[0], e[1])

    def drift_active(self):
        return self._drift_on

    def lio_fresh(self):
        return self._lio_now is not None and self.lio_pose_t is not None and \
            self.now - self.lio_pose_t <= self.p.land_lio_stale_s

    def flow_lost_for(self):
        return 0.0 if self.flow_lost_since is None else self.now - self.flow_lost_since

    def flow_fresh(self):
        return self.flow_t is not None and self.now - self.flow_t <= self.p.lio_flow_stale_s

    def ground_speed(self):
        """Horizontal speed: the flow's when fresh (it measures the floor), else the pose's."""
        if self.flow_fresh():
            return math.hypot(self.flow_vel[0], self.flow_vel[1])
        return self.speed

    def on_map(self, t, pts):
        self.occ_pts = pts
        self.occ_t = t
        self._occ_lazy = None

    def on_map_lazy(self, t, decode):
        """Latest /map_2d, not yet decoded: decode() returns the points (None = keep the old)."""
        self.occ_t = t
        self._occ_lazy = decode

    def wall_push(self, x, y, radius):
        """Unit vector pointing away from the occupied cells within radius (inverse-square
        weighted), or None when no wall is that close."""
        decode = self._occ_lazy
        if decode is not None:
            pts = decode()
            if pts is not None:
                self.occ_pts = pts
                if self._occ_lazy is decode:
                    self._occ_lazy = None
        vx = vy = 0.0
        r2 = radius * radius
        for ox, oy in self.occ_pts:
            dx, dy = x - ox, y - oy
            d2 = dx * dx + dy * dy
            if 1e-6 < d2 < r2:
                vx += dx / d2
                vy += dy / d2
        n = math.hypot(vx, vy)
        return None if n < 1e-9 else (vx / n, vy / n)

    def lio_diverged(self):
        """FAST-LIO's velocity has disagreed with the optical flow's for lio_flow_hold_s."""
        return self.p.lio_flow_check and self.lio_flow_over_since is not None and \
            self.now - self.lio_flow_over_since >= self.p.lio_flow_hold_s

    def on_match_frac(self, t, frac):
        """/Fast_LIO/match_frac: share of the scan's points FAST-LIO matched to its map."""
        self.match_frac = frac
        if frac < self.p.starve_frac:
            if self.starved_since is None:
                self.starved_since = t
        else:
            self.starved_since = None

    def lio_starved(self):
        """FAST-LIO has matched under starve_frac of its points for starve_hold_s."""
        return self.p.starve_check and self.starved_since is not None and \
            self.now - self.starved_since >= self.p.starve_hold_s

    def reset_starved(self):
        self.starved_since = None

    def on_retired_count(self, t, n):
        """FUEL's /exploration/retired_count (Int32, 2 Hz): clusters its stall clocks / A*
        failures retired and that /mission/revive_retired can bring back."""
        try:
            self.retired_count, self.retired_count_t = max(0, int(n)), t
        except (TypeError, ValueError):
            pass

    def retired_count_age(self):
        return None if self.retired_count_t is None else self.now - self.retired_count_t

    def on_fuel_stuck(self, t, stuck):
        """FUEL's /exploration/stuck (latched): it cannot plan out of where the vehicle is."""
        if stuck and not self.fuel_stuck:
            self.fuel_stuck_since = t
        self.fuel_stuck = bool(stuck)

    def on_fuel_stuck_clear(self, t, clear):
        """FUEL's /exploration/stuck_clear (latched): the stuck flag is only held for hysteresis
        (planning already found a route / a clear start). Clear -> stuck again restarts the
        stuck clock: the tree needs unstick_after_s of continuous stuck evidence."""
        clear = bool(clear)
        if self.fuel_stuck_clear and not clear and self.fuel_stuck:
            self.fuel_stuck_since = t
        self.fuel_stuck_clear = clear

    def fuel_stuck_for(self):
        """Seconds FUEL has reported stuck, or 0 (also 0 while FUEL says the flag is only held)."""
        if not self.fuel_stuck or self.fuel_stuck_clear:
            return 0.0
        return self.now - self.fuel_stuck_since

    # -- camera coverage tracker (camera_search) ------------------------------------------------
    def _cam_parse(self, text, frame):
        try:
            d = json.loads(text)
        except (TypeError, ValueError):
            d = None
        if not isinstance(d, dict):
            why = 'unparseable'
        elif d.get('frame') != frame:
            why = 'frame %r, not %r' % (d.get('frame'), frame)
        else:
            return d
        self.cam_bad += 1
        self.cam_bad_why = why
        return None

    def on_cam_status(self, t, text, frame='camera_init'):
        d = self._cam_parse(text, frame)
        if d is not None:
            self.cam_status, self.cam_status_t = d, t

    def on_cam_goals(self, t, text, frame='camera_init'):
        d = self._cam_parse(text, frame)
        if d is None:
            return
        goals = []
        for g in d.get('goals') or ():
            try:
                q = {k: float(g[k]) for k in ('x', 'y', 'yaw', 'gain')}
            except (KeyError, TypeError, ValueError):
                continue
            if all(math.isfinite(v) for v in q.values()):
                goals.append(q)
        self.cam_goals, self.cam_goals_t = goals, t

    def cam_age(self):
        """Seconds since the older of the last good status / goals message, None if either is
        missing."""
        if self.cam_status_t is None or self.cam_goals_t is None:
            return None
        return self.now - min(self.cam_status_t, self.cam_goals_t)

    def cam_framed_pct(self):
        st = self.cam_status
        try:
            return None if st is None else float(st.get('framed_pct'))
        except (TypeError, ValueError):
            return None

    def on_completed(self, t, done):
        if done:
            self.exploration_completed = True

    def on_fuel_trigger(self, t):
        self.fuel_trigger_t = t

    def on_coverage(self, t, data):
        self.coverage = list(data)
        self.coverage_t = t
        if len(data) > 10:
            age = float(data[10])
            if self._map_age is not None and age < self._map_age - 1.0:
                self.fuel_epoch += 1
            self._map_age = age

    def on_map_health(self, t, text):
        """/sdf_map/health JSON. Bad JSON, a non-object or a missing/non-numeric update_age_s is
        ignored and counted (the previous values stay, and go stale by themselves)."""
        try:
            d = json.loads(text)
            age = float(d['update_age_s'])
            frozen = bool(d.get('frozen', False))
            if not math.isfinite(age):
                raise ValueError('update_age_s')
        except (ValueError, TypeError, KeyError, AttributeError):
            self.map_health_bad += 1
            return
        self.map_frozen, self.map_update_age_s, self.map_health_t = frozen, age, t
        # Optional content fields: absent, negative (no sweep yet) or non-numeric = unknown.
        self.map_content_age_s = self._opt_nonneg(d.get('content_age_s'))
        self.map_content_moved_m = self._opt_nonneg(d.get('content_moved_m'))

    @staticmethod
    def _opt_nonneg(v):
        if isinstance(v, bool):
            return None
        try:
            v = float(v)
        except (TypeError, ValueError):
            return None
        return v if math.isfinite(v) and v >= 0.0 else None

    def map_health_age(self):
        return None if self.map_health_t is None else self.now - self.map_health_t

    def on_abort(self, t, abort):
        if abort:
            self.abort = True             # latched: an abort is never withdrawn mid-flight

    # -- derived ------------------------------------------------------------------------------
    def pose_settled(self):
        """EDM _pose_settled: no estimator reset within settle_time."""
        return self.last_jump_t is None or self.now - self.last_jump_t >= self.p.settle_time

    def mission_s(self):
        return None if self.armed_since is None else self.now - self.armed_since

    def coverage_pct(self):
        return None if not self.coverage or len(self.coverage) < 8 else float(self.coverage[7])

    def coverage_age(self):
        return None if self.coverage_t is None else self.now - self.coverage_t

    def dist_to_pad(self):
        return None if self.pose is None else math.hypot(self.pose[0], self.pose[1])
