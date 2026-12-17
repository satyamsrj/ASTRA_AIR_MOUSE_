"""Tree leaves (BT implementation doc §6.1).

Every leaf reads the StateCache through a shared MissionContext and sets ctx.phase to the EDM
state name it corresponds to (§6.3), so the GCS contract and the shadow comparison both work
on the same strings.

Active mode (Phase 3): the same leaves also command, through ctx.cmd() / ctx.out, exactly what
the EDM commanded in that state (motion.py holds the ported setpoint code).

Shadow mode (Phase 2): leaves never command. An action finishes on the same observed
condition the EDM uses to leave that state (climb reached, door line crossed, FUEL trigger seen,
waypoints passed, pad reached, touchdown), so the tree's phase can be compared tick by tick with
the EDM's /edm/mission_state. The side effects an action would have in Phase 3 go through
ctx.out, which is a no-op object in shadow mode.
"""
import math
import time
from collections import deque

import py_trees
from py_trees.common import Status

from . import logic
from .follow import RouteFollower, trim_to_pose


class NullOutputs(object):
    """Shadow mode: every command is dropped (and counted, so the log shows what would happen)."""

    def __init__(self):
        self.would = []

    def _note(self, what):
        self.would.append(what)

    def fuel_trigger(self):
        self._note('fuel_trigger')

    def stop_exploration(self):
        self._note('stop_exploration')

    def cut_vision(self):
        self._note('cut_vision')

    def height_fault(self):
        """The height band tripped: PX4's vision height is wrong, switch it to the rangefinder."""
        self._note('height_fault')

    def landing_mode(self):
        self._note('landing_mode')

    def request_disarm(self):
        self._note('request_disarm')

    def request_land(self):
        self._note('request_land')
        self._mark_land()

    def _mark_land(self):
        """Every autonomy AUTO.LAND request is marked here, so the pilot logic never reads the
        autonomy's own landing as a pilot action."""
        ctx = getattr(self, 'ctx', None)
        if ctx is not None:
            ctx.mode_land_requested = True

    def restart_planner(self):
        """Restart FUEL's traj_server (roslaunch respawns it), so a respawned exploration_node's
        trajectories, numbered from 1 again, are not rejected as out of order."""
        self._note('restart_planner')

    def rearm_trigger(self):
        """Allow one more FUEL trigger (after a FUEL restart)."""
        self._note('rearm_trigger')

    def revive_retired(self, lookback_s=0.0):
        """Ask FUEL (/mission/revive_retired) to bring back the clusters its stall clocks / A*
        failures retired to dormant (lookback_s <= 0: all of them)."""
        self._note('revive_retired')

    def mark_trap(self, x, y, z):
        """4 Dec 2026: tell FUEL (/mission/trap_region, camera_init) that (x, y) is a trap: no
        viewpoint may stand within its trap_radius for the rest of the flight."""
        self._note('mark_trap')

    def pos_cmd(self, cmd):
        pass                        # shadow: dropped silently (20 Hz; not worth listing)

    def plan_home(self, start, goal, service, wait_s, z=None, tolerance=0.0):
        """/planning/plan_home request (active mode only): None = no planner here."""
        return None

    def fuel_subscribers(self):
        return 1


class MissionContext(object):
    NO_FENCE_CLAMP = ('LAND', 'IDLE')   # phases whose setpoints _fence_clamp never touches
    FENCE_CLAMP_NOTE_EVERY = 200        # clamped setpoints between count notes (10 s at 20 Hz)

    def __init__(self, params, cache, outputs=None, motion=None, entry_gap=None):
        self.p = params
        self.c = cache
        self.out = outputs or NullOutputs()
        self.out.ctx = self
        self.active = not params.shadow and motion is not None
        self.motion = motion            # motion.Motion in active mode
        self.dt = 1.0 / params.tick_hz
        self.entry_gap = entry_gap or (lambda: None)   # LiDAR gap centre (x, y) or None
        self.phase = 'IDLE'
        self.pad_z = None
        self.pad_xy = None              # pad (x, y) in the EKF frame (/mavros/local_position/pose)
        self.pad_lio = None             # pad (x, y) in FAST-LIO's frame (it sits ~0.09 m off its origin)
        self.pad_landing = False        # LAND onto the pad (LandAndConfirm): fence-clamped, see cmd()
        self.traps = []                 # (x, y) sent to FUEL as /mission/trap_region
        self.pad_guide = PadGuide(self)
        self.events = []                # (t, kind, text) drift / dwell trips, for tests and the status
        self.crumbs = logic.Breadcrumbs(params.crumb_spacing, params.crumb_loop_radius)
        # 3 Dec: the monitor detects a plateau from plateau_detect_pct up; plateau_gate() below
        # decides what a plateau under the (higher) min_coverage_pct floor means.
        self.plateau = logic.PlateauMonitor(params.plateau_window_s, params.plateau_growth_m2,
                                            min(params.plateau_detect_pct, params.min_coverage_pct))
        self.plateau_revives = 0        # 3 Dec: plateaus under the floor answered with a revive
        self.plateau_first_revive_t = None    # c.now of the first one (the extension starts here)
        self.plateau_last_revive_t = None
        self.plateau_cap_noted = False
        self._last_cov_t = None
        self.door_crossed_t = None
        self.exploring = False
        self.return_reason = None       # latched
        # 2026-12-04 mission budget RETURN (ReturnRequired._budget_due): crumb estimate and its
        # time, when the crumb test first said "no time" (due_t), the plan_home request out and
        # when it was sent, the last map-route estimate (s, m) and when it arrived.
        self.budget = {'trail_s': None, 'trail_t': None, 'due_t': None, 'req': None,
                       'req_t': None, 'req_xy': None, 'map_s': None, 'map_m': None,
                       'map_t': None, 'map_xy': None}
        self.handover_needed = False    # True when FUEL must be asked to stop first
        self.fuel_stop_unacked = False  # 2026-11-27: the stop handshake timed out (FUEL may run)
        self.safety_reason = None       # latched
        self.landing = False
        self.mode_land_requested = False   # the landing watchdog asked for AUTO.LAND (latched)
        self.relay_noted = False
        self.pilot_noted = False
        # FUEL failure recovery (fix B). Active mode only: in shadow the EDM flies and has none.
        self.fuel_recovering = False    # the tree holds the vehicle while FUEL restarts
        self.fuel_restarts = 0
        self.fuel_recovery_failed = None   # reason string once a restart has failed
        self.fuel_epoch_seen = 0        # cache.fuel_epoch already accounted for
        self.complete_rearms = 0        # low-coverage "completed" re-arms (original fix D)
        self.complete_rearm_t = None
        # FAST-LIO drift response (back off / return shifted / land) and the dwell watchdog.
        self.relocalising = False       # the tree holds the vehicle (lease: mission)
        self.reloc = DriftMonitor(self)
        self.dwell_trips = 0
        self.dwell_revives = 0          # 29 Nov: dwells answered with a revive of retired clusters
        self.finish_revives = 0         # shared by fixset4 fix 2 (finish) and fix 3 (re-arm)
        self.finish_revive_noted = None
        self.last_rearm_t = None        # fixset4 fix 3: time of the last FUEL re-arm
        self.slip_trips = 0
        self.starve_trips = 0          # of slip_trips, those started by match starvation
        self.stuck_backoffs = 0
        # Exploration un-stick (FUEL reports /exploration/stuck): back off along the crumbs.
        self.unsticking = False         # the tree holds the vehicle (lease: mission)
        self.unstick = Unsticker(self)
        self.unsticks = 0
        # Camera sweep (CameraSweep leaf, camera_search): the tree holds the vehicle (lease: mission)
        self.sweeping = False
        self.sweep_goals = 0
        self.sweep_end_reason = None
        self.complete = False           # touchdown confirmed: terminal, nothing re-runs
        self.notes = []                 # (t, text) for the node to log
        self.fence_clamps = {}          # phase -> setpoints clamped into the guard fence
        cache.note_cb = self.note
        if params.guard_fence_ci is not None:
            f = params.guard_fence_ci
            self.note('guard fence in camera_init x %.3f..%.3f, y %.3f..%.3f: the tree\'s own '
                      'setpoints (all phases but LAND / IDLE) are kept %.2f m inside it'
                      % (f + (params.fence_clamp_inset_m,)))
        elif params.fence_clamp:
            self.note('fence_clamp on but the guard fence params were not found: no clamp')
        self.phase_events = []          # (t, phase) every phase entered, even within one tick

    def set_phase(self, phase):
        if phase != self.phase:
            n = self.fence_clamps.get(self.phase, 0)
            if n:                                   # Opus review 4 Dec: count, not just the first
                self.note('fence clamp: %d %s setpoint(s) kept inside the guard fence in this '
                          'phase' % (n, self.phase))
            self.phase = phase
            self.fence_clamps.pop(phase, None)      # its clamp note is logged again
            self.phase_events.append((self.c.now, phase))

    def note(self, text):
        self.notes.append((self.c.now, text))

    def cmd(self, command):
        """Publish a motion setpoint (active mode only)."""
        if self.active and command is not None:
            # Every phase but LAND (Opus review 4 Dec: the guard accepts an in-place descent
            # outside its fence there, landing_xy_tol, and a clamp would slide a failsafe
            # land-in-place sideways) and IDLE (pre-flight stream on the ground). Batch 22 run 7
            # (20261204_121111): a DWELL back-off in EXPLORATION hit the fence, see _fence_clamp.
            # A LAND onto the pad IS clamped (batch 23 run 6, 20261204_143741: the pad target sat
            # 0.2 m past the fence, DESCEND had aligned on the clamped point, and the unclamped
            # LAND target pulled the vehicle 0.4 m off the pad on the way down).
            if self.p.guard_fence_ci is not None and (
                    self.phase not in self.NO_FENCE_CLAMP or self.pad_landing):
                command = self._fence_clamp(command)
            self.out.pos_cmd(command)

    def _fence_clamp(self, command):
        """2026-12-04 (params.fence_clamp): x/y of the tree's own setpoint moved
        fence_clamp_inset_m inside the guard's fence, where the guard rejected it before
        (OUT_OF_BOUNDS_*) and its gap / fallback hold let the vehicle drift. Batch 21 run 6
        (DESCEND align, 0.45 m off the pad) and batch 22 run 7 (EXPLORATION DWELL back-off: crumb
        0.017 m past the fence rejected for 7 s, fallback hold, the vehicle drifted 0.36 m into a
        wall, motor cut). A clamped axis loses its outward feed-forward. The first clamp per
        phase entry is logged, then a count every FENCE_CLAMP_NOTE_EVERY and when the phase ends."""
        f, k = self.p.guard_fence_ci, self.p.fence_clamp_inset_m
        x, y = command['x'], command['y']
        cx = min(max(x, f[0] + k), f[1] - k)
        cy = min(max(y, f[2] + k), f[3] - k)
        if abs(cx - x) < 1e-9 and abs(cy - y) < 1e-9:
            return command
        out = dict(command)
        out['x'], out['y'] = cx, cy
        if cx != x and out.get('vx', 0.0) * (x - cx) > 0.0:
            out['vx'] = 0.0
        if cy != y and out.get('vy', 0.0) * (y - cy) > 0.0:
            out['vy'] = 0.0
        n = self.fence_clamps.get(self.phase, 0)
        self.fence_clamps[self.phase] = n + 1
        if n == 0:
            self.note('%s setpoint (%.2f, %.2f) is outside the guard fence or within its %.2f m '
                      'inset: moved %.3f m to (%.2f, %.2f)' % (
                          self.phase, x, y, k, math.hypot(cx - x, cy - y), cx, cy))
        elif (n + 1) % self.FENCE_CLAMP_NOTE_EVERY == 0:
            self.note('fence clamp: %d %s setpoints kept inside the guard fence so far '
                      '(latest (%.2f, %.2f) -> (%.2f, %.2f))' % (n + 1, self.phase, x, y, cx, cy))
        return out

    def hold(self):
        """EDM create_position_cmd(0, 0): hold at the integrated setpoint."""
        if self.active and self.c.pose is not None:
            self.cmd(self.motion.position_cmd(self.c.pose, self.c.yaw, 0.0, 0.0, self.dt))

    def record_crumb(self):
        if self.c.pose is not None:
            self.crumbs.record(self.c.pose[0], self.c.pose[1], self.c.drift_shift())

    def fuel_lost(self):
        """FUEL is gone while exploring: coverage silent for fuel_silence_s, or roslaunch has
        already respawned it (map age ran backwards) without the tree re-triggering it."""
        if not (self.active and self.exploring):
            return False
        age = self.c.coverage_age()
        silent = age is not None and age > self.p.fuel_silence_s
        return silent or self.c.fuel_epoch != self.fuel_epoch_seen

    def fuel_restart_refusal(self):
        """None if one more FUEL restart is worth it, else the reason to return home instead."""
        p, c = self.p, self.c
        if self.fuel_restarts >= p.fuel_restart_max:
            return 'FUEL lost again (restarts used: %d)' % self.fuel_restarts
        pct = c.coverage_pct()
        if pct is not None and pct >= p.fuel_restart_max_coverage_pct:
            return 'FUEL lost at %.0f %% coverage' % pct
        ms = c.mission_s()
        if ms is not None:
            left = p.clock_limit_s - p.clock_return_margin_s - ms
            if left < p.fuel_restart_min_clock_s:
                return 'FUEL lost with %.0f s of mission clock left' % left
        return None

    def plateau_gate(self, fired):
        """3 Dec (coverage90 R2+R1): does the plateau arm the return? `fired` = the monitor's raw
        answer for this tick. At or above min_coverage_pct, or with the rule off (not
        plateau_force, plateau_revive_max 0), a plateau ends the exploration as before. Under
        it, the FIRST plateau revives FUEL's retired clusters and restarts the window (at most
        plateau_revive_max times, only while mission_s < plateau_extend_no_start_s and the
        extension is under plateau_extend_cap_s); a plateau still there plateau_fallback_s after
        the last revive, an exhausted extension, or no retired clusters end it as before. The
        clock-reserve return in ReturnRequired is evaluated first and is not touched."""
        c, p = self.c, self.p
        if self.plateau_first_revive_t is not None:
            ext = c.now - self.plateau_first_revive_t
            if ext >= p.plateau_extend_cap_s:
                if not self.plateau_cap_noted:
                    self.plateau_cap_noted = True
                    self.note('PLATEAU extension cap reached (%.0f s of %.0f s): ending the '
                              'exploration' % (ext, p.plateau_extend_cap_s))
                return True
        if not fired:
            return False
        pct = c.coverage_pct()
        if not p.plateau_force or p.plateau_revive_max <= 0 or pct is None or \
                pct >= p.min_coverage_pct:
            return True
        last = self.plateau_last_revive_t
        if last is not None and c.now - last >= p.plateau_fallback_s:
            self.note('PLATEAU persists %.0f s after the revive at %.1f %%: ending the exploration'
                      % (c.now - last, pct))
            return True
        why = self._plateau_revive_block()
        if why is not None:
            if last is None:
                self.note('PLATEAU at %.1f %% < %.0f %%, revive not used: %s' % (
                    pct, p.min_coverage_pct, why))
                return True
            return False        # still inside the fallback window of an earlier revive: keep going
        self.plateau_revives += 1
        if self.plateau_first_revive_t is None:
            self.plateau_first_revive_t = c.now
        self.plateau_last_revive_t = c.now
        n = c.retired_count
        self.out.revive_retired(p.dwell_revive_lookback_s)
        self.plateau.reset()
        self.events.append((c.now, 'plateau', 'PLATEAU at %.1f %% < %.0f %% with %d retired '
                            'cluster(s): reviving them %d/%d instead of ending the exploration' % (
                                pct, p.min_coverage_pct, n, self.plateau_revives,
                                p.plateau_revive_max)))
        self.note(self.events[-1][2])
        return False

    def _plateau_revive_block(self):
        """Why a plateau under the floor may NOT revive (None = it may). Unknown = no revive."""
        c, p = self.c, self.p
        if self.plateau_revives >= p.plateau_revive_max:
            return '%d/%d revives used' % (self.plateau_revives, p.plateau_revive_max)
        n, age = c.retired_count, c.retired_count_age()
        if n is None or age is None or age > p.dwell_revive_info_s:
            return 'no fresh retired-cluster count from FUEL'
        if n <= 0:
            return 'FUEL has no retired clusters'
        ms = c.mission_s()
        if ms is None or ms >= p.plateau_extend_no_start_s:
            return 'mission clock %s s >= %.0f s (no extension starts)' % (
                'unknown' if ms is None else '%.0f' % ms, p.plateau_extend_no_start_s)
        if self.plateau_first_revive_t is not None and \
                c.now - self.plateau_first_revive_t >= p.plateau_extend_cap_s:
            return 'extension cap used'
        return None

    def rearm_ready(self):
        """3 Dec (fixset4 fix 3): True when FUEL may be re-armed now, i.e. the last re-arm is at
        least rearm_min_interval_s ago (never sent = ready). Callers that pass the gate call
        rearm_exploration(), which stamps the time."""
        last = self.last_rearm_t
        return last is None or self.c.now - last >= self.p.rearm_min_interval_s

    def rearm_exploration(self):
        """Re-arm FUEL (it sits in FINISH) and start the trigger burst; stamps last_rearm_t."""
        self.last_rearm_t = self.c.now
        self.out.rearm_trigger()
        self.out.fuel_trigger()

    def finish_revive_block(self, pct):
        """3 Dec (fixset4 fix 2): why FUEL's "completed" may NOT be answered with a revive of its
        retired clusters (None = it may). Unknown anything = no revive: the return stays the
        default. ONE counter (finish_revives) is shared by every caller (fix 2 and fix 3)."""
        c, p = self.c, self.p
        if p.finish_revive_max <= 0:
            return 'finish revive off'
        if self.finish_revives >= p.finish_revive_max:
            return '%d/%d revives used' % (self.finish_revives, p.finish_revive_max)
        if pct is None:
            return 'coverage unknown'
        if pct >= p.finish_revive_coverage_pct:
            return 'coverage %.1f %% >= %.0f %%' % (pct, p.finish_revive_coverage_pct)
        n, age = c.retired_count, c.retired_count_age()
        if n is None or age is None or age > p.dwell_revive_info_s:
            return 'no fresh retired-cluster count from FUEL'
        if n <= 0:
            return 'FUEL has no retired clusters'
        ms = c.mission_s()
        limit = p.clock_limit_s - p.clock_return_margin_s - max(p.dwell_revive_margin_s,
                                                                  p.plateau_fallback_s)
        if ms is None or ms >= limit:
            return 'mission clock %s s >= %.0f s (no time left for a revive)' % (
                'unknown' if ms is None else '%.0f' % ms, limit)
        return None

    def finish_revive(self, pct, why):
        """Revive FUEL's retired clusters if finish_revive_block allows it; True = revived (the
        caller then re-arms FUEL, which sits in FINISH, and does not return)."""
        block = self.finish_revive_block(pct)
        if block is not None:
            if self.finish_revive_noted != block:
                self.finish_revive_noted = block
                self.note('%s at %s %%: revive not used: %s' % (
                    why, 'unknown' if pct is None else '%.1f' % pct, block))
            return False
        self.finish_revives += 1
        n = self.c.retired_count
        self.out.revive_retired(self.p.dwell_revive_lookback_s)
        self.events.append((self.c.now, 'finish_revive', '%s at %.1f %% < %.0f %% with %d retired '
                            'cluster(s): reviving them %d/%d instead of returning' % (
                                why, pct, self.p.finish_revive_coverage_pct, n,
                                self.finish_revives, self.p.finish_revive_max)))
        self.note(self.events[-1][2])
        return True

    def update_plateau(self):
        """Feed new coverage samples only (EDM coverage_cb runs per message)."""
        if self.c.coverage_t is not None and self.c.coverage_t != self._last_cov_t:
            self._last_cov_t = self.c.coverage_t
            return self.plateau.update(self.c.coverage_t, self.c.coverage)
        return False


class PadGuide(object):
    """Where the pad is and how to fly onto it. The pad is recorded in both frames on the ground
    (PreflightGate / ArmAndClimb). PX4 steers by its EKF, which follows FAST-LIO late and loosely
    (the vehicle moved 0.2 m during AUTO.LAND while FAST-LIO tracked truth to 0.02 m), so the
    approach is closed on FAST-LIO: the EKF-frame setpoint is the pad in FAST-LIO's frame plus the
    low-passed (EKF - LIO) difference, which PX4 then drives to. A drift estimate shifts the pad
    (truth = LIO - drift, so the pad sits at pad + drift in the drifted frame)."""

    def __init__(self, ctx):
        self.ctx = ctx
        self.corr = None
        self.frozen = False
        self.last = None
        self.hold = None            # descend in place at this EKF-frame xy (timed-out approach)
        self.near = False           # steady-target mode (align_near_m), latched with hysteresis
        self.trim = (0.0, 0.0)      # integral trim on (pad - LIO) inside align_near_m
        self._t = None              # time of the last setpoint() call
        self._out = None            # last slew-limited setpoint

    def drift(self):
        return self.ctx.c.drift_shift()

    def pad_ekf(self):
        px, py = self.ctx.pad_xy or (0.0, 0.0)
        d = self.drift()
        return (px + d[0], py + d[1])

    def lio_ok(self):
        return self.ctx.pad_lio is not None and self.ctx.c.lio_fresh()

    def pad_lio_target(self):
        px, py = self.ctx.pad_lio
        d = self.drift()
        return (px + d[0], py + d[1])

    def dist(self):
        """Distance to the pad: on FAST-LIO when it is fresh, else on the EKF pose. None: no pose."""
        c = self.ctx.c
        if self.lio_ok():
            t = self.pad_lio_target()
            return math.hypot(c._lio_now[0] - t[0], c._lio_now[1] - t[1])
        if c.pose is None:
            return None
        t = self.pad_ekf()
        return math.hypot(c.pose[0] - t[0], c.pose[1] - t[1])

    def setpoint(self):
        """EKF-frame (x, y) to command. Falls back to the plain EKF-frame pad without FAST-LIO."""
        ctx, c, p = self.ctx, self.ctx.c, self.ctx.p
        if self.hold is not None:
            self.last = self.hold
            return self.last
        dt = 0.0 if self._t is None else min(0.5, max(0.0, c.now - self._t))
        self._t = c.now
        if not self.lio_ok() or c.pose is None:
            self.last = self.pad_ekf()
            self._out = None
            return self.last
        e = (c.pose[0] - c._lio_now[0], c.pose[1] - c._lio_now[1])
        t = self.pad_lio_target()
        self._update_near(t)
        if self.corr is None:
            self.corr = e
        else:
            # Near the pad (2026-11-22 p2): (EKF - LIO) jitters 0.05-0.13 m (sd) at the hover and
            # tau 0.4 s passed it into the setpoint (0.06-0.1 m/s of target motion, run
            # 20261122_183152); the frame offset itself moves slowly, so filter it over seconds.
            if self.near:
                a = min(1.0, dt / max(1e-3, p.align_corr_tau_near_s))
            else:
                a = min(1.0, ctx.dt / max(1e-3, p.land_corr_tau_s))
            self.corr = (self.corr[0] + a * (e[0] - self.corr[0]),
                         self.corr[1] + a * (e[1] - self.corr[1]))
        ex, ey = t[0] - c._lio_now[0], t[1] - c._lio_now[1]
        if self.near and p.align_trim_gain > 0.0 and math.hypot(ex, ey) <= 0.5 * p.align_near_m:
            # PX4 holds 0.1-0.2 m off its setpoint on average (EKF - command, 22 Nov runs), so the
            # vehicle settles that far off the pad on FAST-LIO: integrate it out, slowly, clamped,
            # and only over the inner half of align_near_m (no wind-up on the way in).
            k = p.align_trim_gain * dt
            tx = self.trim[0] + k * ex
            ty = self.trim[1] + k * ey
            n = math.hypot(tx, ty)
            if n > p.align_trim_max_m > 0.0:
                tx, ty = tx * p.align_trim_max_m / n, ty * p.align_trim_max_m / n
            self.trim = (tx, ty)
        raw = (t[0] + self.corr[0] + self.trim[0], t[1] + self.corr[1] + self.trim[1])
        if self.near and p.align_target_rate_mps > 0.0 and self._out is not None:
            ex, ey = raw[0] - self._out[0], raw[1] - self._out[1]
            n, lim = math.hypot(ex, ey), p.align_target_rate_mps * dt
            if n > lim:
                raw = (self._out[0] + ex * lim / n, self._out[1] + ey * lim / n)
        self._out = raw
        self.last = raw
        return self.last

    def _update_near(self, t):
        """Steady-target mode once FAST-LIO puts the vehicle within align_near_m of the pad; left
        again only beyond twice that (align_near_m 0 = never, the old behaviour)."""
        p, c = self.ctx.p, self.ctx.c
        if p.align_near_m <= 0.0:
            self.near = False
            return
        d = math.hypot(c._lio_now[0] - t[0], c._lio_now[1] - t[1])
        if d <= p.align_near_m:
            self.near = True
        elif d > 2.0 * p.align_near_m:
            self.near = False


class DriftMonitor(object):
    """FAST-LIO drift response (2026-11-12, run 20261112_061927: a 1.6 m drift built up in steps
    while the vehicle dwelt in a wall nook; the old hold + 360 deg spin cannot repair a map the
    drifted estimate built itself, and FAST-LIO has no re-localisation).

    Each alarm of the drift detector (StateCache.lio_slipped) is logged and anchors the running
    drift estimate. While exploring:
      * soft (first alarm, estimate under drift_hard_m): slowly back off along the breadcrumbs by
        drift_backoff_m (out of the nook), hold, hand back to FUEL;
      * hard (drift_hard_trips-th alarm, or estimate over drift_hard_m): end the exploration and
        return; the pad target is shifted by the estimate (FollowBreadcrumbs, PadGuide).
    On the return leg an alarm is only logged: the estimate keeps integrating. An estimate over
    drift_land_m lands in place (AnyCritical). The dwell watchdog shares the back-off: the vehicle
    inside dwell_radius_m for dwell_s while exploring abandons the current target (back off, FUEL
    replans from a clear start); a second dwell in the same place ends the exploration, EXCEPT
    (29 Nov) while coverage is under dwell_revive_coverage_pct, FUEL reports retired clusters,
    fewer than dwell_revive_max revives were made and the mission clock still has
    dwell_revive_margin_s before its return reserve: then the clusters are revived and the target
    abandoned (back-off) instead.
    Nothing here acts while a pilot has control. Driven from the leaf that owns the phase."""

    def __init__(self, ctx):
        self.ctx = ctx
        self.stage = None
        self.kind = None
        self.dw_anchor = None           # (x, y, t) where the dwell timer started
        self.dw_places = []
        self.last_trip_t = None

    # -- helpers --------------------------------------------------------------------------------
    def _event(self, kind, text):
        ctx = self.ctx
        ctx.events.append((ctx.c.now, kind, text))
        ctx.note(text)

    def _path(self):
        """The trail back, crumb by crumb in reverse order, up to the first crumb at least
        drift_backoff_m (straight line) from the vehicle. None: the trail is shorter than that."""
        ctx, c, p = self.ctx, self.ctx.c, self.ctx.p
        x, y = c.pose[0], c.pose[1]
        out = []
        for cx, cy in reversed(ctx.crumbs.crumbs):
            out.append((cx, cy))
            if math.hypot(cx - x, cy - y) >= p.drift_backoff_m:
                return out
        return None

    def _start_backoff(self, kind):
        ctx, c, p = self.ctx, self.ctx.c, self.ctx.p
        wps = self._path()
        if wps is None:
            ctx.note('%s: no breadcrumb %.1f m back to retreat to; continuing' % (
                kind, p.drift_backoff_m))
            return False
        self.wps, self.wi, self.target, self.z = wps, 0, wps[-1], c.pose[2]
        self.kind, self.stage, self.stage_t, self.hold_t = kind, 'back', c.now, None
        ctx.relocalising = True
        ctx.note('%s: backing off %.1f m along the trail (%d crumbs) to (%.2f, %.2f) at %.1f m/s' % (
            kind, p.drift_backoff_m, len(wps), self.target[0], self.target[1], p.drift_lead))
        return True

    def _end_backoff(self):
        ctx, c = self.ctx, self.ctx.c
        kind = self.kind
        self.stage = self.kind = None
        ctx.relocalising = False
        c.reset_slip()                  # judge the new place on a fresh window
        c.reset_starved()
        self.dw_anchor = None
        if kind == 'dwell':
            ctx.out.rearm_trigger()     # a FUEL in FINISH/WAIT replans; elsewhere it ignores this
            ctx.out.fuel_trigger()

    def _step(self):
        ctx, c, p = self.ctx, self.ctx.c, self.ctx.p
        yaw = c.yaw if c.yaw is not None else 0.0
        if c.now - self.stage_t > p.drift_backoff_timeout_s:
            ctx.note('%s back-off timed out after %.0f s; handing back' % (
                self.kind, p.drift_backoff_timeout_s))
            self._end_backoff()
            return
        if self.stage == 'back':
            cmd, d = ctx.motion.toward(c.pose, yaw, self.wps[self.wi], p.drift_lead, traj=7)
            ctx.cmd(cmd)
            if d < 0.15:
                if self.wi + 1 < len(self.wps):
                    self.wi += 1        # next crumb back: never a straight line through the wall
                else:
                    self.stage, self.hold_t = 'hold', c.now
        elif self.stage == 'hold':
            ctx.cmd(ctx.motion.hold_at((self.target[0], self.target[1], self.z), yaw, traj=7))
            if c.now - self.hold_t >= p.drift_hold_s:
                ctx.note('%s back-off done at (%.2f, %.2f); handing back to FUEL' % (
                    self.kind, c.pose[0], c.pose[1]))
                self._end_backoff()

    # -- drift trips ------------------------------------------------------------------------------
    def _trip(self, returning):
        ctx, c, p = self.ctx, self.ctx.c, self.ctx.p
        slipped, starved = c.lio_slipped(), c.lio_starved()
        if not (slipped or starved):
            return
        if self.last_trip_t is not None and c.now - self.last_trip_t < p.drift_window_s:
            return                      # one trip per window: the same slip keeps the alarm up
        self.last_trip_t = c.now
        ctx.slip_trips += 1
        if not slipped:
            ctx.starve_trips += 1
        c.anchor_drift()
        est = c.drift_est()
        mag = math.hypot(est[0], est[1])
        if slipped:
            why = '|dLIO - dflow| = %.2f m over %.0f s (limit %.2f m = %.2f + %.2f x flow path %.1f m)' \
                % (c.drift_win_err, p.drift_window_s, c.drift_threshold(), p.drift_base_m,
                   p.drift_path_gain, c.drift_win_path)
            if c.slip_err > p.slip_max_m and not c.drift_alarm():
                why = '|dLIO - dflow| = %.2f m over %.0f s (fast limit %.2f m)' % (
                    c.slip_err, p.slip_window_s, p.slip_max_m)
        else:
            why = 'match fraction %.0f%% for %.1f s' % (100.0 * (c.match_frac or 0.0),
                                                        c.now - c.starved_since)
        drift_trips = ctx.slip_trips - ctx.starve_trips     # starvation trips do not count
        hard = (slipped and drift_trips >= p.drift_hard_trips) or mag > p.drift_hard_m
        head = 'DRIFT TRIP %d (%s): %s; drift estimate (%.2f, %.2f) |%.2f| m at (%.2f, %.2f)' % (
            ctx.slip_trips, 'hard' if hard else 'soft', why, est[0], est[1], mag,
            c.pose[0], c.pose[1])
        c.reset_starved()
        if p.drift_action != 'react':
            self._event('drift', head + '; log only (drift_action %s): no reaction' % p.drift_action)
            return
        if hard:
            c.drift_hard = True
        if returning or ctx.return_reason is not None:
            self._event('drift', head + '; returning, pad target shifted by the estimate')
            return
        if hard:
            self._event('drift', head + '; ending the exploration and returning to the pad '
                        'shifted by the estimate')
            ctx.return_reason = 'FAST-LIO drift %.2f m (trip %d)' % (mag, ctx.slip_trips)
            ctx.handover_needed = True
            return
        self._event('drift', head)
        self._start_backoff('drift soft alarm')

    def _maybe_clear(self):
        """A soft alarm whose estimate stayed small and whose windows agree again was flow error,
        not a slip: forget it, so it does not move the pad or the return."""
        ctx, c, p = self.ctx, self.ctx.c, self.ctx.p
        if c.drift_active() and not c.drift_hard and not c.drift_confirmed and c.drift_win_full \
                and c.drift_win_err <= 0.5 * p.drift_base_m + p.drift_path_gain * c.drift_win_path:
            e = c.drift_est()
            c.clear_drift()
            self._event('drift', 'DRIFT CLEARED: windows agree again; dropping the soft-alarm '
                        'estimate (%.2f, %.2f)' % (e[0], e[1]))

    # -- dwell ------------------------------------------------------------------------------------
    def _revive_block(self):
        """Why a second dwell may NOT revive FUEL's retired clusters (None = it may). Anything
        unknown (old FUEL without /exploration/retired_count, no coverage) = no revive = the old
        behaviour."""
        ctx, c, p = self.ctx, self.ctx.c, self.ctx.p
        if p.dwell_revive_max <= 0:
            return 'dwell_revive_max is 0'
        if ctx.dwell_revives >= p.dwell_revive_max:
            return '%d/%d revives used' % (ctx.dwell_revives, p.dwell_revive_max)
        pct = c.coverage_pct()
        if pct is None:
            return 'coverage unknown'
        if pct >= p.dwell_revive_coverage_pct:
            return 'coverage %.1f %% >= %.0f %%' % (pct, p.dwell_revive_coverage_pct)
        n, age = c.retired_count, c.retired_count_age()
        if n is None or age is None or age > p.dwell_revive_info_s:
            return 'no fresh retired-cluster count from FUEL'
        if n <= 0:
            return 'FUEL has no retired clusters'
        ms = c.mission_s()
        limit = p.clock_limit_s - p.clock_return_margin_s - p.dwell_revive_margin_s
        if ms is None or ms >= limit:
            return 'mission clock %s s >= %.0f s (return reserve - margin)' % (
                'unknown' if ms is None else '%.0f' % ms, limit)
        return None

    def _dwell(self):
        ctx, c, p = self.ctx, self.ctx.c, self.ctx.p
        if not p.dwell_check or not c.armed or ctx.fuel_recovering or ctx.unsticking or \
                ctx.return_reason is not None:
            self.dw_anchor = None
            return
        x, y = c.pose[0], c.pose[1]
        a = self.dw_anchor
        if a is None or math.hypot(x - a[0], y - a[1]) > p.dwell_radius_m:
            self.dw_anchor = (x, y, c.now)
            return
        if c.now - a[2] < p.dwell_s:
            return
        ctx.dwell_trips += 1
        again = any(math.hypot(a[0] - qx, a[1] - qy) <= p.dwell_radius_m
                    for qx, qy in self.dw_places)
        self.dw_places.append((a[0], a[1]))
        if p.drift_action != 'react':
            self.dw_anchor = None
            self._event('dwell', 'DWELL %d: %.0f s within %.1f m of (%.2f, %.2f); log only' % (
                ctx.dwell_trips, c.now - a[2], p.dwell_radius_m, a[0], a[1]))
            return
        text = 'DWELL %d: %.0f s within %.1f m of (%.2f, %.2f)' % (
            ctx.dwell_trips, c.now - a[2], p.dwell_radius_m, a[0], a[1])
        self.dw_anchor = None
        if again and p.dwell_trap:
            # 4 Dec 2026 (batch 23 runs 1 and 10, 20261204_123949 / _160532): FUEL kept choosing a
            # viewpoint in a dead-end strip whose centre sits on the inflated-band edge; from there
            # every trajectory out was rejected, and its region cooldown plus the revive below sent
            # it back (5 dwells, ~420 s at 57 % coverage). A second dwell in one place marks it a
            # trap: FUEL bans viewpoints within its trap_radius for the rest of the flight.
            # FUEL's map is FAST-LIO's camera_init: send the trap in that frame when it is fresh
            # (Opus review L4; the EKF anchor is 0.1-0.2 m off it), else the EKF anchor.
            tx, ty, frame = a[0], a[1], 'EKF'
            if c.lio_fresh() and c._lio_now is not None:
                tx, ty, frame = c._lio_now[0], c._lio_now[1], 'FAST-LIO'
            z = c.pose[2] if len(c.pose) > 2 else 0.0
            ctx.traps.append((tx, ty))
            ctx.out.mark_trap(tx, ty, z)
            ctx.note('trap %d marked at (%.2f, %.2f) (%s): FUEL viewpoints banned around it' % (
                len(ctx.traps), tx, ty, frame))
        if again:
            why = self._revive_block()
            if why is None:
                ctx.dwell_revives += 1
                n = c.retired_count
                ctx.out.revive_retired(p.dwell_revive_lookback_s)
                self.dw_places = [q for q in self.dw_places
                                  if math.hypot(a[0] - q[0], a[1] - q[1]) > p.dwell_radius_m]
                self._event('dwell', text + ', the second time in this place: coverage %.1f %% < '
                            '%.0f %% with %d retired cluster(s): reviving them %d/%d instead of '
                            'ending the exploration' % (c.coverage_pct(), p.dwell_revive_coverage_pct,
                                                        n, ctx.dwell_revives, p.dwell_revive_max))
                self._start_backoff('dwell')
                return
            ctx.note('DWELL revive not used: %s' % why)
            self._event('dwell', text + ', the second time in this place: ending the exploration')
            ctx.return_reason = 'dwell %.0f s at (%.1f, %.1f), twice' % (c.now - a[2], a[0], a[1])
            ctx.handover_needed = True
            return
        self._event('dwell', text + ': abandoning the current target')
        self._start_backoff('dwell')

    def check(self, returning=False):
        """Run the monitors. True while a back-off holds the vehicle."""
        ctx, c = self.ctx, self.ctx.c
        if not ctx.active or c.pose is None or c.pilot_latched:
            if self.stage is not None:
                self.cancel()
            return False
        if self.stage is None:
            self._trip(returning)
            self._maybe_clear()
        if self.stage is None and not returning and ctx.return_reason is None:
            self._dwell()
        if self.stage is None:
            return False
        self._step()
        return self.stage is not None

    def cancel(self):
        self.stage = self.kind = None
        self.ctx.relocalising = False


class Unsticker(object):
    """FUEL cannot plan out of where the vehicle is (/exploration/stuck): take the lease, fly
    back along the breadcrumbs by unstick_backoff_m, hold, and hand back so FUEL replans from a
    clear start. FUEL holds its frontiers while stuck and revives any it retired once it plans
    again (fast_exploration_manager.cpp), so a back-off loses no exploration. Run
    20261022_093342: the vehicle sat 310 s in the pinch at the west end of a 1.0 m corridor
    while FUEL retired the west half of the arena; the tree's own breadcrumb return later flew
    out of the same spot without trouble."""

    def __init__(self, ctx):
        self.ctx = ctx
        self.stage = None

    def _target(self):
        """2026-11-28 fix (c): the crumbs to fly back through, unstick_backoff_m of PATH length
        back along the flown trail (Breadcrumbs.backoff_route), never a crumb ahead of the
        vehicle along its recent motion. Was: the newest crumb >= unstick_backoff_m away in a
        straight line on the loop-cut trail, which in wall strike 20261128_191917 lay ahead."""
        ctx, c, p = self.ctx, self.ctx.c, self.ctx.p
        return ctx.crumbs.backoff_route(c.pose[0], c.pose[1], p.unstick_backoff_m,
                                        tag=c.drift_shift())

    def check(self):
        """Start a back-off when FUEL has been stuck unstick_after_s. True while one runs.
        Fix (b): fuel_stuck_for() is 0 while FUEL says its flag is only held for hysteresis
        (/exploration/stuck_clear), so a held flag never starts a back-off."""
        ctx, c, p = self.ctx, self.ctx.c, self.ctx.p
        if self.stage is None and ctx.active and p.unstick_check and c.pose is not None and \
                c.fuel_stuck_for() >= p.unstick_after_s:
            if ctx.unsticks >= p.unstick_max:
                if not getattr(self, '_noted_max', False):
                    self._noted_max = True
                    ctx.note('FUEL stuck %.0f s, un-stick budget spent (%d); leaving it to FUEL'
                             % (c.fuel_stuck_for(), p.unstick_max))
                return False
            route = self._target()
            if not route:
                if not getattr(self, '_noted_none', False):
                    self._noted_none = True
                    ctx.note('FUEL stuck, but no breadcrumb %.1f m back along the trail to retreat '
                             'to' % p.unstick_backoff_m)
                return False
            ctx.unsticks += 1
            target = route[-1]
            self.route, self.i = route, 0
            self.target, self.z = target, c.pose[2]
            # Fix (a): hold the yaw the vehicle has now for the whole back-off (no entry-yaw turn
            # in a narrow corridor: 108 deg in 20261128_191917, the EKF drifted, wall strike).
            self.yaw = c.yaw if c.yaw is not None else 0.0
            self.stage, self.stage_t, self.hold_t = 'back', c.now, None
            ctx.unsticking = True
            ctx.note('FUEL stuck %.1f s at (%.2f, %.2f): backing off %.1f m along the breadcrumbs '
                     '(%d crumbs, path) to (%.2f, %.2f), yaw held %.0f deg (%d/%d)' % (
                         c.fuel_stuck_for(), c.pose[0], c.pose[1], p.unstick_backoff_m,
                         len(route), target[0], target[1], math.degrees(self.yaw),
                         ctx.unsticks, p.unstick_max))
        if self.stage is None:
            return False
        self._step()
        return self.stage is not None

    def _step(self):
        ctx, c, p = self.ctx, self.ctx.c, self.ctx.p
        yaw = self.yaw
        if c.now - self.stage_t > p.unstick_timeout_s:
            ctx.note('un-stick back-off timed out after %.0f s; handing back to FUEL'
                     % p.unstick_timeout_s)
            self.cancel()
            return
        if self.stage == 'back':
            # through the crumbs in order (the flown path), the last one is the target
            while self.i < len(self.route) - 1 and math.hypot(
                    self.route[self.i][0] - c.pose[0], self.route[self.i][1] - c.pose[1]) < 0.25:
                self.i += 1
            cmd, d = ctx.motion.toward(c.pose, yaw, self.route[self.i], p.unstick_lead, traj=7,
                                       keep_yaw=True)
            ctx.cmd(cmd)
            if self.i == len(self.route) - 1 and d < 0.15:
                self.stage, self.hold_t = 'hold', c.now
        elif self.stage == 'hold':
            ctx.cmd(ctx.motion.hold_at((self.target[0], self.target[1], self.z), yaw, traj=7))
            if c.now - self.hold_t >= p.unstick_hold_s:
                ctx.note('un-stick back-off done at (%.2f, %.2f); handing back to FUEL'
                         % (c.pose[0], c.pose[1]))
                self.cancel()
                # A fresh stuck report is needed before the next back-off, not the old one.
                c.fuel_stuck_since = c.now if c.fuel_stuck else None

    def cancel(self):
        self.stage = None
        self.ctx.unsticking = False


class Leaf(py_trees.behaviour.Behaviour):
    PHASE = None

    def __init__(self, name, ctx):
        super(Leaf, self).__init__(name)
        self.ctx = ctx
        self.t0 = None

    def initialise(self):
        self.t0 = self.ctx.c.now

    def elapsed(self):
        return self.ctx.c.now - (self.t0 if self.t0 is not None else self.ctx.c.now)

    def enter_phase(self):
        if self.PHASE is not None:
            self.ctx.set_phase(self.PHASE)


def calm_and_level(c, p):
    """Slow in all axes and level: the gate for a forced disarm."""
    return c.pose_fresh() and abs(c.vz) < p.disarm_max_vz and \
        c.ground_speed() < p.disarm_max_speed and \
        (c.tilt_deg is None or c.tilt_deg < p.disarm_max_tilt_deg)


class LandWatchdog(object):
    """While landing in OFFBOARD the tree never read PX4's mode. If PX4 left OFFBOARD for
    mode_lost_s, or a commanded descent makes no z progress for descent_stall_s above the floor,
    ask for AUTO.LAND. Latched per mission: once AUTO.LAND was requested (by this or by the normal
    hand-off) the mode is AUTO.LAND by design and nothing more is judged. Not on the ground."""

    def __init__(self, ctx):
        self.ctx = ctx
        self.off_since = None
        self.z_ref = self.z_ref_t = None

    def check(self, descending=False, on_floor=False):
        ctx, c, p = self.ctx, self.ctx.c, self.ctx.p
        if not ctx.active or ctx.mode_land_requested or ctx.complete or c.pilot_latched:
            return False
        if not c.armed or c.landed_state == 1 or c.pose is None or c.mode == '' \
                or c.mode.startswith('AUTO.LAND'):
            self.off_since = self.z_ref = None
            return False
        why = None
        if c.mode != 'OFFBOARD':
            self.off_since = self.off_since if self.off_since is not None else c.now
            if c.now - self.off_since > p.mode_lost_s:
                why = 'PX4 mode is %s, not OFFBOARD, for %.1f s' % (c.mode, c.now - self.off_since)
        else:
            self.off_since = None
        if descending and not on_floor:
            z = c.pose[2]
            if self.z_ref is None or z < self.z_ref - p.descent_progress_m:
                self.z_ref, self.z_ref_t = z, c.now
            elif c.now - self.z_ref_t > p.descent_stall_s:
                why = 'descent made no progress for %.1f s (z %.2f)' % (c.now - self.z_ref_t, z)
        else:
            self.z_ref = None
        if why is None:
            return False
        ctx.mode_land_requested = True
        ctx.note('landing watchdog: %s; requesting AUTO.LAND' % why)
        ctx.out.request_land()
        return True


def confirm_touchdown(ctx):
    """On ground and disarmed ends the mission. The landing leaves stay RUNNING afterwards: a
    SUCCESS would let the reactive root restart ReturnHome (seen in Phase 3 run 4: LAND ->
    EXPLORATION -> RETURN with 108 new waypoints, on the ground)."""
    c = ctx.c
    if not ctx.complete and c.landed_state == 1 and not c.armed:
        ctx.complete = True
        ctx.note('touchdown confirmed (on ground, disarmed)')
    return ctx.complete


# ---------------------------------------------------------------------------- safety branch --
class AnyCritical(Leaf):
    """Abort, mission-clock hard limit, lost localisation, critical battery. Latched."""

    def update(self):
        ctx, c, p = self.ctx, self.ctx.c, self.ctx.p
        c.update_pilot(ctx.pad_z, ctx.mode_land_requested)
        if ctx.safety_reason is None and not ctx.complete:
            ms = c.mission_s()
            airborne = c.armed and c.pose is not None and ctx.pad_z is not None and \
                c.pose[2] - ctx.pad_z > 0.3
            if c.abort:
                ctx.safety_reason = 'operator abort'
            elif c.pilot_latched:
                if not ctx.pilot_noted:
                    ctx.pilot_noted = True
                    ctx.note('pilot has control (%s): no new safety latch, no mode change' % c.mode)
            elif ms is not None and ms >= p.clock_limit_s and not ctx.landing:
                ctx.safety_reason = 'mission clock hard limit %.0f s' % p.clock_limit_s
            elif airborne and c.odom_nonfinite_t is not None and \
                    c.now - c.odom_nonfinite_t <= p.odom_timeout_s:
                # 2026-11-22: FAST-LIO state went NaN (it publishes NaN poses, or with the
                # non-finite guard should never publish one): no waiting for the stale timeout.
                ctx.safety_reason = 'localisation lost (FAST-LIO odometry non-finite, %d msgs)' % \
                    c.odom_nonfinite_n
            elif airborne and (c.odom_t is None or
                               c.now - c.odom_t > p.odom_timeout_s + p.localisation_recover_s):
                ctx.safety_reason = 'localisation lost (FAST-LIO odometry stale)'
            elif airborne and not ctx.landing and c.lio_diverged():
                # FAST-LIO sliding (2026-10-18 runs 5, 13): it reports standing still while
                # the vehicle flies at 1-2 m/s into a wall. Every position-based command is now
                # wrong, so land in place rather than fly anywhere on that estimate.
                ctx.safety_reason = 'localisation diverged (FAST-LIO vs optical flow %.2f m/s ' \
                    'for %.1f s)' % (c.lio_flow_err, c.now - c.lio_flow_over_since)
                # Before landing, stop PX4 steering by FAST-LIO's x/y: the relay keeps its
                # TFmini-gated height and yaw (EKF2_EV_CTRL 10) and x/y come from the optical flow.
                # AUTO.LAND then lands in place (relay sets a global origin; without one it flew to
                # the takeoff pad: check B, 20261018_150011).
                ctx.out.cut_vision()
            elif airborne and not ctx.landing and p.drift_action == 'react' and c.drift_active() and (
                    c.drift_mag() > p.drift_land_m or
                    (c.drift_mag() > p.drift_hard_m and c.flow_lost_for() > p.drift_flow_lost_s)):
                # The running drift estimate is past what a corrected return can absorb (or the
                # flow that corrects it is gone). Land in place by the same OFFBOARD descent.
                e = c.drift_est()
                ctx.safety_reason = 'FAST-LIO drift estimate %.2f m (%.2f, %.2f)%s' % (
                    c.drift_mag(), e[0], e[1],
                    '' if c.drift_mag() > p.drift_land_m else
                    ', optical flow lost %.0f s' % c.flow_lost_for())
            elif airborne and not ctx.landing and c.relay_faulted():
                ctx.safety_reason = 'vision relay fault (PX4 receiving no vision)'
            elif c.armed and c.pose is not None and ctx.pad_z is not None and \
                    not ctx.landing and self._height_or_tilt():
                pass        # set the reason. Not gated on `airborne`: a sink ends below it.
            elif (p.battery_critical_v is not None and c.battery_v is not None
                  and c.battery_v < p.battery_critical_v):
                ctx.safety_reason = 'battery critical %.2f V' % c.battery_v
            if ctx.landing and airborne and c.relay_faulted() and not ctx.relay_noted:
                ctx.relay_noted = True      # landing already: note it, do not preempt
                ctx.note('vision relay fault while landing (PX4 receiving no vision); continuing')
            if ctx.safety_reason is not None:
                ctx.note('SAFETY: ' + ctx.safety_reason)
        return Status.SUCCESS if ctx.safety_reason is not None else Status.FAILURE

    def _held(self, name, cond, hold_s):
        """cond has been true continuously for hold_s (one timer per name)."""
        since = getattr(self, '_since', {})
        self._since = since
        if not cond:
            since.pop(name, None)
            return False
        since.setdefault(name, self.ctx.c.now)
        return self.ctx.c.now - since[name] >= hold_s

    def _height_or_tilt(self):
        """Height band and sustained tilt (2026-10-29: the five crashes of that day's 21 runs
        left the band 0.5-10 s before impact, and none of the healthy runs did)."""
        ctx, c, p = self.ctx, self.ctx.c, self.ctx.p
        if p.height_check:
            fresh = c.range_t is not None and c.now - c.range_t <= p.range_stale_s
            if self._held('ceiling', fresh and c.range > p.range_max_m, p.ceiling_hold_s):
                ctx.safety_reason = 'above the height band (rangefinder %.2f m > %.2f m)' % (
                    c.range, p.range_max_m)
                ctx.out.height_fault()
                return True
            rel = c.pose[2] - ctx.pad_z
            self.cruise_seen = getattr(self, 'cruise_seen', False) or rel >= p.height_cruise_rel
            if self._held('floor', self.cruise_seen and rel < p.height_min_rel, p.height_band_s):
                ctx.safety_reason = 'below the height band (%.2f m above takeoff < %.2f m)' % (
                    rel, p.height_min_rel)
                ctx.out.height_fault()
                return True
        if p.tilt_check and c.tilt_deg is not None and \
                self._held('tilt', c.tilt_deg > p.tilt_max_deg, p.tilt_hold_s):
            ctx.safety_reason = 'tilted over %.0f deg for %.1f s (pressed on a wall?)' % (
                p.tilt_max_deg, p.tilt_hold_s)
            return True
        return self._range_failed()

    def _range_failed(self):
        """The rangefinder went silent or froze while airborne. Held out of the takeoff phase (the
        driver drops readings under 0.10 m, so the floor looks silent). The sim sensor has 0.01 m
        gaussian noise at 20 Hz, so exact repeats do not occur there."""
        ctx, c, p = self.ctx, self.ctx.c, self.ctx.p
        if not p.range_fail_check or c.pose[2] - ctx.pad_z <= p.range_fail_min_rel:
            self._since = {k: v for k, v in getattr(self, '_since', {}).items()
                           if k not in ('range_none', 'range_const')}
            return False
        if c.range_t is None:
            if self._held('range_none', True, p.range_fail_stale_s):
                ctx.safety_reason = 'rangefinder failed (no reading since climb)'
                return True
            return False
        age = c.now - c.range_t
        if age > p.range_fail_stale_s:
            # Also require the silence in wall time (params.range_fail_wall_s): a sim /clock jump
            # otherwise trips this on one tick although the sensor never stopped.
            wall = time.monotonic()
            if getattr(self, '_range_stale_wall0', None) is None:
                self._range_stale_wall0 = wall
            if wall - self._range_stale_wall0 >= p.range_fail_wall_s:
                ctx.safety_reason = 'rangefinder failed (no reading for %.1f s)' % age
                return True
            return False
        self._range_stale_wall0 = None
        if c.range_const_since is not None and c.now - c.range_const_since > p.range_fail_const_s:
            ctx.safety_reason = 'rangefinder failed (constant %.2f m for %.1f s)' % (
                c.range, c.now - c.range_const_since)
            return True
        return False


class RevokeFuel(Leaf):
    def update(self):
        if self.ctx.exploring:
            self.ctx.out.stop_exploration()
        return Status.SUCCESS


class ExecuteFailsafe(Leaf):
    """Land where the vehicle is; stays RUNNING after touchdown (terminal).

    Active mode descends in OFFBOARD at the current x/y: PX4 1.14's AUTO.LAND lands at the global
    position, which this GPS-free stack never has, so it flew back to the takeoff point at
    1.5-3.6 m/s, through walls (ULogs 20261018_142616, 150819, 150011). The guard lowers its Z
    floor while /mission/landing is set. Only when FAST-LIO's odometry itself has stopped (no live
    pose to hold) does it fall back to AUTO.LAND."""
    PHASE = 'LAND'
    PAD = False                         # LandAndConfirm: descend onto the recorded pad (FAST-LIO closed)

    def initialise(self):
        super(ExecuteFailsafe, self).initialise()
        ctx, c, p = self.ctx, self.ctx.c, self.ctx.p
        ctx.landing = True
        self.pad_mode = False
        ctx.pad_landing = False
        reason = ctx.safety_reason or ''
        self.descend = ctx.active and c.pose is not None and \
            not reason.startswith('localisation lost')
        self.ground_since = None
        self.range_low_since = None
        self.disarm_t = None
        self.z_low = self.z_low_t = None
        self.watch = LandWatchdog(ctx)
        self.floor_since = None
        self.floor_land = False
        self.low_z = None               # pose z at the last fresh range reading <= land_range_lost_low_m
        if self.descend:
            self.pad_mode = self.PAD
            ctx.pad_landing = self.pad_mode     # in-place (failsafe) stays unclamped, see cmd()
            self.point = ctx.pad_guide.setpoint() if self.pad_mode else (c.pose[0], c.pose[1])
            self.yaw = c.yaw if c.yaw is not None else 0.0
            self.z_cmd = c.pose[2]
            base = ctx.pad_z if ctx.pad_z is not None else c.pose[2] - 2.0
            self.z_floor = base - p.land_floor_below_pad
            self.brake_t, self.slow_since = c.now, None
            self.braking = True
            ctx.out.landing_mode()
            if self.pad_mode:
                g = ctx.pad_guide
                ctx.note('landing on the pad (LIO distance %.2f m, drift est %.2f m) from z %.2f: '
                         'OFFBOARD descent %.1f m/s on FAST-LIO, xy frozen under %.2f m' % (
                             g.dist() or -1.0, c.drift_mag(), self.z_cmd, p.land_descent_rate,
                             p.land_xy_freeze_m))
            else:
                ctx.note('landing in place at (%.2f, %.2f) from z %.2f, ground speed %.2f m/s: '
                         'braking, then OFFBOARD descent %.1f m/s' % (
                             self.point[0], self.point[1], self.z_cmd, c.ground_speed(),
                             p.land_descent_rate))
        elif not c.pilot_latched:
            ctx.out.request_land()

    def update(self):
        self.enter_phase()
        ctx, c, p = self.ctx, self.ctx.c, self.ctx.p
        c.update_pilot(ctx.pad_z, ctx.mode_land_requested)
        confirm_touchdown(ctx)
        if self.descend and not ctx.complete:
            if self.braking:
                slow = c.ground_speed() < p.land_brake_speed
                self.slow_since = (self.slow_since or c.now) if slow else None
                held = c.now - self.brake_t
                if (self.slow_since is not None and c.now - self.slow_since >= 0.5) or \
                        held >= p.land_brake_max_s:
                    self.braking = False
                    ctx.note('braked in %.1f s (ground speed %.2f m/s); descending' % (
                        held, c.ground_speed()))
            else:
                self.z_cmd = max(self.z_floor, self.z_cmd - p.land_descent_rate * ctx.dt)
                # Never run far ahead of the estimate: PX4's speed follows this gap, and run Ac_2
                # fell at 1.2 m/s while the height estimate lagged the command, then flipped on
                # landing. The lead must exceed land_floor_below_pad to still reach the floor.
                if c.pose is not None:
                    self.z_cmd = max(self.z_cmd, c.pose[2] - p.land_max_lead)
            if self.pad_mode:
                self.point = self._pad_xy()
            ctx.cmd(ctx.motion.hold_at((self.point[0], self.point[1], self.z_cmd), self.yaw, traj=6))
            # PX4 disarms itself on landing (COM_DISARM_LAND); if it hasn't, ask. In OFFBOARD with
            # position-only setpoints PX4 1.14's land detector can stay IN_AIR on the ground
            # (verify trial 1, 2026-10-22: TFmini 0.18 m, vz 0, armed for 9 min). So also count it
            # landed once the command has reached the floor (below the pad) and the pose has stopped
            # sinking: a vehicle still in the air would keep descending towards that setpoint.
            z = c.pose[2] if c.pose is not None else None
            if z is not None and (self.z_low is None or z < self.z_low - p.land_still_dz):
                self.z_low, self.z_low_t = z, c.now
            settled = self.z_cmd <= self.z_floor and self.z_low_t is not None and \
                c.now - self.z_low_t >= p.land_disarm_after_s
            fresh = c.range_t is not None and c.now - c.range_t <= p.range_stale_s
            if fresh and c.range <= c.range_lost_low() and c.range_pose_z is not None:
                self.low_z = c.range_pose_z
            lost_low = (not fresh) and self.low_z is not None and z is not None and \
                z <= self.low_z + p.land_range_lost_dz
            calm = calm_and_level(c, p)
            # Forced disarm needs calm + level in every case but PX4's own landed flag.
            on_ground = ((c.landed_state == 1 or (settled and calm)) and
                         self._range_allows_disarm(settled, lost_low))
            on_floor = (fresh and c.range <= c.ground_range()) or lost_low
            if on_floor or on_ground:
                c.touched_down = True
            self.watch.check(descending=not self.braking, on_floor=on_floor)
            # Armed on the floor and nothing disarmed it: let PX4's land detector do it (AUTO.LAND).
            self.floor_since = (self.floor_since or c.now) if (on_floor and c.armed) else None
            if self.floor_since is not None and c.now - self.floor_since >= 3.0 and \
                    not self.floor_land and not c.pilot_latched:
                self.floor_land = True
                ctx.mode_land_requested = True
                ctx.note('armed on the floor for 3 s: requesting AUTO.LAND so PX4 disarms')
                ctx.out.request_land()
            # The rangefinder alone can also say down. Waiting 8 s on the EKF signals left the
            # vehicle armed on the floor with flow stopped (PX4 1.16: under SENS_FLOW_MINHGT) and
            # x/y drifting, and it tipped over (run Me_5).
            if ((fresh and c.range <= c.ground_range()) or lost_low) and calm:
                self.range_low_since = self.range_low_since if self.range_low_since is not None \
                    else c.now
            else:
                self.range_low_since = None
            if self.range_low_since is not None and c.armed and not c.pilot_latched and \
                    c.now - self.range_low_since >= p.land_ground_s and \
                    (self.disarm_t is None or c.now - self.disarm_t >= 2.0):
                self.disarm_t = c.now
                ctx.out.request_disarm()
            self.ground_since = (self.ground_since or c.now) if on_ground else None
            if self.ground_since is not None and c.armed and not c.pilot_latched and \
                    c.now - self.ground_since >= p.land_disarm_after_s and \
                    (self.disarm_t is None or c.now - self.disarm_t >= 2.0):
                self.disarm_t = c.now
                ctx.out.request_disarm()
        return Status.RUNNING           # terminal (see confirm_touchdown)

    def _pad_xy(self):
        """EKF-frame xy of the pad-descent setpoint: pad(LIO) + low-passed (EKF - LIO), frozen once
        the rangefinder is within land_xy_freeze_m of the floor (or has been, or touchdown was
        seen) so the vehicle does not chase on the ground. FAST-LIO stale above that height:
        AUTO.LAND (the PX4 land detector then disarms), like the failsafe's own fallback."""
        ctx, c, p = self.ctx, self.ctx.c, self.ctx.p
        g = ctx.pad_guide
        fresh = c.range_t is not None and c.now - c.range_t <= p.range_stale_s
        if not g.frozen and (c.touched_down or self.low_z is not None or
                             (fresh and c.range <= p.land_xy_freeze_m)):
            g.frozen = True
            ctx.note('xy correction frozen at (%.2f, %.2f), rangefinder %s' % (
                g.last[0], g.last[1], '%.2f m' % c.range if fresh else 'lost'))
        if g.frozen:
            return g.last
        if not c.lio_fresh():
            if not ctx.mode_land_requested and not c.pilot_latched:
                ctx.mode_land_requested = True
                ctx.note('FAST-LIO pose stale for %.1f s during the pad descent: requesting AUTO.LAND'
                         % (c.now - (c.lio_pose_t or c.now)))
                ctx.out.request_land()
            return g.last
        return g.setpoint()

    def _range_allows_disarm(self, settled, lost_low=False):
        """Both "on the ground" signals come from EKF height, so a wrong estimate fakes them: run
        20261106_184153 (PX4 1.16.2) believed it was at -1.69 m and on the ground at a true 3.4 m,
        disarmed and fell. The rangefinder doesn't go through the EKF, so it has the last word.
        Without a fresh reading only PX4's own land detector counts: the node drops readings under
        its range_min, so a stale range is normal on the floor."""
        ctx, c, p = self.ctx, self.ctx.c, self.ctx.p
        fresh = c.range_t is not None and c.now - c.range_t <= p.range_stale_s
        if fresh and c.range > p.land_disarm_max_range:
            if not getattr(self, 'disarm_refused', False):
                self.disarm_refused = True
                ctx.note('disarm refused: rangefinder %.2f m > %.2f m' % (
                    c.range, p.land_disarm_max_range))
            return False
        return fresh or lost_low or c.landed_state == 1


# ------------------------------------------------------------------------------ return branch --
def trail_return_s(ctx, x, y):
    """Estimated seconds to fly home from (x, y) and land: the loop-cut trail length from the
    nearest crumb (never less than 1.3 x the straight line to the pad) at
    camera_search.return_speed_mps, plus return_margin_s and land_allow_s."""
    cs = ctx.p.camera_search
    m = max(ctx.crumbs.return_length(x, y), 1.3 * math.hypot(x, y))
    return m / max(cs['return_speed_mps'], 0.05) + cs['return_margin_s'] + cs['land_allow_s']


class ReturnRequired(Leaf):
    """FUEL completed | mission-clock reserve | mission budget (budget_return) | coverage plateau
    (when armed) | FUEL map frozen (map_frozen_return_s). Latched."""

    @staticmethod
    def _budget_due(ctx, c, p, ms):
        """2026-12-04: True when the exploration must end so the return still fits
        camera_search.max_mission_s (params.budget_return). The crumb estimate is the cheap first
        test; once it says "no time", FUEL's map route home is asked every check_period_s (an
        answer takes 4-66 ms, batch 21) and the last good answer decides, one check period
        ahead, for map_wait_s after it arrived; with none for map_wait_s the crumb estimate
        decides. Never asks the planner while the crumb estimate fits."""
        b = p.budget_return
        if not b['enabled'] or ms is None or c.pose is None or ctx.phase != 'EXPLORATION':
            return False
        st, cs, rp = ctx.budget, p.camera_search, p.return_planner
        cap = cs['max_mission_s']
        fixed = cs['return_margin_s'] + cs['land_allow_s']
        x, y = c.pose[0], c.pose[1]
        if st['trail_t'] is None or c.now - st['trail_t'] >= b['trail_period_s']:
            st['trail_s'], st['trail_t'] = trail_return_s(ctx, x, y), c.now
        if ms + st['trail_s'] < cap:
            st['due_t'] = None
            return False
        if st['due_t'] is None:
            st['due_t'] = c.now
            ctx.note('BUDGET: %.0f s flown + %.0f s crumb-trail return >= %.0f s: checking FUEL\'s '
                     'map route home every %.0f s' % (ms, st['trail_s'], cap, b['check_period_s']))
        sh = c.drift_shift()
        shifted = math.hypot(sh[0], sh[1]) > 1e-3
        dcx, dcy = p.door_wp_camera
        goal = (dcx + rp['goal_inside_m'], dcy)            # FollowBreadcrumbs._goal_inside
        req = st['req']
        if req is not None:
            if getattr(req, 'done', False):
                st['req'] = None
                pts = getattr(req, 'result', None)
                if pts and not shifted and math.hypot(pts[-1][0] - goal[0], pts[-1][1] - goal[1]) \
                        <= rp['goal_tol_m'] + 1e-6:
                    tail = [goal, (dcx + 0.5, dcy), (dcx, dcy), (dcx - 1.0, dcy), (0.0, 0.0)]
                    m = logic.path_length([(q[0], q[1]) for q in pts]) + logic.path_length(tail)
                    st['map_m'], st['map_t'], st['map_xy'] = m, c.now, st['req_xy']
                    st['map_s'] = m / b['route_speed_mps'] + fixed
                    ctx.note('BUDGET: map route %.1f m -> %.0f s return; %.0f s flown' % (
                        m, st['map_s'], ms))
                else:
                    ctx.note('BUDGET: no usable map route (%s)' % (
                        'a drift shift is applied' if shifted else
                        getattr(req, 'error', None) or 'plan misses the goal'))
            elif c.now - st['req_t'] > b['check_period_s']:
                # Nothing waits on it (the tick never holds for it): dropped, asked again below.
                st['req'] = None
                ctx.note('BUDGET: no plan_home answer in %.0f s' % b['check_period_s'])
        if st['req'] is None and not shifted and rp.get('enabled', False) and \
                (st['req_t'] is None or c.now - st['req_t'] >= b['check_period_s']):
            ask = getattr(ctx.out, 'plan_home', None)
            st['req'] = ask((x, y), goal, rp['service'], rp['service_wait_s'],
                            p.cruise_z_camera_init, rp['goal_tol_m']) if ask is not None else None
            st['req_t'], st['req_xy'] = c.now, (x, y)   # none sent: tried again a period later
        # The last good map estimate decides for map_wait_s after it arrived (a failed or late
        # answer in between does not throw it away), grown by the straight distance flown from
        # where it was planned.
        if not shifted and st['map_t'] is not None and c.now - st['map_t'] < b['map_wait_s']:
            moved = math.hypot(x - st['map_xy'][0], y - st['map_xy'][1])
            need = st['map_s'] + moved / b['route_speed_mps']
            if ms + need + b['check_period_s'] < cap:
                return False
            ctx.note('BUDGET: %.0f s flown + %.0f s return (map route %.1f m + %.1f m flown since, '
                     'at %.2f m/s + %.0f s) + %.0f s to the next check >= %.0f s: ending the '
                     'exploration' % (ms, need, st['map_m'], moved, b['route_speed_mps'], fixed,
                                      b['check_period_s'], cap))
            return True
        last = st['due_t'] if st['map_t'] is None else max(st['due_t'], st['map_t'])
        if c.now - last < b['map_wait_s']:
            return False
        ctx.note('BUDGET: no usable map route for %.0f s: %.0f s flown + %.0f s crumb-trail return '
                 '>= %.0f s: ending the exploration' % (c.now - last, ms, st['trail_s'], cap))
        return True

    @staticmethod
    def _map_frozen_long(ctx, c, p):
        """The map has not integrated a scan for map_frozen_return_s while FUEL explores (FUEL
        holds without limit then), OR (2026-11-21) it integrates but its content has not changed
        for map_frozen_return_s while the vehicle travelled >= map_frozen_min_moved_m: the
        12-21 Nov freezes integrated 10 scans/s with an unchanged map for 125-610 s, so the
        integration age alone never fired. Only a fresh /sdf_map/health counts: a stale or absent
        one never triggers (warned, throttled). frozen is legitimately true on the pad and
        landing, hence the EXPLORATION gate. A FUEL without the content fields (older build)
        falls back to the integration age only."""
        if p.map_frozen_return_s <= 0 or ctx.phase != 'EXPLORATION' or not ctx.exploring \
                or ctx.fuel_recovering:
            return False
        age = c.map_health_age()
        if age is None or age > p.map_health_fresh_s:
            last = getattr(ctx, '_map_health_warn_t', None)
            if last is None or c.now - last >= 30.0:
                ctx._map_health_warn_t = c.now
                ctx.note('WARNING /sdf_map/health %s: map-frozen limit inactive'
                         % ('absent' if age is None else 'stale (%.1f s)' % age))
            return False
        if c.map_update_age_s >= p.map_frozen_return_s:
            return True
        ca, cm = c.map_content_age_s, c.map_content_moved_m
        if ca is not None and cm is not None and p.map_frozen_min_moved_m > 0 \
                and ca >= p.map_frozen_return_s and cm >= p.map_frozen_min_moved_m:
            ctx.note('FUEL map content unchanged for %.0f s over %.1f m of travel while scans '
                     'integrate (update age %.1f s)' % (ca, cm, c.map_update_age_s))
            return True
        return False

    def update(self):
        ctx, c, p = self.ctx, self.ctx.c, self.ctx.p
        if ctx.return_reason is None:
            ms = c.mission_s()
            if ctx.exploring and c.exploration_completed and ctx.complete_rearm_t is not None \
                    and c.now - ctx.complete_rearm_t < p.complete_rearm_cooldown_s:
                # A "completed" this soon after a re-arm answers the trigger burst, not a
                # finished exploration (FUEL needs 15 re-checks, ~30 s, to really finish).
                c.exploration_completed = False
            if ctx.exploring and c.exploration_completed:
                pct = c.coverage_pct()
                if ctx.active and ctx.rearm_ready() and \
                        ctx.finish_revive(pct, 'FUEL completed'):
                    # Fixset4 fix 2: FUEL finished with clusters on cooldown (stall-clock retire
                    # cascade). Revived; FUEL sits in FINISH, so re-arm it. The clock-reserve
                    # branch below still bounds the time this can take.
                    ctx.complete_rearm_t = c.now
                    c.exploration_completed = False
                    ctx.rearm_exploration()
                    return Status.FAILURE
                if ctx.active and pct is not None and pct < p.complete_min_coverage_pct and \
                        ctx.complete_rearms < p.complete_rearm_max and ctx.rearm_ready():
                    # Original fix D: FUEL gave up early (baseline run 11: 75%). Re-arm it; its
                    # FINISH state accepts a trigger and plans again on the grown map. The
                    # clock-reserve branch still bounds the time this can take.
                    # Fixset4 fix 3: revive FUEL's retired clusters FIRST (same shared counter
                    # and budget gate as the finish revive above, so never twice for one finish):
                    # re-arming alone does not bring them back.
                    ctx.finish_revive(pct, 'FUEL completed')
                    ctx.complete_rearms += 1
                    ctx.complete_rearm_t = c.now
                    c.exploration_completed = False
                    ctx.rearm_exploration()
                    ctx.note('FUEL completed at %.0f%% coverage (< %.0f%%): re-arming '
                             'exploration %d/%d' % (pct, p.complete_min_coverage_pct,
                                                    ctx.complete_rearms, p.complete_rearm_max))
                    return Status.FAILURE
                ctx.return_reason, ctx.handover_needed = 'FUEL completed', False
                # fixset5 (3 Dec): FUEL is already done, so there is no handshake to wait for,
                # but the stop must still be sent: it locks FUEL against stray triggers (the
                # waypoint_generator self-triggers) and keeps traj_server from resuming
                # /planning/pos_cmd under the return leg now that a re-arm can un-latch it.
                ctx.out.stop_exploration()
            elif (ms is not None and ms >= p.clock_limit_s - p.clock_return_margin_s and
                  ctx.phase in ('ENTRY_SEARCH', 'ENTRY_CONFIRMATION', 'EXPLORATION')):
                ctx.return_reason = 'mission clock reserve'
                fuel_gone = ctx.fuel_recovering or ctx.fuel_lost()
                ctx.handover_needed = ctx.exploring and not fuel_gone
                if fuel_gone:
                    ctx.out.stop_exploration()      # no acknowledgement to wait for
            elif self._budget_due(ctx, c, p, ms):
                # 2026-12-04: same hand-over as the clock reserve.
                ctx.return_reason = 'mission budget'
                fuel_gone = ctx.fuel_recovering or ctx.fuel_lost()
                ctx.handover_needed = ctx.exploring and not fuel_gone
                if fuel_gone:
                    ctx.out.stop_exploration()
            elif ctx.exploring and p.plateau_force and getattr(ctx, 'plateau_would', False):
                ctx.return_reason, ctx.handover_needed = 'coverage plateau', True
            elif self._map_frozen_long(ctx, c, p):
                ctx.return_reason, ctx.handover_needed = 'FUEL map frozen', True
            elif ctx.fuel_recovery_failed is not None:
                ctx.return_reason, ctx.handover_needed = ctx.fuel_recovery_failed, False
            elif not ctx.fuel_recovering and ctx.fuel_lost():
                refusal = ctx.fuel_restart_refusal()
                if refusal is not None:
                    ctx.return_reason, ctx.handover_needed = refusal, False
            if ctx.return_reason is not None and \
                    ctx.return_reason.startswith(('FUEL lost', 'FUEL restart failed')):
                # Nobody to wait for: stop traj_server's stale stream (fix C1) and go.
                ctx.out.stop_exploration()
            if ctx.return_reason is not None:
                ctx.note('RETURN required: ' + ctx.return_reason)
        return Status.SUCCESS if ctx.return_reason is not None else Status.FAILURE


class StopFuelAndWaitHandover(Leaf):
    """EDM request_end_of_exploration + its stop-handshake watchdog."""
    PHASE = 'EXPLORATION'           # the EDM stays in EXPLORATION while it waits

    def initialise(self):
        super(StopFuelAndWaitHandover, self).initialise()
        if self.ctx.handover_needed:
            self.ctx.out.stop_exploration()

    def update(self):
        ctx = self.ctx
        if not ctx.handover_needed:
            return Status.SUCCESS
        self.enter_phase()
        ctx.record_crumb()
        if ctx.c.exploration_completed:
            return Status.SUCCESS
        if self.elapsed() >= ctx.p.plateau_stop_timeout_s:
            ctx.note('FUEL did not acknowledge the stop within %.0f s; returning anyway'
                     % ctx.p.plateau_stop_timeout_s)
            ctx.fuel_stop_unacked = True
            return Status.SUCCESS
        return Status.RUNNING


class CameraSweep(Leaf):
    """2026-11-28 camera sweep: between the end of the exploration and the RETURN, fly to the
    camera-coverage tracker's best viewpoints (/camera_coverage/goals), turn to each goal yaw,
    dwell, and go on while the mission budget allows. BT-only (no EDM original), active mode only.

    Each goal: /planning/plan_home (FUEL's map A*, any goal, snapped within goal_tol_m to a clear
    cell) -> RouteFollower along the route holding the yaw the leg started with (no turning while
    translating) -> turn in place to the goal yaw -> dwell dwell_s. The sweep ends (SUCCESS, and
    FollowBreadcrumbs plans the return from wherever the vehicle is) on: mission_s + estimated
    return >= max_mission_s, max_sweep_s, no goal left, framed_pct >= target_pct, nothing
    reachable unframed, max_plan_failures consecutive failed plans / legs, a FAST-LIO drift
    shift, a stale or missing tracker, an RC pilot. camera_search.enabled false (the default) or
    shadow mode: SUCCESS on the first tick with nothing done, nothing noted, no phase change =
    the RETURN exactly as before."""
    PHASE = 'EXPLORATION'       # FUEL is stopped; the phase name stays (the GCS contract)

    def initialise(self):
        super(CameraSweep, self).initialise()
        self.started = False
        self.stage = None           # select | plan | go | turn | dwell
        self.visited, self.failed = [], []
        self.fails = 0              # consecutive failed plans / legs
        self.pending = None         # (request, sent t)
        self.goal = None
        self.route = None
        self.fol = None
        self.sweep_t0 = None
        self.yaw = None
        self.stage_t = None
        self.hold_xy = None
        self.retry = None           # goal re-asked with a wider snap radius (clearance)
        self.snap_i = 0             # 0 = goal_tol_m, k = goal_snap_radii_m[k - 1]
        self.tol = None             # tolerance of the outstanding request
        self.skipped = []           # goals skipped for clearance (no clear cell within the radius)

    # -- helpers --------------------------------------------------------------------------------
    @staticmethod
    def _wrap(a):
        return math.atan2(math.sin(a), math.cos(a))

    def _return_s(self, x, y):
        """Estimated seconds to fly home from (x, y) and land: the loop-cut trail length from the
        nearest crumb (never less than 1.3 x the straight line to the pad) at return_speed_mps,
        plus return_margin_s and land_allow_s."""
        return trail_return_s(self.ctx, x, y)

    def _stale(self):
        age = self.ctx.c.cam_age()
        return age is None or age > self.ctx.p.camera_search['stale_s']

    def _skip_reason(self):
        ctx, c, cs = self.ctx, self.ctx.c, self.ctx.p.camera_search
        if ctx.return_reason not in cs['after']:
            return 'return reason %r' % ctx.return_reason
        if not ctx.p.return_planner.get('enabled', False):
            return 'return_planner is off (no map route back from an off-trail spot)'
        if ctx.fuel_stop_unacked:
            return 'FUEL did not acknowledge the stop'
        if c.pose is None:
            return 'no pose'
        return self._stop_reason()

    def _stop_reason(self):
        """Why the sweep must not start / go on, or None."""
        ctx, c, cs = self.ctx, self.ctx.c, self.ctx.p.camera_search
        sh = c.drift_shift()
        if math.hypot(sh[0], sh[1]) > 1e-3:
            return 'a drift shift is applied'
        if c.pilot_latched:
            return 'the pilot took over'
        if self._stale():
            return 'camera tracker stale or silent'
        if self.sweep_t0 is not None and c.now - self.sweep_t0 >= cs['max_sweep_s']:
            return 'max_sweep_s %.0f s reached' % cs['max_sweep_s']
        pct = c.cam_framed_pct()
        if pct is not None and pct >= cs['target_pct']:
            return 'framed %.1f %% >= target %.1f %%' % (pct, cs['target_pct'])
        ru = (c.cam_status or {}).get('reachable_unframed')
        if isinstance(ru, (int, float)) and not isinstance(ru, bool) and ru <= 0:
            return 'no reachable unframed cell left'
        if self.fails >= cs['max_plan_failures']:
            return '%d consecutive plan / leg failures' % self.fails
        ms = c.mission_s()
        if ms is None or c.pose is None:
            return 'no mission clock'
        need = self._return_s(c.pose[0], c.pose[1])
        if ms + need >= cs['max_mission_s']:
            return 'budget: %.0f s flown + %.0f s to return >= %.0f s' % (ms, need,
                                                                         cs['max_mission_s'])
        return None

    def _finish(self, why):
        ctx = self.ctx
        ctx.sweeping = False
        ctx.sweep_end_reason = why
        self.stage = None
        ctx.note('CAMERA SWEEP ended after %.0f s, %d goal(s) done: %s' % (
            ctx.c.now - self.sweep_t0, ctx.sweep_goals, why))
        return Status.SUCCESS

    def _hold(self, yaw=None):
        ctx, c = self.ctx, self.ctx.c
        if self.hold_xy is None:
            self.hold_xy = (c.pose[0], c.pose[1])
        ctx.cmd(ctx.motion.hold_at((self.hold_xy[0], self.hold_xy[1], ctx.p.cruise_z_camera_init),
                                   self.yaw if yaw is None else yaw, traj=3))

    def _fail(self, why):
        ctx = self.ctx
        self.fails += 1
        self.failed.append((self.goal['x'], self.goal['y']))
        ctx.note('CAMERA SWEEP goal (%.2f, %.2f) failed (%s); %d/%d' % (
            self.goal['x'], self.goal['y'], why, self.fails,
            ctx.p.camera_search['max_plan_failures']))
        self.stage, self.goal = 'select', None

    def _snap_tol(self, i):
        """Snap radius of attempt i: goal_tol_m, then goal_snap_radii_m."""
        cs = self.ctx.p.camera_search
        radii = [cs['goal_tol_m']] + list(cs.get('goal_snap_radii_m') or ())
        return radii[min(i, len(radii) - 1)]

    def _can_widen(self):
        cs = self.ctx.p.camera_search
        return self.snap_i < len(cs.get('goal_snap_radii_m') or ())

    def _skip_clear(self, why):
        """The goal has no known-free cell with plan_home's min_clear within the widest snap
        radius: skip it (never lower min_clear), note why, go on with the next goal."""
        ctx, g = self.ctx, self.goal
        self.skipped.append((g['x'], g['y']))
        self.failed.append((g['x'], g['y']))        # _pick will not offer it (or a neighbour) again
        ctx.note('CAMERA SWEEP goal (%.2f, %.2f) skipped: %s; %d skipped, next goal' % (
            g['x'], g['y'], why, len(self.skipped)))
        self.stage, self.goal, self.retry, self.snap_i = 'select', None, None, 0

    def _pick(self):
        c, cs = self.ctx.c, self.ctx.p.camera_search
        x, y = c.pose[0], c.pose[1]
        best, best_s = None, None
        for g in c.cam_goals or ():
            if g['gain'] < cs['min_gain']:
                continue
            if any(math.hypot(g['x'] - vx, g['y'] - vy) < cs['visited_radius_m']
                   for vx, vy in self.visited + self.failed):
                continue
            sc = g['gain'] / (math.hypot(g['x'] - x, g['y'] - y) + cs['len_bias_m'])
            if best_s is None or sc > best_s:
                best, best_s = g, sc
        return best

    # -- the tick -------------------------------------------------------------------------------
    def update(self):
        ctx, c, p = self.ctx, self.ctx.c, self.ctx.p
        cs = p.camera_search
        if not self.started:
            if not (cs['enabled'] and ctx.active):
                return Status.SUCCESS               # silent: exactly the old hand-off
            self.sweep_t0 = c.now
            why = self._skip_reason()
            if why is not None:
                ctx.note('CAMERA SWEEP skipped: %s' % why)
                ctx.sweep_end_reason = 'skipped: ' + why
                return Status.SUCCESS
            self.started = True
            self.stage, self.stage_t = 'select', c.now
            self.yaw = c.yaw if c.yaw is not None else 0.0
            ctx.sweeping = True
            ctx.note('CAMERA SWEEP start: framed %s %%, %d goal(s), budget %.0f s (return est. '
                     '%.0f s)' % (c.cam_framed_pct(), len(c.cam_goals or ()), cs['max_mission_s'],
                                  self._return_s(c.pose[0], c.pose[1])))
        self.enter_phase()
        if c.pose is None:
            return Status.RUNNING
        ctx.reloc.check(returning=True)
        why = self._stop_reason()
        if why is not None:
            return self._finish(why)
        stage = self.stage
        if stage == 'select':
            g = self.retry or self._pick()
            if g is None:
                return self._finish('no goal left')
            if self.retry is None:
                self.snap_i = 0
            self.retry = None
            ask = getattr(ctx.out, 'plan_home', None)
            self.goal, self.hold_xy = g, (c.pose[0], c.pose[1])
            self.yaw = c.yaw if c.yaw is not None else self.yaw
            rp = p.return_planner
            self.tol = self._snap_tol(self.snap_i)
            req = ask((c.pose[0], c.pose[1]), (g['x'], g['y']), rp['service'], rp['service_wait_s'],
                      p.cruise_z_camera_init, self.tol) if ask is not None else None
            if req is None:
                self._fail('planner service unavailable')
                return Status.RUNNING
            self.pending, self.stage, self.stage_t = (req, c.now), 'plan', c.now
            self._hold()
        elif stage == 'plan':
            req, t0 = self.pending
            if getattr(req, 'done', False):
                pts, why = getattr(req, 'result', None), getattr(req, 'error', None) or 'empty plan'
            elif c.now - t0 > cs['plan_timeout_s']:
                pts, why = None, 'no answer in %.1f s' % cs['plan_timeout_s']
            else:
                self._hold()
                return Status.RUNNING
            self.pending = None
            g = self.goal
            tol = self.tol if self.tol is not None else cs['goal_tol_m']
            if pts:
                miss = math.hypot(pts[-1][0] - g['x'], pts[-1][1] - g['y'])
                if miss > tol + 1e-6:
                    pts, why = None, 'plan ends %.2f m from the goal' % miss
            if not pts:
                # an EMPTY answer is the service's "no known-free cell with min_clear within tol of
                # the goal": ask again with a wider snap radius, then skip the goal (not a failure).
                # A timeout / missing service is a real failure and is counted as before.
                if why == 'empty plan' and cs.get('goal_snap_radii_m'):
                    if self._can_widen():
                        self.snap_i += 1
                        ctx.note('CAMERA SWEEP goal (%.2f, %.2f): no clear cell within %.2f m; '
                                 'asking again within %.2f m' % (g['x'], g['y'], tol,
                                                                 self._snap_tol(self.snap_i)))
                        self.retry, self.stage = g, 'select'
                        return Status.RUNNING
                    self._skip_clear('no known-free cell with the planner min_clear within %.2f m '
                                     'of it (min_clear not lowered)' % tol)
                    return Status.RUNNING
                self._fail(why)
                return Status.RUNNING
            route = logic.resample([tuple(q) for q in pts], 0.3)
            length = logic.path_length(route)
            sf = p.return_speed_ff
            leg_s = length / max(sf['speed_mps'], 0.05)
            ms = c.mission_s()
            need = self._return_s(route[-1][0], route[-1][1])
            if ms is None or ms + leg_s + cs['dwell_s'] + cs['turn_timeout_s'] + need >= \
                    cs['max_mission_s']:
                return self._finish('budget: goal (%.2f, %.2f) is %.1f m away, %.0f s flown + '
                                    '%.0f s leg + %.0f s to return >= %.0f s' % (
                                        g['x'], g['y'], length, ms or -1.0, leg_s, need,
                                        cs['max_mission_s']))
            self.fol = RouteFollower(sf['speed_mps'], sf['accel_mps2'], sf['corner_speed_mps'],
                                     sf['max_lead_m'])
            pose = (c.pose[0], c.pose[1])
            s_of = self.fol.build([pose] + route)
            self.corners_s = [s_of[1 + k] for k in logic.corner_indices(route, 15.0)]
            self.route, self.leg_t, self.fol_t = route, c.now, c.now
            self.leg_deadline = max(cs['leg_timeout_min_s'],
                                    3.0 * length / max(sf['speed_mps'], 0.05) + 20.0)
            self.stage, self.stage_t = 'go', c.now
            ctx.note('CAMERA SWEEP -> goal (%.2f, %.2f) yaw %.0f deg gain %.1f: %d pts %.1f m' % (
                g['x'], g['y'], math.degrees(g['yaw']), g['gain'], len(route), length))
        elif stage == 'go':
            end = self.route[-1]
            pose = (c.pose[0], c.pose[1])
            if math.hypot(end[0] - pose[0], end[1] - pose[1]) <= cs['accept_m']:
                self.hold_xy = (pose[0], pose[1])
                self.turn_yaw = self.yaw
                self.stage, self.stage_t = 'turn', c.now
                return Status.RUNNING
            if c.now - self.leg_t > self.leg_deadline:
                self.hold_xy = (pose[0], pose[1])
                self._fail('leg timeout %.0f s' % self.leg_deadline)
                return Status.RUNNING
            dt = max(0.0, min(0.5, c.now - self.fol_t))
            self.fol_t = c.now
            q, v = self.fol.step(pose, dt, self.corners_s, None, cs['accept_m'])
            if q is None:
                self._hold()
            else:
                ctx.cmd(ctx.motion.along(q, v, self.yaw, 3, keep_yaw=True))
        elif stage == 'turn':
            err = self._wrap(self.goal['yaw'] - self.turn_yaw)
            step = cs['yaw_rate'] * ctx.dt
            self.turn_yaw = self._wrap(self.turn_yaw + max(-step, min(step, err)))
            self._hold(self.turn_yaw)
            meas = c.yaw if c.yaw is not None else self.turn_yaw
            done = abs(self._wrap(self.goal['yaw'] - meas)) <= math.radians(cs['yaw_tol_deg']) \
                and abs(err) <= step
            if done or c.now - self.stage_t > cs['turn_timeout_s']:
                if not done:
                    ctx.note('CAMERA SWEEP turn to %.0f deg timed out (yaw %.0f deg); dwelling '
                             'anyway' % (math.degrees(self.goal['yaw']), math.degrees(meas)))
                self.stage, self.stage_t = 'dwell', c.now
        elif stage == 'dwell':
            self._hold(self.goal['yaw'])
            if c.now - self.stage_t >= cs['dwell_s']:
                g = self.goal
                self.visited.append((g['x'], g['y']))
                ctx.sweep_goals += 1
                self.fails = 0
                ctx.note('CAMERA SWEEP goal %d (%.2f, %.2f) framed from (%.2f, %.2f), framed %s %%'
                         % (ctx.sweep_goals, g['x'], g['y'], c.pose[0], c.pose[1],
                            c.cam_framed_pct()))
                self.stage, self.goal = 'select', None
        return Status.RUNNING

    def terminate(self, new_status):
        if new_status == Status.INVALID and getattr(self, 'stage', None) is not None:
            self.ctx.sweeping = False
            self.ctx.sweep_end_reason = 'preempted'
            self.stage = None


class FollowBreadcrumbs(Leaf):
    PHASE = 'RETURN'

    def initialise(self):
        super(FollowBreadcrumbs, self).initialise()
        ctx = self.ctx
        ctx.exploring = False
        wps = ctx.crumbs.home_waypoints(*ctx.p.door_wp_camera)
        self.pad0 = ctx.pad_xy or (0.0, 0.0)
        wps[-1] = self.pad0
        # truth = LIO - drift: a point laid when the applied shift was `tag` is at c + (shift - tag)
        # in LIO's frame now; the door and the pad (zero tags) move by the whole shift.
        self.base, self.tags, self.nudge, self._key = list(wps), ctx.crumbs.home_tags(), {}, None
        self.path = logic.ReturnPath(wps, ctx.p.return_accept, ctx.c.now + ctx.p.max_return_duration)
        self.stuck_since = None
        self.backoff = None             # (target x, y, start t) while backing off a wall
        # 2026-11-29 wall-hold escape (any distance to the waypoint), see _check_escape
        self.slow_since = None          # when the stuck_avg_s average speed last fell under stuck_avg_speed
        self.win_i = 0                  # path.i the window belongs to
        self.win = deque()              # (t, x, y, ground speed): the pose window of the stuck checks
        self.escapes = 0                # escapes used in this return
        self.escape_next = 'replan'     # alternates replan -> back-off -> replan ...
        self.escape = None              # (target x, y, start t, start nearest-wall m) while backing off
        self._escape_spent = False
        self.extended = False           # return_extend_s used at least once
        self.ret_ms0 = ctx.c.mission_s()    # mission clock when the return started
        self.extensions = 0             # return_extend_s steps taken (2026-11-29: stepped)
        pad_d = None if ctx.c.pose is None else math.hypot(self.pad0[0] - ctx.c.pose[0],
                                                           self.pad0[1] - ctx.c.pose[1])
        self.ext_ref = (0, pad_d)       # (path index, pad distance) at the last extension step
        # 2026-11-27 route planner (return_planner.enabled; off = the trail exactly as before).
        self.source = 'trail'           # 'map' | 'crumb-graph' | 'trail'
        self.pending = None             # (request, sent t, initial?, goal) while it is answered
        self.replans = 0
        self.plan_backoffs = 0          # stuck back-offs since the current map route was planned
        self.corners, self.dwell = set(), None   # map route: corner indices, (index, since, d, chk_t)
        self.held_accepts, self.held_refused = 0, None   # held-corner acceptances (2026-11-29)
        # 2026-11-27 speed fix 2 (return_speed_ff) and periodic replan (replan_period_s).
        self.follower, self._ff = None, None      # RouteFollower, its polyline bookkeeping
        self.bg, self.bg_t = None, ctx.c.now      # background plan_home (req, sent t, goal)
        self.last_req = None                      # the last plan_home request sent (any kind)
        rp = ctx.p.return_planner
        if not rp.get('enabled', False):
            ctx.note('RETURN: %d waypoints (%d crumbs)' % (len(wps), len(ctx.crumbs.crumbs)))
            return
        if self._shift_applied():
            self._fallback('a drift shift is applied (the map is in the drifted LIO frame)')
            return
        why = self._request_plan(initial=True)
        if why is not None:
            self._fallback(why)

    # ---- route planner (2026-11-27) ----------------------------------------------------------
    # The FUEL map is laid in FAST-LIO's frame like the crumbs, but untagged: once a drift shift
    # is applied its walls are no longer where the shifted waypoints say. So a map route is only
    # planned and flown while no shift is applied; a shift appearing mid-route switches to the
    # tag-compensated crumb graph (or the trail).

    def _shift_applied(self):
        sh = self.ctx.c.drift_shift()
        return math.hypot(sh[0], sh[1]) > 1e-3

    def _goal_inside(self):
        """The door centre moved goal_inside_m into the arena: +x in camera_init (the tail's
        inside point is door_cx + 0.5). Unshifted, like the door tail's base points."""
        dcx, dcy = self.ctx.p.door_wp_camera
        return (dcx + self.ctx.p.return_planner['goal_inside_m'], dcy)

    def _tail(self):
        dcx, dcy = self.ctx.p.door_wp_camera
        return [(dcx + 0.5, dcy), (dcx, dcy), (dcx - 1.0, dcy), self.pad0]

    def _request_plan(self, initial):
        """Ask /planning/plan_home without blocking the tick (the reply is polled in update()).
        Returns None when a request is out, else why none could be sent."""
        ctx, c = self.ctx, self.ctx.c
        rp = ctx.p.return_planner
        if c.pose is None:
            return 'no pose'
        ask = getattr(ctx.out, 'plan_home', None)
        goal = self._goal_inside()
        req = ask((c.pose[0], c.pose[1]), goal, rp['service'], rp['service_wait_s'],
                  ctx.p.cruise_z_camera_init, rp['goal_tol_m']) if ask is not None else None
        if req is None:
            return 'planner service unavailable'
        self.last_req = req
        self.pending = (req, c.now, initial, goal)
        self.hold_xy = (c.pose[0], c.pose[1])
        self.stuck_since = None
        return None

    def _hold_for_plan(self):
        """Fixed-point hold where the request was sent (not position_cmd(0, 0): that creeps
        towards the old integrated setpoint), with the return's trajectory id."""
        ctx, c = self.ctx, self.ctx.c
        self._ff = None                     # holding: the follower restarts from the vehicle
        if ctx.active:
            ctx.cmd(ctx.motion.hold_at((self.hold_xy[0], self.hold_xy[1],
                                        ctx.p.cruise_z_camera_init), c.yaw, traj=3))

    def _poll_plan(self):
        """True once the pending request is settled (route replaced, or fallen back / kept)."""
        req, t0, initial, goal = self.pending
        c, rp = self.ctx.c, self.ctx.p.return_planner
        if getattr(req, 'done', False):
            pts, why = getattr(req, 'result', None), getattr(req, 'error', None) or 'empty plan'
        elif c.now - t0 > rp['call_timeout_s']:
            pts, why = None, 'no answer in %.1f s (request still outstanding)' % rp['call_timeout_s']
        else:
            return False
        self.pending = None
        if pts:
            miss = math.hypot(pts[-1][0] - goal[0], pts[-1][1] - goal[1])
            if miss > rp['goal_tol_m'] + 1e-6:
                pts, why = None, 'plan ends %.2f m from the goal' % miss
            elif self._shift_applied():
                pts, why = None, 'a drift shift was applied while planning'
        if pts:
            self._use_plan(pts, initial)
        elif initial or self._shift_applied():
            self._fallback(why)
        else:
            self.plan_backoffs = 0
            self.ctx.note('RETURN replan %d/%d failed (%s): keeping the current route' % (
                self.replans, rp['max_replans'], why))
        return True

    def _set_route(self, wps, tags, source, accepts=None):
        deadline = self.path.deadline
        self.base, self.tags, self.nudge, self._key = list(wps), list(tags), {}, None
        self.path = logic.ReturnPath(list(wps), self.ctx.p.return_accept, deadline, accepts)
        self.source = source
        self.stuck_since = None
        self.corners, self.dwell = set(), None
        self.ext_ref = (0, self.ext_ref[1])         # a new route counts its index from 0

    def _use_plan(self, pts, initial, note=None):
        ctx, c, rp = self.ctx, self.ctx.c, self.ctx.p.return_planner
        planned = logic.resample([tuple(q) for q in pts], rp['resample_m'])
        tail = self._tail()
        # Planned with no shift applied: zero tags, like the door tail. Corners (turns over
        # 15 deg, and the last planned point) are accepted within interior_accept_m and stop
        # the carrot (_carrot), so they are not cut; straight points and the tail as before.
        n = len(planned)
        corners = set(logic.corner_indices(planned, 15.0)) | {n - 1} | set(range(n, n + len(tail)))
        accepts = [rp['interior_accept_m'] if k in corners and k < n else ctx.p.return_accept
                   for k in range(n + len(tail))]
        self._set_route(planned + tail, [(0.0, 0.0)] * (n + len(tail)), 'map', accepts)
        self.corners = corners
        self.plan_backoffs = 0
        n_trail = len(ctx.crumbs.crumbs)
        if note is not None:
            ctx.note(note)
        elif initial:
            ctx.note('RETURN: planned %d waypoints %.1f m (map A*), trail would be %d crumbs' % (
                len(self.path.wps), logic.path_length(planned), n_trail))
        else:
            ctx.note('RETURN replan %d/%d: planned %d waypoints %.1f m (map A*) from (%.2f, %.2f)'
                     % (self.replans, rp['max_replans'], len(self.path.wps),
                        logic.path_length(planned), c.pose[0], c.pose[1]))

    def _fallback(self, why):
        """No map route: the shortest route over every crumb laid, else the trail as before."""
        ctx, rp = self.ctx, self.ctx.p.return_planner
        cr = ctx.crumbs
        self.bg, self.bg_t = None, ctx.c.now      # periodic replan: first ask replan_period_s on
        g = logic.crumb_graph_route(cr.history, cr.history_tags, self._goal_inside(),
                                    rp['crumb_link_m'])
        tail = self._tail()
        if g is not None:
            pts, tags = g
            self._set_route(list(pts) + tail, list(tags) + [(0.0, 0.0)] * len(tail), 'crumb-graph')
            ctx.note('RETURN: crumb-graph %d waypoints %.1f m (planner: %s), trail would be %d '
                     'crumbs %.1f m' % (len(self.path.wps), logic.path_length(pts), why,
                                        len(cr.crumbs), logic.path_length(cr.crumbs[::-1])))
            return
        wps = cr.home_waypoints(*ctx.p.door_wp_camera)
        wps[-1] = self.pad0
        self._set_route(wps, cr.home_tags(), 'trail')
        ctx.note('RETURN: %d waypoints (%d crumbs) (trail: planner %s, crumb graph has no route)'
                 % (len(self.path.wps), len(cr.crumbs), why))

    def _replan_due(self):
        if self.source != 'map' or self.pending is not None:
            return None
        rp = self.ctx.p.return_planner
        if self.replans >= rp['max_replans']:
            return None
        if self.plan_backoffs >= rp['replan_backoffs']:
            return '%d stuck back-offs' % self.plan_backoffs
        return None

    def update(self):
        self.enter_phase()
        ctx, c, p = self.ctx, self.ctx.c, self.ctx.p
        if c.pose is None:
            return Status.RUNNING
        ctx.reloc.check(returning=True)     # logs alarms; the estimate shifts the pad below
        self._track()
        if self.pending is not None and not self._poll_plan():
            self._hold_for_plan()           # waiting for /planning/plan_home (<= call_timeout_s)
            return Status.RUNNING
        if self.source == 'map' and self._shift_applied():
            self._fallback('a drift shift was applied during the map route')
        self._periodic_replan()
        if self.backoff is None:
            why = self._replan_due()
            if why is not None:
                self.replans += 1
                ctx.note('RETURN replan %d/%d: %s' % (self.replans, p.return_planner['max_replans'],
                                                       why))
                if self._request_plan(initial=False) is None:
                    self._hold_for_plan()
                    return Status.RUNNING
                self.plan_backoffs = 0
        self._refresh()
        if self.backoff is not None:
            bx, by, bt = self.backoff
            if math.hypot(bx - c.pose[0], by - c.pose[1]) < 0.15 or \
                    c.now - bt > p.stuck_backoff_s:
                self.backoff, self.stuck_since = None, None
            else:
                self._ff = None                 # backing off: the follower restarts afterwards
                ctx.cmd(ctx.motion.toward(c.pose, c.yaw, (bx, by), 0.5, 3)[0])
                return Status.RUNNING
        if self.escape is not None:     # 2026-11-29: the slow escape back-off holds the lease
            self._run_escape()
            return Status.RUNNING
        self._corner_dwell()
        r = self.path.update(c.now, c.pose[0], c.pose[1])
        if r == 'timeout' and self._extend():
            r = self.path.update(c.now, c.pose[0], c.pose[1])
            if self.pending is not None:        # stalled: replanning from here, hold meanwhile
                self._hold_for_plan()
                return Status.RUNNING
            if self.escape is not None:
                return Status.RUNNING
        if r == 'timeout':
            ctx.note('RETURN timeout at waypoint %d/%d' % (self.path.i, len(self.path.wps)))
        if r != 'running':
            return Status.SUCCESS
        if ctx.active:
            wp = self.path.wps[self.path.i]
            self._check_stuck(wp)
            if self.backoff is not None:
                self._ff = None
                return Status.RUNNING
            if self._check_escape():
                return Status.RUNNING
            cmd = self._follow_cmd() if self._ff_on() else None
            if cmd is None:
                self._ff = None
                cmd, d = ctx.motion.toward(c.pose, c.yaw, self._carrot(wp), 1.0, 3)
            ctx.cmd(cmd)
        return Status.RUNNING

    # ---- speed fix 2 (2026-11-27): moving reference + velocity feed-forward ------------------
    def _ff_on(self):
        sf = self.ctx.p.return_speed_ff
        return bool(sf.get('enabled', False)) and self.source in sf.get('sources', ()) \
            and self.backoff is None and self.pending is None

    def _follow_cmd(self):
        """RouteFollower on the remaining waypoints (path.wps[path.i:]), rebuilt whenever the
        route, its not-yet-reached coordinates (_refresh, a nudge) or path.i going backwards
        change it. path.i still advances by acceptance radius (path.update, _corner_dwell); the
        reference is not let past a corner that has not been accepted (half its acceptance
        radius), so interior_accept_m keeps meaning "reached, not cut". Interior non-corner
        points the projection has passed are accepted too (on the line, behind the vehicle)."""
        ctx, c, path = self.ctx, self.ctx.c, self.path
        sf = ctx.p.return_speed_ff
        i, wps = path.i, path.wps
        if i >= len(wps):
            return None
        pose = (c.pose[0], c.pose[1])
        f = self._ff
        if f is not None and (f['path'] is not path or i < f['i0']
                              or tuple(wps[i:]) != f['wps'][i - f['i0']:]):
            f = None
        if f is None:
            fol = self.follower
            if fol is None:
                fol = self.follower = RouteFollower(sf['speed_mps'], sf['accel_mps2'],
                                                    sf['corner_speed_mps'], sf['max_lead_m'])
            p0 = pose
            if self._ff is not None and fol.pts:
                q = fol.point(fol.s_ref)
                if math.hypot(q[0] - pose[0], q[1] - pose[1]) <= fol.lead_max + 0.2:
                    p0 = q                  # keep the reference where it was (continuity)
            keep = self._ff is not None
            s_of = fol.build([p0] + list(wps[i:]), keep_speed=keep)
            f = self._ff = {'path': path, 'i0': i, 'wps': tuple(wps[i:]), 's': s_of[1:],
                            't': c.now}
        fol = self.follower
        dt = max(0.0, min(0.5, c.now - f['t']))
        f['t'] = c.now
        i0, s_wp = f['i0'], f['s']
        corners_s = [s_wp[j - i0] for j in sorted(self.corners) if j >= i]
        s_max = None
        for j in range(i, len(wps)):
            if j in self.corners:
                acc = path.accept if path.accepts is None else path.accepts[j]
                s_max = s_wp[j - i0] + 0.5 * acc
                break
        stop_m = path.accept if path.accepts is None else path.accepts[-1]
        q, v = fol.step(pose, dt, corners_s, s_max, stop_m)
        # Interior points the projection has passed (not corners, not the last point).
        while path.i < len(wps) - 1 and path.i not in self.corners and \
                fol.s_veh > s_wp[path.i - i0] + 0.05:
            path.i += 1
        return ctx.motion.along(q, v, c.yaw, 3)

    # ---- periodic replan (2026-11-27) ----------------------------------------------------------
    def _periodic_replan(self):
        """Crumb-graph / trail route: every replan_period_s ask /planning/plan_home in the
        background (the tick never waits); a verified map route shorter than what is left of
        the current route by replan_min_gain_m replaces it (only with no drift shift applied)."""
        ctx, c, rp = self.ctx, self.ctx.c, self.ctx.p.return_planner
        per = float(rp.get('replan_period_s', 0.0))
        if not rp.get('enabled', False) or per <= 0.0 or self.source not in ('crumb-graph', 'trail'):
            self.bg = None
            return
        if self.bg is not None:
            req, t0, goal = self.bg
            if getattr(req, 'done', False):
                self.bg, self.bg_t = None, c.now
                self._consider_switch(getattr(req, 'result', None),
                                      getattr(req, 'error', None) or 'empty plan', goal)
            elif c.now - t0 > rp['call_timeout_s']:
                self.bg, self.bg_t = None, c.now
                ctx.note('RETURN periodic replan: no answer in %.1f s: keeping the %s route'
                         % (rp['call_timeout_s'], self.source))
            return
        if self.backoff is not None or self.pending is not None or c.pose is None or \
                self._shift_applied() or c.now - self.bg_t < per:
            return
        # FUEL must be done (completed / acknowledged the stop / gone): a stop handshake that
        # timed out may leave it exploring in the same single-threaded node. And never stack a
        # request on one still running in the service (even one the tree timed out).
        if getattr(ctx, 'fuel_stop_unacked', False) and not c.exploration_completed:
            return
        if self.last_req is not None and not getattr(self.last_req, 'done', True):
            return
        ask = getattr(ctx.out, 'plan_home', None)
        self.bg_t = c.now
        if ask is None:
            return
        goal = self._goal_inside()
        req = ask((c.pose[0], c.pose[1]), goal, rp['service'], rp['service_wait_s'],
                  ctx.p.cruise_z_camera_init, rp['goal_tol_m'])
        if req is not None:
            self.bg = (req, c.now, goal)
            self.last_req = req

    def _remaining_route_m(self):
        """What is left of the current route up to the door tail's first point."""
        c, wps, i = self.ctx.c, self.path.wps, self.path.i
        n = len(wps) - len(self._tail())
        if i >= n:
            return None
        return (math.hypot(wps[i][0] - c.pose[0], wps[i][1] - c.pose[1])
                + logic.path_length(wps[i:n + 1]))

    def _consider_switch(self, pts, why, goal):
        ctx, c, rp = self.ctx, self.ctx.c, self.ctx.p.return_planner
        src = self.source
        if pts:
            miss = math.hypot(pts[-1][0] - goal[0], pts[-1][1] - goal[1])
            if miss > rp['goal_tol_m'] + 1e-6:
                pts, why = None, 'plan ends %.2f m from the goal' % miss
            elif self._shift_applied():
                pts, why = None, 'a drift shift is applied'
        if not pts:
            ctx.note('RETURN periodic replan: no map route (%s): keeping the %s route' % (why, src))
            return
        # Planned from the pose at request time (up to call_timeout_s old): start at the
        # vehicle's projection on its first 1.5 m instead of turning back to that pose.
        pts = trim_to_pose(pts, (c.pose[0], c.pose[1]), 1.5)
        rem = self._remaining_route_m()
        if rem is None:
            return                          # already on the door tail
        t0 = self._tail()[0]
        new = (math.hypot(pts[0][0] - c.pose[0], pts[0][1] - c.pose[1])
               + logic.path_length([tuple(q) for q in pts])
               + math.hypot(t0[0] - pts[-1][0], t0[1] - pts[-1][1]))
        gain = rem - new
        if gain < rp['replan_min_gain_m']:
            ctx.note('RETURN periodic replan: map route %.1f m vs %.1f m left on the %s route: '
                     'keeping it' % (new, rem, src))
            return
        self._use_plan(pts, False, note='RETURN periodic replan: map route %.1f m replaces the '
                       '%s route (%.1f m left), from (%.2f, %.2f)' % (
                           new, src, rem, c.pose[0], c.pose[1]))

    def _carrot(self, wp):
        """Map route: aim at the farthest planned point within the 1.0 m lead, never past the
        next corner (a straight run to it stays on the planned line, and the corner itself is
        reached within interior_accept_m before turning). Elsewhere, the current waypoint."""
        if self.source != 'map' or not self.corners:
            return wp
        c, i, wps = self.ctx.c, self.path.i, self.path.wps
        best = i
        for j in range(i, len(wps)):
            if math.hypot(wps[j][0] - c.pose[0], wps[j][1] - c.pose[1]) > 1.0:
                break
            best = j
            if j in self.corners:
                break
        return wps[best]

    def _corner_dwell(self):
        """A corner the vehicle cannot get within interior_accept_m of (held off by the guard)
        is taken as reached after corner_dwell_s within return_accept, instead of hovering.
        2026-11-29: also within corner_hold_accept_m (the guard keeps the centre ~0.4 m off a wall
        while the planned corner sits ~0.2 m from the true wall, slow_return_rca) when the vehicle
        is not closing in and the straight segment to the next waypoint keeps min_clear_m."""
        c, p, i = self.ctx.c, self.ctx.p, self.path.i
        rp = p.return_planner
        if self.source != 'map' or i not in self.corners or i >= len(self.path.wps):
            self.dwell = None
            return
        wp = self.path.wps[i]
        d = math.hypot(wp[0] - c.pose[0], wp[1] - c.pose[1])
        held_r = max(float(rp.get('corner_hold_accept_m', 0.0)), p.return_accept)
        if i >= len(self.path.wps) - 1:         # the pad itself is never "held-accepted"
            held_r = p.return_accept
        if d >= held_r:
            self.dwell = None
            return
        if self.dwell is None or self.dwell[0] != i:
            self.dwell = (i, c.now, d, 0.0)
            return
        _, t0, d0, chk_t = self.dwell
        if d >= p.return_accept and d0 - d >= rp.get('corner_hold_closing_m', 0.1):
            self.dwell = (i, c.now, d, 0.0)     # still closing in: not held
            return
        if c.now - t0 < rp['corner_dwell_s']:
            return
        if d < p.return_accept:
            self.path.i += 1
            self.dwell = None
            return
        if c.now - chk_t < 1.0 and chk_t > 0.0:     # the clearance scan is not free: 1 Hz
            return
        ok, why = self._held_corner_clear(i)
        self.dwell = (i, t0, d0, c.now)
        if ok:
            self.held_accepts += 1
            self.ctx.note('RETURN held-corner accept: corner %d/%d (%.2f, %.2f) held %.2f m off for '
                          '%.0f s, advancing (%s)' % (i, len(self.path.wps), wp[0], wp[1], d,
                                                      c.now - t0, why))
            self.path.i += 1
            self.dwell = None
        elif not self.held_refused or self.held_refused != (i, why):
            self.held_refused = (i, why)
            self.ctx.note('RETURN held-corner NOT accepted: corner %d/%d held %.2f m off for %.0f s: '
                          '%s' % (i, len(self.path.wps), d, c.now - t0, why))

    def _held_corner_clear(self, i):
        """(ok, why): the straight segment from the vehicle to waypoint i+1 keeps
        return_planner.min_clear_m from every occupied /map_2d point. Without a map: only when
        that waypoint lies within 1.0 m of the corner along the route."""
        c, rp = self.ctx.c, self.ctx.p.return_planner
        wps = self.path.wps
        if i + 1 >= len(wps):
            return False, 'no next waypoint'
        ax, ay = c.pose[0], c.pose[1]
        bx, by = wps[i + 1]
        mc = float(rp['min_clear_m'])
        c.wall_push(ax, ay, 1.0)                    # decodes the latest /map_2d into c.occ_pts
        pts = c.occ_pts
        if not pts:
            gap = math.hypot(bx - wps[i][0], by - wps[i][1])
            if gap <= 1.0:
                return True, 'no map, next waypoint %.2f m along the route' % gap
            return False, 'no map and the next waypoint is %.2f m (> 1.0 m) along the route' % gap
        age = float(rp.get('corner_hold_map_age_s', 5.0))
        if c.occ_t is not None and c.now - c.occ_t > age:
            return False, 'map stale (/map_2d older than %.0f s)' % age
        lo_x, hi_x = min(ax, bx) - mc, max(ax, bx) + mc
        lo_y, hi_y = min(ay, by) - mc, max(ay, by) + mc
        near = [q for q in pts if lo_x <= q[0] <= hi_x and lo_y <= q[1] <= hi_y]
        L = math.hypot(bx - ax, by - ay)
        n = max(1, int(math.ceil(L / 0.05)))
        worst = None
        for k in range(n + 1):
            f = k / float(n)
            dm = logic.nearest_obstacle(near, ax + f * (bx - ax), ay + f * (by - ay), mc)
            if dm is not None and (worst is None or dm < worst):
                worst = dm
        if worst is not None:
            return False, 'the segment to waypoint %d passes %.2f m from a mapped wall (< %.2f m)' \
                % (i + 1, worst, mc)
        return True, 'segment to waypoint %d keeps >= %.2f m from the map' % (i + 1, mc)

    def _extend(self):
        """RETURN deadline hit while still far from the pad: give return_extend_s more along the
        remaining waypoints instead of handing a straight line to the pad to AlignOverPad (run
        20261122_183152 flew 4.4 m that way through the passages, 152801 ended 2.94 m off).
        2026-11-29: repeated in return_extend_s steps while the return progresses (path index advanced
        or >= return_extend_progress_m closer to the pad since the last step), up to
        min(clock_limit_s, max(camera_search.max_mission_s, return start + max_return_duration +
        return_extend_s)) - land_allow_s. A stalled step replans from the current pose first (or backs off the wall
        when no planner answers) and continues. Never hands over farther than return_extend_min_m
        from the pad before the cap: descending in place there is the last resort."""
        ctx, c, p = self.ctx, self.ctx.c, self.ctx.p
        if p.return_extend_s <= 0.0:
            return False
        pad = self.path.wps[-1]
        d = math.hypot(pad[0] - c.pose[0], pad[1] - c.pose[1])
        if d <= p.return_extend_min_m:
            return False
        step = p.return_extend_s
        ms = c.mission_s()
        if ms is not None:
            t0 = self.ret_ms0 if self.ret_ms0 is not None else ms
            cap = min(p.clock_limit_s, max(float(p.camera_search['max_mission_s']),
                                           t0 + p.max_return_duration + p.return_extend_s)) \
                - p.land_allow_s
            left = cap - ms
            if left <= 0.0:
                ctx.note('RETURN deadline at waypoint %d/%d, %.1f m from the pad: mission cap %.0f s '
                         '(hard limit %.0f s less %.0f s to land) reached, no more extensions (last '
                         'resort)' % (self.path.i, len(self.path.wps), d, cap, p.clock_limit_s,
                                      p.land_allow_s))
                return False
            step = min(step, left)
        elif self.extensions >= 10:
            return False
        ref_i, ref_d = self.ext_ref
        adv = self.path.i - ref_i
        drop = None if ref_d is None else ref_d - d
        progress = ref_d is None or adv > 0 or drop >= p.return_extend_progress_m
        self.ext_ref = (self.path.i, d)
        self.extended = True
        self.extensions += 1
        self.path.deadline = c.now + step
        head = 'RETURN deadline at waypoint %d/%d, %.1f m from the pad' % (
            self.path.i, len(self.path.wps), d)
        if progress:
            ctx.note('%s: %.0f s more along the remaining waypoints (extension %d, progress: %d '
                     'waypoints, %s m closer)' % (head, step, self.extensions, adv,
                                                    '%.1f' % drop if drop is not None else '?'))
            return True
        ctx.note('%s: stalled (%d waypoints, %s m closer since the last step): %.0f s more after a '
                 'replan (extension %d)' % (head, adv, '%.1f' % drop if drop is not None else '?',
                                            step, self.extensions))
        self.slow_since = None
        if ctx.p.return_planner.get('enabled', False) and self.pending is None and \
                self._request_plan(initial=False) is None:
            ctx.note('RETURN stalled at the deadline: replanning from the current pose (plan_home)')
        elif self.pending is None and self.escape is None:
            self._start_escape_backoff('RETURN stalled at the deadline')
        return True

    def _refresh(self):
        """Re-aim every waypoint not yet reached at the current applied drift shift."""
        c = self.ctx.c
        sh = c.drift_shift()
        key = (sh, self.path.i, tuple(sorted(self.nudge.items())))
        if key == self._key:
            return
        self._key = key
        wps = self.path.wps
        for i in range(self.path.i, len(wps)):
            bx, by = self.base[i]
            tx, ty = self.tags[i]
            nx, ny = self.nudge.get(i, (0.0, 0.0))
            wps[i] = (bx + nx + sh[0] - tx, by + ny + sh[1] - ty)

    def _track(self):
        """Pose window for the stuck checks (2026-11-29). Not collected, and dropped, while a plan is
        pending, a back-off or escape runs, relocalising or the pilot flies: those are not a hold."""
        ctx, c, p = self.ctx, self.ctx.c, self.ctx.p
        if self.pending is not None or self.backoff is not None or self.escape is not None or \
                ctx.relocalising or c.pilot_latched:
            self.win.clear()
            self.slow_since = None
            return
        if self.path.i != self.win_i:       # a waypoint was reached: moving on, not held (tight corners)
            self.win.clear()
            self.win_i = self.path.i
        self.win.append((c.now, c.pose[0], c.pose[1], c.ground_speed()))
        keep = max(p.stuck_hold_s, p.stuck_avg_s)
        while len(self.win) > 1 and self.win[1][0] <= c.now - keep:
            self.win.popleft()

    def _stalled(self):
        """(spread_m or None, avg_speed or None): spread = largest distance of the window's poses
        from their centroid when the window spans stuck_hold_s and it is under stuck_disp_m (else
        None); avg_speed = the stuck_avg_s mean ground speed when it is under stuck_avg_speed and the
        vehicle is farther than stuck_near_pad_m from the final pad goal (else None)."""
        c, p, w = self.ctx.c, self.ctx.p, self.win
        if len(w) < 2:
            return None, None
        span = c.now - w[0][0]
        spread = avg = None
        if span >= p.stuck_hold_s - 0.3:
            cx = sum(q[1] for q in w) / len(w)
            cy = sum(q[2] for q in w) / len(w)
            s = max(math.hypot(q[1] - cx, q[2] - cy) for q in w)
            if s < p.stuck_disp_m:
                spread = s
        if span >= p.stuck_avg_s - 0.3:
            recent = [q[3] for q in w if q[0] >= c.now - p.stuck_avg_s]
            pad = self.path.wps[-1]
            if recent and math.hypot(pad[0] - c.pose[0], pad[1] - c.pose[1]) > p.stuck_near_pad_m:
                m = sum(recent) / len(recent)
                if m < p.stuck_avg_speed:
                    avg = m
        return spread, avg

    def _check_stuck(self, wp):
        """Commanded onward but not moving = pressed on a wall (2026-10-18: 13-65 s of it ended
        both return-leg crashes). Back off away from the nearest /map_2d walls and nudge the
        waypoint the same way, so the next attempt passes further from them."""
        ctx, c, p = self.ctx, self.ctx.c, self.ctx.p
        if not p.stuck_check or ctx.stuck_backoffs >= p.stuck_backoffs_max:
            return
        d = math.hypot(wp[0] - c.pose[0], wp[1] - c.pose[1])
        if d < p.stuck_min_dist or not (c.ground_speed() < p.stuck_speed or
                                        self._stalled() != (None, None)):
            self.stuck_since = None
            return
        self.stuck_since = self.stuck_since or c.now
        if c.now - self.stuck_since < p.stuck_s:
            return
        push = c.wall_push(c.pose[0], c.pose[1], p.stuck_wall_radius)
        src = 'map walls'
        if push is None:                # no wall mapped close: back away from the waypoint
            push = ((c.pose[0] - wp[0]) / d, (c.pose[1] - wp[1]) / d)
            src = 'the waypoint direction'
        m = p.stuck_backoff_m
        self.backoff = (c.pose[0] + m * push[0], c.pose[1] + m * push[1], c.now)
        i = self.path.i
        nx, ny = self.nudge.get(i, (0.0, 0.0))
        self.nudge[i] = (nx + m * push[0], ny + m * push[1])
        self.path.wps[i] = (wp[0] + m * push[0], wp[1] + m * push[1])
        ctx.stuck_backoffs += 1
        if self.source == 'map':
            self.plan_backoffs += 1
        ctx.note('RETURN stuck %.0f s at (%.2f, %.2f), %.2f m short of waypoint %d/%d: backing '
                 'off %.1f m away from %s (%d/%d)' % (
                     c.now - self.stuck_since, c.pose[0], c.pose[1], d, i, len(self.path.wps),
                     m, src, ctx.stuck_backoffs, p.stuck_backoffs_max))
        self.stuck_since = None

    # ---- return wall-hold escape (2026-11-29) -------------------------------------------------
    def _check_escape(self):
        """Held (2026-11-29: pose spread < stuck_disp_m over stuck_hold_s, or the stuck_avg_s mean
        speed < stuck_avg_speed for stuck_hold_s away from the pad; was: continuous ground speed
        under stuck_speed) at ANY distance to the waypoint
        (_check_stuck ignores the last stuck_min_dist m and so never fires on a wall-hold next to
        a waypoint: batch10 run 4 sat at < 0.02 m/s for 67 % of its return). Escapes alternate:
        a replan from the current pose, then (still held another stuck_hold_s) a slow back-off
        away from the nearest wall, at most stuck_escape_max per return. True = this tick's
        command was given here (plan pending / back-off started)."""
        ctx, c, p = self.ctx, self.ctx.c, self.ctx.p
        if not p.stuck_escape or p.stuck_escape_max <= 0:
            return False
        if self.pending is not None or self.backoff is not None or self.escape is not None or \
                ctx.relocalising or c.pilot_latched:
            self.slow_since = None
            return False
        spread, avg = self._stalled()
        slow = c.ground_speed() < p.stuck_speed     # the old instant test stays (added to, not replaced)
        if avg is None and not slow:
            self.slow_since = None
        elif self.slow_since is None:
            self.slow_since = c.now
        avg_held = 0.0 if self.slow_since is None else c.now - self.slow_since
        if spread is not None:
            held = c.now - self.win[0][0]
            why = 'pose spread %.2f m < %.2f m over %.0f s' % (spread, p.stuck_disp_m, held)
        elif (slow or avg is not None) and avg_held >= p.stuck_hold_s:
            held = avg_held
            why = ('ground speed < %.2f m/s' % p.stuck_speed) if slow else \
                '%.0f s mean speed %.2f m/s < %.2f m/s' % (p.stuck_avg_s, avg, p.stuck_avg_speed)
        else:
            return False
        if self.escapes >= p.stuck_escape_max:
            if not self._escape_spent:
                self._escape_spent = True
                ctx.note('RETURN ESCAPE budget spent (%d/%d): held %.0f s at (%.2f, %.2f), leaving '
                         'it to the stuck check and the return timeout' % (
                             self.escapes, p.stuck_escape_max, held, c.pose[0], c.pose[1]))
            return False
        self.escapes += 1
        self.slow_since = None
        self.win.clear()
        tag = 'RETURN ESCAPE %d/%d: held %.0f s (%s) at (%.2f, %.2f), waypoint %d/%d' % (
            self.escapes, p.stuck_escape_max, held, why, c.pose[0], c.pose[1],
            self.path.i, len(self.path.wps))
        if self.escape_next == 'replan':
            self.escape_next = 'backoff'
            if ctx.p.return_planner.get('enabled', False) and \
                    self._request_plan(initial=False) is None:
                ctx.note(tag + ': replanning from the current pose (plan_home)')
                self._hold_for_plan()
                return True
            ctx.note(tag + ': no planner, going straight to the back-off')
        self.escape_next = 'replan'
        return self._start_escape_backoff(tag)

    def _start_escape_backoff(self, tag):
        ctx, c, p = self.ctx, self.ctx.c, self.ctx.p
        x, y = c.pose[0], c.pose[1]
        push = c.wall_push(x, y, p.stuck_wall_radius)       # also refreshes c.occ_pts
        tgt, src = None, None
        if push is not None:
            tgt = logic.safe_backoff(x, y, c.occ_pts, push, p.stuck_escape_backoff_m,
                                     p.stuck_wall_radius)
            src = 'away from the nearest wall'
        else:                                               # no wall mapped near: the flown trail
            route = ctx.crumbs.backoff_route(x, y, p.stuck_escape_backoff_m, tag=c.drift_shift())
            if route:
                tgt, src = route[-1], 'back along the flown trail'
        if tgt is None:
            ctx.note(tag + ': back-off impossible (every direction away from the wall is blocked '
                     'or leads toward one); staying put')
            return False
        d0 = logic.nearest_obstacle(c.occ_pts, x, y, p.stuck_wall_radius)
        self.escape = (tgt[0], tgt[1], c.now, d0)
        self._ff = None
        ctx.note(tag + ': backing off %.2f m %s at <= %.2f m/s' % (
            math.hypot(tgt[0] - x, tgt[1] - y), src, p.stuck_escape_speed))
        return True

    def _run_escape(self):
        ctx, c, p = self.ctx, self.ctx.c, self.ctx.p
        tx, ty, t0, d0 = self.escape
        x, y = c.pose[0], c.pose[1]
        why = None
        if math.hypot(tx - x, ty - y) < 0.1:
            why = 'done'
        elif c.now - t0 > p.stuck_escape_timeout_s:
            why = 'timed out after %.0f s' % p.stuck_escape_timeout_s
        elif c.pilot_latched:
            why = 'the pilot took over'
        else:
            dn = logic.nearest_obstacle(c.occ_pts, x, y, p.stuck_wall_radius)
            if d0 is not None and dn is not None and dn < d0 - 0.05:
                why = 'aborted: %.2f m from a wall, closer than the %.2f m it started at' % (dn, d0)
        if why is not None:
            self.escape, self.slow_since, self.stuck_since = None, None, None
            ctx.note('RETURN ESCAPE back-off %s at (%.2f, %.2f)' % (why, x, y))
            return
        self._ff = None
        ctx.cmd(ctx.motion.toward(c.pose, c.yaw, (tx, ty), min(p.stuck_escape_speed, 0.3), 3,
                                  keep_yaw=True)[0])

    def terminate(self, new_status):
        if new_status == Status.INVALID:
            self.ctx.reloc.cancel()


class AlignOverPad(Leaf):
    PHASE = 'DESCEND'

    def initialise(self):
        super(AlignOverPad, self).initialise()
        self.settled_since = None
        self.watch = LandWatchdog(self.ctx)
        self.hist = deque()             # (t, x, y) FAST-LIO poses over the last align_avg_s
        self.near_since = None

    def _avg_dist(self, g):
        """Distance from the pad to the FAST-LIO position averaged over align_avg_s, and whether the
        window is filled enough (half of it) to judge the hand-off on. The vehicle circles its
        setpoint with ~0.13 m sd per axis (22 Nov runs), so single samples rarely sit inside a
        0.1 m circle while the average does."""
        p, c = self.ctx.p, self.ctx.c
        if not self.hist or self.hist[-1][0] != c.lio_pose_t:
            self.hist.append((c.lio_pose_t, c._lio_now[0], c._lio_now[1]))
        while self.hist and self.hist[0][0] <= c.now - p.align_avg_s:
            self.hist.popleft()
        if not self.hist:
            return g.dist(), False
        n = float(len(self.hist))
        mx = sum(h[1] for h in self.hist) / n
        my = sum(h[2] for h in self.hist) / n
        t = g.pad_lio_target()
        full = self.hist[-1][0] - self.hist[0][0] >= 0.5 * p.align_avg_s
        return math.hypot(mx - t[0], my - t[1]), full

    def update(self):
        self.enter_phase()
        ctx, c, p = self.ctx, self.ctx.c, self.ctx.p
        c.update_pilot(ctx.pad_z, ctx.mode_land_requested)
        if self.watch.check():
            return Status.SUCCESS       # AUTO.LAND requested: hand over to LandAndConfirm
        g = ctx.pad_guide
        # land_mode offboard with FAST-LIO fresh: close the approach on FAST-LIO's distance to the
        # recorded pad (EKF - LIO compensated setpoint), tight hand-off, then the OFFBOARD descent.
        # Otherwise the old EKF hand-off to AUTO.LAND (PX4 1.16 locks the x/y it starts from, where
        # 1.14 flew on to the takeoff point: run 20261106_180756 landed 0.63 m off the pad).
        guided = p.land_mode == 'offboard' and g.lio_ok()
        d = g.dist()
        accept, speed, settle, timeout = (
            (p.align_accept_m, p.align_settle_speed, p.align_settle_s, p.align_timeout_s) if guided
            else (p.descend_accept, p.descend_settle_speed, p.descend_settle_s, p.descend_timeout))
        dj, ready = d, True             # the distance the hand-off and the timeout are judged on
        averaged = guided and p.align_avg_s > 0.0
        if averaged:
            dj, ready = self._avg_dist(g)
        else:
            self.hist.clear()
        if dj is not None and ready and dj <= accept and c.speed <= speed:
            if self.settled_since is None:
                self.settled_since = c.now
            if c.now - self.settled_since >= settle:
                if averaged:
                    ctx.note('DESCEND aligned: %.2f m from the pad (%.1f s average), now %.2f m' % (
                        dj, p.align_avg_s, d if d is not None else -1.0))
                return Status.SUCCESS
        else:
            self.settled_since = None
        if guided and d is not None and p.align_near_m > 0.0 and d <= p.align_near_m and \
                self.near_since is None:
            self.near_since = c.now
        if guided and p.align_far_extra_s > 0.0:
            # The 20 s are for settling over the pad: count them from first within align_near_m,
            # with a cap while still farther out (a late arrival, run 20261122_183152: 4.4 m).
            near_t = c.now - self.near_since if self.near_since is not None else 0.0
            timed_out = near_t >= timeout or self.elapsed() >= timeout + p.align_far_extra_s
        else:
            timed_out = self.elapsed() >= timeout
        if timed_out:
            ctx.note('DESCEND timeout %.2f m from the pad (judged %.2f m); landing here' % (
                d or -1, dj if dj is not None else -1.0))
            if guided and dj is not None and dj > p.align_chase_max_m and c.pose is not None:
                # Not converging: do not chase the pad at low height, come down where we are.
                g.hold = (c.pose[0], c.pose[1])
                ctx.note('%.2f m from the pad (> %.2f m): descending in place' % (
                    dj, p.align_chase_max_m))
            return Status.SUCCESS
        if ctx.active and c.pose is not None:
            if guided:
                tgt = g.setpoint()
            else:
                tgt = g.pad_ekf()
            cmd, _ = ctx.motion.toward(c.pose, c.yaw, tgt, 0.6, 4)
            ctx.cmd(cmd)
        return Status.RUNNING


class LandAndConfirm(ExecuteFailsafe):
    """Touchdown. land_mode offboard (default): descend from the pad hand-off in OFFBOARD with the
    failsafe's descent (z ramp, lead limit, floor/range/land-detector disarm, watchdog), the xy
    setpoint closed on FAST-LIO (PadGuide) and frozen near the floor. AUTO.LAND instead when
    land_mode is 'auto', FAST-LIO is stale at the hand-off, or the landing watchdog already asked
    for it."""
    PHASE = 'LAND'
    PAD = True

    def initialise(self):
        ctx, c, p = self.ctx, self.ctx.c, self.ctx.p
        self.legacy = not (p.land_mode == 'offboard' and ctx.active and c.pose is not None and
                           ctx.pad_guide.lio_ok() and not ctx.mode_land_requested and
                           not c.pilot_latched)
        if not self.legacy:
            super(LandAndConfirm, self).initialise()
            return
        Leaf.initialise(self)
        ctx.landing = True
        if p.land_mode == 'offboard' and ctx.active and not ctx.mode_land_requested and \
                not c.pilot_latched:
            ctx.note('pad descent unavailable (no recorded LIO pad or FAST-LIO stale): AUTO.LAND')
        ctx.mode_land_requested = True          # the mode is AUTO.LAND by design from here
        if not c.pilot_latched:
            ctx.out.request_land()

    def update(self):
        if not self.legacy:
            return super(LandAndConfirm, self).update()
        self.enter_phase()
        confirm_touchdown(self.ctx)
        return Status.RUNNING           # terminal (see confirm_touchdown)


# ----------------------------------------------------------------------------- normal mission --
def record_pad(ctx):
    """Pad x/y in both frames from the vehicle sitting on it. FAST-LIO's origin is ~0.09 m from the
    pad (init transient), the EKF's ~0.1 m on the other side of it; landing on (0, 0) carried both
    into the pad error."""
    c = ctx.c
    if c.pose is not None:
        ctx.pad_xy = (float(c.pose[0]), float(c.pose[1]))
    if c.lio_fresh():
        ctx.pad_lio = (float(c._lio_now[0]), float(c._lio_now[1]))


class PreflightGate(Leaf):
    """EDM: the vehicle must be seen on the pad, on the ground, before anything is accepted."""
    PHASE = 'TAKEOFF'

    def update(self):
        self.enter_phase()
        c, ctx = self.ctx.c, self.ctx
        if c.pose is None:
            return Status.RUNNING
        if c.dist_to_pad() < ctx.p.pad_radius and c.pose[2] < 0.5:
            ctx.pad_z = float(c.pose[2])
            record_pad(ctx)
            ctx.note('on the pad (z %.2f, EKF xy (%.2f, %.2f), LIO xy %s)' % (
                ctx.pad_z, ctx.pad_xy[0], ctx.pad_xy[1],
                '(%.2f, %.2f)' % ctx.pad_lio if ctx.pad_lio else 'n/a'))
            return Status.SUCCESS
        return Status.RUNNING


class ArmAndClimb(Leaf):
    """Phase 3b ports test_takeoff.sh's arm/OFFBOARD/climb here; Phase 2 observes the climb."""
    PHASE = 'TAKEOFF'

    def update(self):
        self.enter_phase()
        c, ctx = self.ctx.c, self.ctx
        if c.pose is None:
            return Status.RUNNING
        if not c.armed:
            record_pad(ctx)             # FAST-LIO settles in the first seconds; keep the latest
        elif not getattr(self, 'pad_noted', False):
            self.pad_noted = True
            ctx.note('pad recorded: EKF %s, LIO %s' % (
                ctx.pad_xy, ctx.pad_lio if ctx.pad_lio else 'n/a'))
        if ctx.active and c.armed:
            # EDM TAKEOFF: own the climb with a hold over the pad centre.
            ctx.motion.setpoint_xy = [0.0, 0.0]
            ctx.hold()
        if not logic.climb_reached(c.pose[2], ctx.pad_z, ctx.p.cruise_z_camera_init):
            return Status.RUNNING
        if not c.pose_settled():
            return Status.RUNNING
        if ctx.motion is not None:
            # EDM TAKEOFF -> ENTRY_SEARCH: freeze the entry heading, re-seed the setpoint.
            ctx.motion.entry_yaw = c.yaw
            ctx.motion.setpoint_xy = [c.pose[0], c.pose[1]]
            ctx.motion.approach_fwd = None
        return Status.SUCCESS


class ApproachAndCrossDoor(Leaf):
    PHASE = 'ENTRY_SEARCH'

    def initialise(self):
        super(ApproachAndCrossDoor, self).initialise()
        self.timeout_noted = False

    def update(self):
        self.enter_phase()
        c, ctx = self.ctx.c, self.ctx
        if c.pose is None:
            return Status.RUNNING
        if ctx.active:
            if not c.pose_settled():
                ctx.hold()                  # EDM: freeze the approach after an estimator reset
            else:
                cmd, lat_err, why = ctx.motion.entry_step(c.pose, c.yaw, ctx.entry_gap(), ctx.dt)
                last = getattr(self, '_last_why_t', None)
                if why and (last is None or c.now - last >= 5.0):     # EDM throttles to 5 s
                    ctx.note('ENTRY: ' + why)
                    self._last_why_t = c.now
                ctx.cmd(cmd)
        if logic.door_crossed(c.pose[0], ctx.p.entry_line_camera_x, ctx.p.entry_confirm_depth):
            ctx.door_crossed_t = c.now
            return Status.SUCCESS
        if self.elapsed() > ctx.p.max_search_duration:
            if not self.timeout_noted:
                self.timeout_noted = True   # the EDM holds in place; so does the tree
                ctx.note('ENTRY_NOT_FOUND after %.0f s; holding' % ctx.p.max_search_duration)
            ctx.hold()
        return Status.RUNNING


class StartFuel(Leaf):
    PHASE = 'ENTRY_CONFIRMATION'

    def initialise(self):
        super(StartFuel, self).initialise()
        self.sent = False

    def update(self):
        self.enter_phase()
        c, ctx = self.ctx.c, self.ctx
        if ctx.active:
            # EDM ENTRY_CONFIRMATION: hold, wait 0.5 s and for FUEL to subscribe, then trigger
            # (the 15-message burst is sent by the output layer without blocking the tick) and
            # hand the vehicle to FUEL.
            ctx.hold()
            if self.elapsed() < 0.5:
                return Status.RUNNING
            if ctx.out.fuel_subscribers() < 1:
                if self.elapsed() > ctx.p.fuel_trigger_timeout and not self.sent:
                    self.sent = True        # only the note; keep holding, never hand over blind
                    ctx.note('FUEL has not subscribed after %.0f s; holding inside the arena'
                             % ctx.p.fuel_trigger_timeout)
                return Status.RUNNING
            ctx.out.fuel_trigger()
            return Status.SUCCESS
        # Shadow: FUEL's trigger (sent by the EDM) seen since the door was crossed.
        if c.fuel_trigger_t is not None and ctx.door_crossed_t is not None and \
                c.fuel_trigger_t >= ctx.door_crossed_t - 1.0:
            return Status.SUCCESS
        if self.elapsed() >= 0.5 and not self.sent:
            self.sent = True
            ctx.out.fuel_trigger()
        return Status.RUNNING


class FuelLost(Leaf):
    """Condition: FUEL is gone and a restart is worth it (else ReturnRequired takes the vehicle
    home), or a restart is already under way."""

    def update(self):
        ctx = self.ctx
        if ctx.fuel_recovering:
            return Status.SUCCESS
        if ctx.fuel_recovery_failed is None and ctx.fuel_lost() and \
                ctx.fuel_restart_refusal() is None:
            return Status.SUCCESS
        return Status.FAILURE


class RecoverFuel(Leaf):
    """Fix B: hold the vehicle at one fixed point while FUEL restarts, spin once in place so the
    new (empty) map is filled around it, then re-trigger FUEL and hand the lease back.

    The vehicle never translates here: every tick commands the same absolute x, y, z (where it
    was when FUEL was declared lost) with zero velocity; only the yaw turns, and only after the
    vehicle has stopped. FUEL's last trajectory may still be carrying it when FUEL dies."""
    PHASE = 'EXPLORATION'           # GCS contract: the mission is still exploring

    def initialise(self):
        super(RecoverFuel, self).initialise()
        ctx, c = self.ctx, self.ctx.c
        ctx.fuel_recovering = True
        ctx.fuel_restarts += 1
        ctx.fuel_epoch_seen = c.fuel_epoch
        ctx.plateau_would = False
        self.point = (c.pose[0], c.pose[1], c.pose[2]) if c.pose is not None else None
        self.yaw0 = c.yaw if c.yaw is not None else 0.0
        self.yaw_cmd = self.yaw0
        self.stage = 'settle'
        self.stage_t = c.now
        self.slow_since = None
        self.fuel_back_t = None
        ctx.note('FUEL lost (coverage %s s old, restart %d/%d): holding at (%.2f, %.2f, %.2f), '
                 'restarting the planner' % (
                     'n/a' if c.coverage_age() is None else '%.0f' % c.coverage_age(),
                     ctx.fuel_restarts, ctx.p.fuel_restart_max,
                     *(self.point or (float('nan'),) * 3)))
        ctx.out.restart_planner()

    def _fuel_back(self):
        # exploration_node publishes coverage from start-up, so a message newer than the start
        # of the recovery means a (respawned or recovered) FUEL is running.
        c = self.ctx.c
        return c.coverage_t is not None and c.coverage_t > self.t0

    def update(self):
        self.enter_phase()
        ctx, c, p = self.ctx, self.ctx.c, self.ctx.p
        if self.point is None:
            self.point = (c.pose[0], c.pose[1], c.pose[2]) if c.pose is not None else None
            if self.point is None:
                return Status.RUNNING
        if c.now - self.t0 > p.fuel_restart_timeout_s and self.fuel_back_t is None:
            ctx.fuel_recovery_failed = 'FUEL restart failed: not back within %.0f s' \
                % p.fuel_restart_timeout_s
            ctx.fuel_recovering = False
            ctx.note(ctx.fuel_recovery_failed)
            return Status.FAILURE
        if self.fuel_back_t is None and self._fuel_back():
            self.fuel_back_t = c.now
            ctx.note('FUEL is back after %.1f s' % (c.now - self.t0))

        if self.stage == 'settle':
            slow = c.speed < p.recover_settle_speed
            self.slow_since = (self.slow_since or c.now) if slow else None
            if (self.slow_since is not None and c.now - self.slow_since >= 1.0) or \
                    c.now - self.stage_t >= p.recover_settle_max_s:
                self.stage, self.stage_t = 'wait_fuel', c.now
        elif self.stage == 'wait_fuel':
            if self.fuel_back_t is not None:
                self.stage, self.stage_t = 'spin', c.now
                self.yaw0 = self.yaw_cmd
                ctx.note('stopped at (%.2f, %.2f); spinning %.0f deg in place' % (
                    c.pose[0], c.pose[1], p.recover_spin_deg))
        elif self.stage == 'spin':
            turned = math.radians(p.recover_spin_rate_dps) * (c.now - self.stage_t)
            if turned >= math.radians(p.recover_spin_deg):
                self.yaw_cmd = self.yaw0 + math.radians(p.recover_spin_deg)
                self.stage, self.stage_t = 'trigger', c.now
            else:
                self.yaw_cmd = self.yaw0 + turned
        elif self.stage == 'trigger':
            ctx.out.rearm_trigger()
            ctx.out.fuel_trigger()
            for tx, ty in ctx.traps:        # a respawned FUEL has lost them (Opus review L2)
                ctx.out.mark_trap(tx, ty, c.pose[2] if c.pose is not None else 0.0)
            ctx.fuel_recovering = False     # lease back to FUEL on this tick (node)
            ctx.fuel_epoch_seen = c.fuel_epoch
            ctx.note('FUEL re-triggered after %.0f s of recovery; exploring again'
                     % (c.now - self.t0))
            self.stage = 'done'
        if self.stage != 'done':
            yaw = math.atan2(math.sin(self.yaw_cmd), math.cos(self.yaw_cmd))
            ctx.cmd(ctx.motion.hold_at(self.point, yaw) if ctx.active else None)
        return Status.RUNNING

    def terminate(self, new_status):
        # Preempted (return, safety) before handing back: the lease follows the new phase.
        if new_status == Status.INVALID and self.ctx.fuel_recovering:
            self.ctx.fuel_recovering = False


class MonitorExploration(Leaf):
    PHASE = 'EXPLORATION'

    def terminate(self, new_status):
        if new_status == Status.INVALID:
            self.ctx.reloc.cancel()     # preempted (return, safety): the lease follows the phase
            self.ctx.unstick.cancel()

    def initialise(self):
        super(MonitorExploration, self).initialise()
        self.ctx.exploring = True
        self.ctx.plateau.reset()

    def update(self):
        self.enter_phase()
        ctx = self.ctx
        if ctx.reloc.check():
            ctx.unstick.cancel()        # a slip outranks a back-off: hold and re-localise first
            return Status.RUNNING       # no crumbs from a pose known to be sliding
        if ctx.unstick.check():
            return Status.RUNNING       # retreating along the crumbs: do not lay new ones
        ctx.record_crumb()
        ctx.plateau_would = ctx.plateau_gate(ctx.update_plateau()) or \
            getattr(ctx, 'plateau_would', False)
        return Status.RUNNING
