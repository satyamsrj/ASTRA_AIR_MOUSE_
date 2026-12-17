"""Mission parameters, read with exactly the keys and defaults mission_manager.py (the EDM) uses.

Shadow mode is only meaningful if the tree and the EDM decide on the same numbers, so every
value here mirrors an EDM attribute (named in the comment) rather than introducing new ones.
`get` is any callable with rospy.get_param's (key, default) signature, so tests can pass a dict.
"""
import math
from dataclasses import dataclass, field
from typing import Optional


@dataclass
class MissionParams:
    # TAKEOFF
    pad_radius: float = 1.0                 # EDM pad_radius (/nidar/entry/pad_radius)
    cruise_z_camera_init: float = 1.24      # EDM cruise_z_camera_init
    pose_jump_threshold: float = 0.30       # EDM pose_jump_threshold
    settle_time: float = 3.0                # EDM settle_time
    # ENTRY
    entry_line_camera_x: Optional[float] = None   # EDM entry_line_camera_x (door line)
    door_camera_y: float = 0.0              # EDM door_camera_y
    entry_confirm_depth: float = 1.0        # EDM entry_confirm_depth
    max_search_duration: float = 30.0       # EDM max_search_duration
    fuel_trigger_timeout: float = 60.0      # EDM fuel_trigger_timeout
    # EXPLORATION end
    clock_limit_s: float = 1800.0           # EDM clock_limit_s
    clock_return_margin_s: float = 300.0    # EDM clock_return_margin_s
    plateau_window_s: float = 45.0          # EDM plateau_window_s
    plateau_growth_m2: float = 0.5          # EDM plateau_growth_m2
    min_coverage_pct: float = 97.0          # EDM min_coverage_pct
    plateau_force: bool = False             # EDM plateau_force
    plateau_stop_timeout_s: float = 15.0    # EDM plateau_stop_timeout_s
    # RETURN / DESCEND
    crumb_spacing: float = 0.5              # EDM crumb_spacing
    crumb_loop_radius: float = 0.3          # EDM crumb_loop_radius
    return_accept: float = 0.35             # EDM return_accept
    max_return_duration: float = 240.0      # EDM max_return_duration
    # 2026-11-22 p2: RETURN timed out in 3/29 runs (106-125 waypoints at ~2 s each) and DESCEND then
    # flew straight at the pad through the passages. One extension along the remaining waypoints
    # when still farther than return_extend_min_m from the pad (0 s = off: hand over as before).
    # 2026-11-29 (slow_return_rca: run 2 timed out 1.82 m and 8.01 m off the pad and descended in place,
    # 0.006 m from a wall): the extension repeats in return_extend_s steps while the return makes progress
    # (path index advanced, or >= 1.0 m closer to the pad, since the last step) up to the mission hard
    # cap (clock_limit_s). A stalled step first replans from the current pose (or backs off the wall
    # without a planner), then continues. The vehicle never hands over to DESCEND farther than
    # return_extend_min_m (<= 0.5 m) from the pad before the hard cap; at the cap it does (last resort,
    # the clock_limit_s safety latch lands it anyway).
    return_extend_s: float = 60.0
    return_extend_min_m: float = 0.5
    return_extend_progress_m: float = 1.0
    # Extensions stop land_allow_s before min(clock_limit_s, max(camera_search.max_mission_s, return start +
    # max_return_duration + return_extend_s)) so DESCEND / AlignOverPad / LAND still have time.
    land_allow_s: float = 60.0
    descend_accept: float = 0.40            # EDM descend_accept
    descend_settle_speed: float = 0.15      # m/s, smoothed pose speed: stopped over the pad...
    descend_settle_s: float = 1.0           # ...for this long, then AUTO.LAND
    descend_timeout: float = 15.0           # EDM descend_timeout
    door_wp_camera: tuple = (2.0, 0.0)      # door centre in camera_init (EDM _home_waypoints dcx, dcy)
    # 2026-11-27: RETURN route from FUEL's map (/planning/plan_home), else the crumb graph, else
    # the reversed trail. /nidar/return/planner/<key> in mission_config.yaml; absent = off, which
    # is exactly the trail-only return. min_clear_m is read by the service itself.
    return_planner: dict = field(default_factory=lambda: {
        'enabled': False,
        'service': '/planning/plan_home',
        'min_clear_m': 0.45,
        'resample_m': 0.3,            # planned path resampled to this spacing (corners kept)
        'interior_accept_m': 0.15,    # acceptance radius of planned corners (else return_accept)
        'corner_dwell_s': 2.0,        # a corner held off within return_accept counts after this
        # 2026-11-29 (slow_return_rca): a corner held off by the flight envelope guard at up to
        # corner_hold_accept_m (not closing in by corner_hold_closing_m) for corner_dwell_s is
        # accepted when the straight segment from the vehicle to the next waypoint keeps min_clear_m
        # from every mapped wall. 0 = off (only return_accept counts, as before).
        'corner_hold_accept_m': 0.8,
        'corner_hold_closing_m': 0.1,
        'corner_hold_map_age_s': 5.0,   # refuse the clearance check on a /map_2d older than this
        'goal_inside_m': 0.6,         # goal: the door centre moved this far into the arena
        'goal_tol_m': 0.15,           # a plan must end this close to the goal (also sent)
        'max_replans': 3,
        'call_timeout_s': 2.0,        # the tree holds this long (sim time) for an answer
        'service_wait_s': 1.0,        # wait_for_service inside the request thread
        'crumb_link_m': 0.5,          # crumb graph: same-tag crumbs closer than this are joined
        'replan_backoffs': 2,         # stuck back-offs on the planned route before a replan
        # 2026-11-27: while a crumb-graph / trail route is flown, ask for a map route every
        # replan_period_s (0 = off) in the background; switch when it is shorter than what is
        # left of the current route by at least replan_min_gain_m (no drift shift applied).
        'replan_period_s': 0.0,       # absent = off (mission_config.yaml sets 10.0)
        'replan_min_gain_m': 2.0,
    })
    # 2026-11-27 RETURN speed fix 2: moving reference with velocity feed-forward on the route
    # (follow.RouteFollower) for the route sources listed. /nidar/return/speed_ff/<key>; absent =
    # off = the position-only toward() setpoint exactly as before. speed_mps is capped at 0.5.
    return_speed_ff: dict = field(default_factory=lambda: {
        'enabled': False,
        'speed_mps': 0.30,
        'accel_mps2': 0.30,
        'corner_speed_mps': 0.10,
        'max_lead_m': 0.35,
        'sources': ['map'],
    })
    # 2026-11-28 camera sweep (BT-only, no EDM original): after FUEL's exploration ends (reasons in
    # `after`) and before RETURN, fly to the camera-coverage tracker's best viewpoints
    # (/camera_coverage/goals), turn to each goal yaw and dwell, while the mission time budget
    # allows. /nidar/camera_search/<key>; absent = disabled = exactly the old RETURN hand-off.
    camera_search: dict = field(default_factory=lambda: {
        'enabled': False,
        'status_topic': '/camera_coverage/status',
        'goals_topic': '/camera_coverage/goals',
        'frame': 'camera_init',       # messages in any other frame are ignored
        'stale_s': 3.0,               # tracker older than this: phase skipped / ended
        'after': ['FUEL completed', 'coverage plateau'],   # return reasons that sweep first
        'max_mission_s': 1500.0,      # mission elapsed + estimated return must stay under this
        'max_sweep_s': 600.0,         # hard cap on the sweep itself
        'dwell_s': 2.0,               # hold at the goal yaw
        'min_gain': 1.0,              # goals under this gain (tracker units) are not flown
        'target_pct': 95.0,           # framed_pct at which the sweep ends
        'max_plan_failures': 3,       # consecutive failed plans / legs end the sweep
        'plan_timeout_s': 4.0,        # plan_home answer wait (the service's own budget is 2.6 s)
        'len_bias_m': 1.0,            # score = gain / (straight distance + len_bias_m)
        'visited_radius_m': 0.5,      # goals this close to a visited / failed one are skipped
        'goal_tol_m': 0.4,            # plan_home tolerance (snaps to a clear cell), <= 0.6
        # 29 Nov: clearance-aware goals. plan_home snaps a goal to the nearest known-free cell with
        # return.planner.min_clear_m clearance within the requested tolerance (never across a wall,
        # min_clear is NOT lowered). When none exists within goal_tol_m the SAME goal is asked again
        # with each next radius here (ascending, each <= goal_snap_max_m and <= the service's
        # return.planner.max_goal_tolerance_m); when none helps the goal is SKIPPED with a note and
        # the sweep moves on (a skip does not count as a plan failure). [] = old behaviour.
        'goal_snap_radii_m': [],     # the shipped mission_config.yaml sets [0.9, 1.5]
        'goal_snap_max_m': 1.5,
        'accept_m': 0.25,             # leg end acceptance radius
        'yaw_rate': 0.5,              # rad/s commanded while turning in place (guard caps more)
        'yaw_tol_deg': 10.0,
        'turn_timeout_s': 10.0,
        'return_speed_mps': 0.18,     # return speed estimate (lower measured leg speed wins)
        'return_margin_s': 60.0,
        'land_allow_s': 60.0,         # descend + align + land allowance
        'leg_timeout_min_s': 20.0,    # leg deadline = max(this, 3 x length / speed + 20)
    })
    # 2026-12-04 mission budget RETURN (batch 21 run 3, 20261204_075149: the plateau RETURN came at
    # 1239 s flown with a 38.5 m route home; it stalled at held corners, hit the RETURN deadline
    # 3.3 m out and landed 1.84 m off the pad at ~1528 s, past the 25 min cap). While exploring,
    # RETURN is required once elapsed + the estimated return reaches camera_search.max_mission_s.
    # The loop-cut crumb estimate (the sweep's, 2-5 x the real route in a maze) is only the cheap
    # first test: once it says "no time", FUEL's map route home (/planning/plan_home, the route the
    # RETURN flies) is asked every check_period_s; the last good answer (+ the straight distance
    # flown since, at route_speed_mps, plus camera_search return_margin_s + land_allow_s) decides,
    # one check period ahead, for map_wait_s after it arrived. No good answer for map_wait_s
    # (planner off / failing / a drift shift applied): the crumb estimate decides.
    # nidar.mission_bt.budget_return; enabled false = exactly the old triggers.
    budget_return: dict = field(default_factory=lambda: {
        'enabled': False,
        'route_speed_mps': 0.14,      # map-route RETURN speed (batch 21: 0.10-0.19 m/s incl. stalls)
        'check_period_s': 15.0,       # plan_home asked at most this often once the crumb test fires
        'map_wait_s': 45.0,           # a good answer counts this long; none this long: crumbs decide
        'trail_period_s': 1.0,        # crumb estimate recomputed at most this often
    })
    # 2026-12-04 fence clamp (batch 21 run 6, 20261204_085141: the pad sits 0.047 m inside the
    # guard's effective world x_min (-7.2 + 0.2 = -7.0, pad at -6.953). AlignOverPad setpoints
    # 0.05-0.10 m past it were REJECTED for 10 s (OUT_OF_BOUNDS_X_MIN); after 2 s without a valid
    # command the guard's fallback hover re-anchors to the current pose every tick, so the vehicle
    # drifted, the align timed out and it landed 0.45 m off). Batch 22 run 7 (20261204_121111):
    # the same rejection hit a DWELL back-off in EXPLORATION and the drift ended in a wall
    # (motor cut), so the clamp covers every phase but LAND / IDLE. The tree clamps
    # its own x/y setpoints fence_clamp_inset_m inside the guard's fence (read from the guard's
    # params; camera_init box below, None = not found = no clamp). The guard and its margins are
    # unchanged: the clamp only turns setpoints it would reject into ones it accepts. Not in LAND:
    # the guard accepts an in-place descent outside its fence there (Opus review 4 Dec).
    fence_clamp: bool = False               # nidar.mission_bt.fence_clamp
    fence_clamp_inset_m: float = 0.02
    guard_fence_ci: tuple = None            # (x_min, x_max, y_min, y_max) camera_init, or None
    # BT-only (nidar.mission_bt)
    tick_hz: float = 10.0
    status_hz: float = 2.0
    shadow: bool = True
    odom_timeout_s: float = 0.5             # FAST-LIO odometry older than this while airborne = lost
    # Lost = odom_timeout_s + localisation_recover_s = 1.5 s (was 3.5 s). The re-localisation spin
    # holds position and FAST-LIO keeps publishing during it, so nothing there goes stale.
    localisation_recover_s: float = 1.0
    # Landing watchdogs (PX4 mode and descent progress)
    mode_lost_s: float = 1.0                # landing in OFFBOARD but PX4 in another mode this long
    descent_stall_s: float = 2.0            # commanded descent with no z progress this long
    descent_progress_m: float = 0.05
    # Forced-disarm gate: calm and level, plus range loss after a low reading counts as contact
    disarm_max_vz: float = 0.1
    disarm_max_speed: float = 0.1
    disarm_max_tilt_deg: float = 5.0
    land_range_lost_low_m: float = 0.30     # range last read under this, then dropped (<0.10 m)
    land_range_lost_dz: float = 0.15        # ...and the pose has not risen more than this since
    # Rangefinder failure while airborne (not landing, above range_fail_min_rel)
    range_fail_check: bool = True
    range_fail_min_rel: float = 0.5
    range_fail_stale_s: float = 0.5
    # 2026-11-22: the silence must also last this long in WALL time (time.monotonic). A sim /clock
    # freeze (run 20261122_115641: /clock stopped ~0.48 s wall, then jumped 94.644 -> 95.108) makes
    # every sensor look 0.5 s old on the first tick after the jump, before the queued messages are
    # delivered. On the real drone ROS time is wall time, so this only adds this much latency.
    range_fail_wall_s: float = 0.25
    range_fail_const_s: float = 3.0         # 1 cm quantisation on the real sensor: 1.5 s is too tight
    # Vision relay health (/localization/healthy)
    relay_fault_hold_s: float = 1.0
    relay_healthy_stale_s: float = 3.0
    tick_fail_max: int = 3                  # consecutive tick exceptions (airborne) before AUTO.LAND
    battery_critical_v: Optional[float] = None    # None: battery branch disabled (open decision)
    # FUEL failure recovery (fix B, PLANNING_DOCS/archive/fuel_failure_recovery_options_2026-10-16.md).
    # /sdf_map/coverage comes every 2.0 s (worst healthy gap 5.4 s over 4,073 intervals).
    fuel_silence_s: float = 10.0            # no coverage this long while exploring = FUEL lost
    fuel_restart_max: int = 1               # restarts per mission; then return home
    fuel_restart_timeout_s: float = 30.0    # FUEL must be back (fresh coverage) within this
    fuel_restart_min_clock_s: float = 600.0     # mission clock left before the return reserve
    fuel_restart_max_coverage_pct: float = 90.0  # at/above this coverage, return instead
    recover_settle_speed: float = 0.15      # m/s: spin only once the vehicle has stopped
    recover_settle_max_s: float = 8.0       # spin anyway after this long holding
    recover_spin_rate_dps: float = 24.0     # 360 deg in 15 s
    recover_spin_deg: float = 360.0
    # FUEL map frozen (/sdf_map/health update_age_s): while exploring, FUEL holds without a time
    # limit when the map stops integrating scans. This many seconds frozen = return home. 0 = off.
    map_frozen_return_s: float = 45.0
    map_health_fresh_s: float = 3.0         # health older than this is stale: never triggers
    # Content freeze (2026-11-21): the same limit also applies to /sdf_map/health content_age_s
    # (map integrating but unchanged), counted only after this much travel. 0 = content check off.
    map_frozen_min_moved_m: float = 3.0
    # Localisation cross-check: FAST-LIO's velocity (from its pose) against the downward optical
    # flow (/flow/velocity). A disagreement held this long while airborne = FAST-LIO sliding.
    # Calibrated on the 2026-10-18 eval bundles (flow proxied by truth + 0.05 m/s noise): healthy
    # runs peak at 0.33 m/s over 1 s; the two crash runs pass 0.40 m/s 2-5 s before impact.
    lio_flow_check: bool = True
    lio_flow_max_err: float = 0.40          # m/s, smoothed disagreement
    lio_flow_hold_s: float = 1.0            # held this long = diverged
    lio_flow_tau_s: float = 0.5             # smoothing time constant
    lio_flow_stale_s: float = 0.3           # older flow is not compared (sensor off, bad sample)
    # 2026-11-22 fix B: trust flow only when it is good. nidar_arena's untextured floor gave
    # quality 69-81 flow at 4-7 Hz with garbage values (1.5 m/s against a true 0.7 m/s the other
    # way) while FAST-LIO was within 0.13 m of truth -> three false SAFETY landings
    # (20261122_103104, 103414, 113252). Healthy flow: 10 Hz, quality 150-180, sigma ~0.04.
    # Samples with a 1-sigma (flow_velocity.py covariance) above lio_flow_max_sigma are dropped,
    # and the check abstains unless lio_flow_min_rate_hz good samples arrived over the last
    # lio_flow_rate_win_s. 0 = gate off (the behaviour before).
    lio_flow_max_sigma: float = 0.05        # m/s; 0.03*sqrt(255/q): ~quality 92 when level
    lio_flow_min_rate_hz: float = 7.0       # good samples per second needed to compare
    lio_flow_rate_win_s: float = 1.0
    # Slow-slip check (2026-10-18 trial runs v1-1 and 10: FAST-LIO slid 0.45-1.1 m at 0.1-0.3 m/s,
    # under the velocity check, and the return then flew into a wall). Displacement over
    # slip_window_s against the integrated flow; a trip holds the vehicle and spins it once so
    # FAST-LIO can re-match older map, then the mission resumes.
    slip_check: bool = True
    slip_window_s: float = 10.0
    slip_max_m: float = 0.9                 # healthy runs peak at 0.77 m (truth-proxy calibration)
    slip_trips_max: int = 2                 # per mission; later trips are only logged
    # Drift detector (2026-11-12 wallfix, issue 1). FAST-LIO's displacement over drift_window_s
    # against the integrated optical flow (/flow/velocity, same on the sim and the Jetson); alarm
    # when |dLIO - dflow| > drift_base_m + drift_path_gain * (flow path length in the window).
    # Replayed over 26 runs: catches the 0.5 m slip of 20261112_061927 137 s before 1.0 m, 1 false
    # alarm in 22 good runs. Sim flow is ideal: recalibrate on hardware logs. The 10 s / slip_max_m
    # check above stays as the fast trip.
    drift_window_s: float = 30.0
    drift_base_m: float = 0.30
    drift_path_gain: float = 0.02
    drift_hard_m: float = 0.6               # |drift estimate| above this = hard reaction
    drift_hard_trips: int = 2               # this many alarms in a mission = hard reaction
    drift_apply_m: float = 0.5              # a single soft alarm's estimate shifts the pad/return only above this
    drift_action: str = 'react'             # 'react' | 'log' (log: trips, estimate and dwell are only logged)
    drift_land_m: float = 1.5               # |drift estimate| above this = land in place
    drift_flow_lost_s: float = 10.0         # flow silent this long with a hard-sized drift = land
    drift_backoff_m: float = 1.5            # soft reaction: back off along the path this far
    drift_lead: float = 0.3                 # m setpoint lead while backing off (slow, ~0.3 m/s)
    drift_hold_s: float = 2.0
    drift_backoff_timeout_s: float = 25.0
    # Dwell watchdog (exploring, vehicle within dwell_radius_m for dwell_s). The first dwell
    # abandons the current target (back-off, FUEL replans); a second in the same place ends the
    # exploration.
    dwell_check: bool = True
    dwell_s: float = 60.0
    dwell_radius_m: float = 1.2
    # 29 Nov: a second dwell in the same place revives FUEL's retired clusters instead of ending
    # the exploration, while coverage < dwell_revive_coverage_pct and /exploration/retired_count
    # (fresher than dwell_revive_info_s) > 0, at most dwell_revive_max times per mission, and only
    # while mission_s < clock_limit_s - clock_return_margin_s - dwell_revive_margin_s.
    # dwell_revive_lookback_s <= 0 revives every retired cluster.
    dwell_revive_max: int = 2
    dwell_revive_coverage_pct: float = 85.0
    dwell_revive_margin_s: float = 120.0
    dwell_revive_info_s: float = 10.0
    dwell_revive_lookback_s: float = 0.0
    # 4 Dec 2026 (batch 23 runs 1 / 10): a second dwell in one place also marks it a trap for FUEL
    # (/mission/trap_region): no viewpoint may stand within FUEL's frontier/trap_radius of it.
    dwell_trap: bool = False
    # 3 Dec (coverage90 R2+R1): the plateau test detects at plateau_detect_pct (the old 85 floor)
    # but a plateau under min_coverage_pct (now 90) first revives FUEL's retired clusters (once,
    # plateau_revive_max) instead of returning; a plateau still there plateau_fallback_s after the
    # last revive returns as before. Total extension <= plateau_extend_cap_s, none started at or
    # after plateau_extend_no_start_s of mission time. The clock reserve / mission cap are untouched.
    plateau_detect_pct: float = 85.0
    plateau_revive_max: int = 1
    plateau_fallback_s: float = 90.0
    plateau_extend_cap_s: float = 240.0
    plateau_extend_no_start_s: float = 1200.0
    # 3 Dec (fixset4 fix 2): FUEL says "completed" at less than finish_revive_coverage_pct while it
    # still holds retired clusters (batch 13 run 10: the stall clock retired every frontier, FINISH
    # at 76 %): revive them and re-arm instead of returning, at most finish_revive_max times in
    # the whole mission (ONE counter shared with the re-arm path of fix 3), only while
    # mission_s < clock_limit_s - clock_return_margin_s - max(dwell_revive_margin_s,
    # plateau_fallback_s). 0 = the old behaviour.
    finish_revive_max: int = 2
    finish_revive_coverage_pct: float = 90.0
    # 3 Dec (fixset4 fix 3): a re-arm of FUEL after its "completed" is sent at most once per
    # rearm_min_interval_s (batch 14: 8 "Trigger received in FINISH" within 0.5 s).
    rearm_min_interval_s: float = 5.0
    # Match-starvation trigger (2026-10-22 trial run 10): FAST-LIO's matched fraction
    # (/Fast_LIO/match_frac) under starve_frac for starve_hold_s also starts the re-localisation,
    # ~30 s before the slip check tripped there. 0.10 / 2 s fired 6 times in 13 recorded runs, 4 of
    # them in that slide; 0.15 fired 18 times, 12 of them in healthy flight. Shares slip_trips_max.
    # OFF since 2026-10-23: in 6 recorded flights it fired once too late (run 20261022_194130, error
    # already ~1 m, the spin did not repair it) and once with no slide (20261022_195123, 23 s lost).
    starve_check: bool = False
    starve_frac: float = 0.10
    starve_hold_s: float = 2.0
    # Stuck check during the return: commanded onward but not moving = pressed on a wall.
    stuck_check: bool = True
    stuck_speed: float = 0.08               # m/s ground speed below this counts as not moving
    stuck_min_dist: float = 0.30            # m to the current waypoint, else it is just arriving
    stuck_s: float = 3.0
    stuck_backoff_m: float = 0.5
    stuck_backoff_s: float = 4.0            # longest a back-off may take
    stuck_wall_radius: float = 1.2          # m: walls this close set the back-off direction
    stuck_backoffs_max: int = 6             # per return
    # 2026-11-29 return wall-hold escape (batch10 run 4: commanded speed < 0.02 m/s for 67 % of a
    # 255 s return, no distance gate). Held under stuck_speed for stuck_hold_s at ANY distance to
    # the waypoint: first a replan from the current pose (plan_home), then, still held another
    # stuck_hold_s, a slow back-off (setpoint lead <= stuck_escape_speed <= 0.3, never toward a
    # wall), alternating, at most stuck_escape_max times per return. 0 / False = off.
    stuck_escape: bool = True
    stuck_hold_s: float = 8.0
    # 2026-11-29 (slow_return_rca): "held" is decided by DISPLACEMENT, not by a continuous low speed
    # (the flight envelope guard wobbles the vehicle at 0.10-0.17 m/s, above stuck_speed, for 200 s
    # while it never gets anywhere): the pose spread (largest distance from the window centroid)
    # stays under stuck_disp_m over stuck_hold_s, OR the stuck_avg_s average ground speed stays
    # under stuck_avg_speed for stuck_hold_s while farther than stuck_near_pad_m from the pad.
    stuck_disp_m: float = 0.4
    stuck_avg_speed: float = 0.12
    stuck_avg_s: float = 4.0
    stuck_near_pad_m: float = 1.0
    stuck_escape_max: int = 4
    stuck_escape_backoff_m: float = 0.6
    stuck_escape_speed: float = 0.3         # setpoint lead (m) while backing off; hard cap 0.3
    stuck_escape_timeout_s: float = 8.0
    # Height band and tilt (2026-10-29; 21 runs, 5 crashes). Out of band for height_band_s while
    # airborne lands the vehicle in place. Ceiling on the RAW TFmini range: over an object the
    # range only reads shorter, so it cannot false-trip; healthy cruise peaks at 1.43 m, 1.8 m is
    # ~2.0 m above the floor (the wall tops). Floor on PX4's height above the takeoff pose, once
    # cruise is reached: healthy cruise never went under 0.69 m (p1 0.97). Sustained tilt is the
    # vehicle pressing into a wall: healthy flight held > 8 deg for at most 0.8 s.
    height_check: bool = True
    height_band_s: float = 0.5
    range_max_m: float = 1.8
    ceiling_hold_s: float = 1.0             # brief excursions aren't a height fault (PX4 1.16.2 cruise)
    range_stale_s: float = 0.5              # older range is not judged
    height_min_rel: float = 0.45            # m above the takeoff pose (PX4 local z)
    height_cruise_rel: float = 0.9          # the floor applies once this height was reached
    tilt_check: bool = True
    tilt_max_deg: float = 8.0
    tilt_hold_s: float = 1.5
    # Exploration un-stick (2026-10-22, run 20261022_093342): FUEL publishes /exploration/stuck
    # when it cannot plan out of where the vehicle is (start inside the inflated band with no
    # escape, or no path even back along its own trail). The tree then takes the lease, flies
    # back along the breadcrumbs, holds, and hands back so FUEL plans from a clear start.
    unstick_check: bool = True
    unstick_after_s: float = 3.0            # FUEL stuck this long before the tree steps in
    unstick_backoff_m: float = 1.2          # how far back along the breadcrumbs
    unstick_lead: float = 0.4               # m: setpoint lead while backing off (slow, ~0.4 m/s)
    unstick_hold_s: float = 2.0             # hold at the back-off point before handing back
    unstick_timeout_s: float = 15.0         # longest one back-off may take
    unstick_max: int = 3                    # per mission
    # Safety landing away from the pad: OFFBOARD descent at the current x/y (PX4 1.14's AUTO.LAND
    # flies to the takeoff point without a global position). The guard lowers its Z floor while
    # /mission/landing is set.
    land_descent_rate: float = 0.4          # m/s
    # Brake before descending (2026-10-22 trial run 10: the slide left the vehicle moving 0.68 m/s at
    # the cut; it descended at once from 0.78 m, touched down 3.4 s later and 1.3 m from the hold
    # point, though PX4's flow-only estimate tracked truth to 0.05 m). Hold height at the landing
    # point until the flow ground speed stays under land_brake_speed for 0.5 s, at most
    # land_brake_max_s, then descend.
    land_brake_speed: float = 0.15          # m/s
    land_brake_max_s: float = 3.0
    land_floor_below_pad: float = 0.5       # m: commanded floor under the pad height (settles)
    land_disarm_after_s: float = 4.0        # on the ground this long and still armed: disarm
    land_still_dz: float = 0.05             # m: pose sinking less than this counts as settled
    land_disarm_max_range: float = 0.5      # m: never disarm with the rangefinder above this
    land_max_lead: float = 0.6              # m: descent command at most this far below the pose
    # Final approach and descent (2026-11-12 wallfix, issue 3). land_mode 'offboard': align over the
    # recorded pad on FAST-LIO's distance, then descend in OFFBOARD to the floor with the xy
    # setpoint pad + lowpass(EKF xy - LIO xy) (PX4 steers its own, drifting, frame; FAST-LIO tracks
    # truth to ~0.02 m). 'auto': the old hand-off to AUTO.LAND at cruise height.
    land_mode: str = 'offboard'
    # 2026-11-22 p2: the 0.08 m / 0.05 m/s / 1.5 s hand-off timed out in 24/24 sim runs (the
    # vehicle circles its setpoint with ~0.13 m sd per axis); judged now on the FAST-LIO position
    # averaged over align_avg_s (0 = the old instantaneous distance).
    align_accept_m: float = 0.15            # averaged LIO distance to the pad for the hand-off
    align_settle_speed: float = 0.15        # m/s (smoothed pose speed, = descend_settle_speed)
    align_settle_s: float = 1.0
    align_timeout_s: float = 20.0           # counted from first within align_near_m (see far_extra)
    align_chase_max_m: float = 0.3          # timed out farther than this from the pad: descend in place
    align_avg_s: float = 2.0                # s: window of the averaged FAST-LIO position (0 = off)
    align_far_extra_s: float = 20.0         # s: extra cap while still outside align_near_m (0 = old)
    align_near_m: float = 0.8               # m LIO distance: steady-target mode inside this (0 = off)
    align_corr_tau_near_s: float = 4.0      # low-pass on (EKF - LIO) inside align_near_m
    align_target_rate_mps: float = 0.10     # m/s: pad setpoint slew limit inside align_near_m (0 = off)
    align_trim_gain: float = 0.15           # 1/s: integral trim on (pad - LIO) inside align_near_m (0 = off)
    align_trim_max_m: float = 0.25          # m: trim clamp
    land_corr_tau_s: float = 0.4            # low-pass on (EKF xy - LIO xy)
    land_xy_freeze_m: float = 0.25          # rangefinder at/under this: stop correcting xy
    land_lio_stale_s: float = 0.5           # FAST-LIO pose older than this = stale (AUTO.LAND)
    land_ground_range: float = 0.30         # m: rangefinder at or under this is on the floor. Set from
                                            # the real lens height before flight.
    land_ground_margin: float = 0.05        # m: ground threshold = min(land_ground_range, floor reading
                                            # captured before arming + this)
    land_ground_s: float = 1.5              # s held, then disarm
    # Original fix D: FUEL "completed" below this coverage re-arms exploration instead of
    # returning (baseline run 11: FUEL finished at 75%).
    complete_min_coverage_pct: float = 85.0
    complete_rearm_max: int = 2
    complete_rearm_cooldown_s: float = 5.0  # "completed" sooner than this after a re-arm is ignored
    # EDM entry tuning (create_position_cmd / create_approach_cmd / ENTRY_SEARCH), same defaults
    entry: dict = field(default_factory=lambda: {
        'align_tolerance': 0.20, 'approach_lead': 0.6, 'align_release': 0.40,
        'detector_refine_limit': 0.10, 'approach_stop_margin': 0.25,
        'corridor_half_width': 0.45, 'search_forward_speed': 0.40})


def guard_fence_camera_init(get, ns='/flight_envelope_guard/'):
    """The flight envelope guard's effective x/y fence (world bounds less boundary_margin) as a
    camera_init box (x_min, x_max, y_min, y_max), with the guard's own transform
    (flight_envelope_guard.world_to_camera: xc = yw - spawn_world_y, yc = spawn_world_x - xw).
    None when any guard parameter is missing or the box is empty."""
    keys = ('world_x_min', 'world_x_max', 'world_y_min', 'world_y_max', 'spawn_world_x',
            'spawn_world_y', 'boundary_margin')
    vals = [get(ns + k, None) for k in keys]
    if any(v is None for v in vals):
        return None
    try:
        xmin, xmax, ymin, ymax, sx, sy, m = (float(v) for v in vals)
    except (TypeError, ValueError):
        return None
    box = ((ymin + m) - sy, (ymax - m) - sy, sx - (xmax - m), sx - (xmin + m))
    if not all(math.isfinite(v) for v in box) or box[0] >= box[1] or box[2] >= box[3]:
        return None
    return box


def load(get):
    """Build MissionParams from the parameter server (or any get(key, default) callable)."""
    p = MissionParams()

    def entry(name, default):
        return get('~' + name, get('/nidar/entry/' + name, default))

    p.pad_radius = float(entry('pad_radius', p.pad_radius))
    p.pose_jump_threshold = float(entry('pose_jump_threshold', p.pose_jump_threshold))
    p.settle_time = float(entry('settle_time', p.settle_time))
    p.fuel_trigger_timeout = float(entry('fuel_trigger_timeout', p.fuel_trigger_timeout))
    p.max_search_duration = float(get('/nidar/entry/max_search_duration', p.max_search_duration))
    p.entry_confirm_depth = float(get('/nidar/entry/entry_confirm_depth', p.entry_confirm_depth))

    cruise_w = float(get('/nidar/vehicle/cruise_altitude_world', 1.5))
    spawn_z = (float(get('/nidar/launch_pad/thickness', 0.03))
               + float(get('/nidar/vehicle/belly_clearance', 0.23)))
    p.cruise_z_camera_init = round(cruise_w - spawn_z, 3)

    # Door, the same derivation as EDM _resolve_door_geometry / _home_waypoints.
    arena = get('/nidar/arena/active', 'arina_nidar')
    base = '/nidar/arenas/%s/entry' % arena
    line = get(base + '/line', None)
    cx = get(base + '/center/x', None)
    spawn_x = get('/nidar/launch_pad/center/x', None)
    spawn_y = get('/nidar/launch_pad/center/y', None)
    if line is not None and spawn_y is not None:
        p.entry_line_camera_x = float(line) - float(spawn_y)
        p.door_camera_y = (float(spawn_x) - float(cx)) if (cx is not None and spawn_x is not None) else 0.0
    pad_x = float(get('/nidar/launch_pad/center/x', 0.0))
    pad_y = float(get('/nidar/launch_pad/center/y', -9.5))
    door = get('/nidar/arenas/%s/entry/center' % arena, {'x': 0.0, 'y': -7.5}) or {}
    p.door_wp_camera = (float(door.get('y', -7.5)) - pad_y, -(float(door.get('x', 0.0)) - pad_x))

    p.clock_limit_s = float(get('/nidar/mission/clock_limit_s', p.clock_limit_s))
    p.clock_return_margin_s = float(get('/nidar/mission/clock_return_margin_s',
                                        p.clock_return_margin_s))
    p.plateau_window_s = float(get('/nidar/exploration_completion/plateau_window_s',
                                   p.plateau_window_s))
    p.plateau_growth_m2 = float(get('/nidar/exploration_completion/plateau_growth_m2',
                                    p.plateau_growth_m2))
    p.min_coverage_pct = float(get('/nidar/exploration_completion/min_coverage_pct',
                                   p.min_coverage_pct))
    p.plateau_force = bool(get('/nidar/exploration_completion/force_enabled', p.plateau_force))
    p.plateau_stop_timeout_s = float(get('/nidar/exploration_completion/stop_handshake_timeout_s',
                                         p.plateau_stop_timeout_s))
    p.max_return_duration = float(get('/nidar/return/max_duration', p.max_return_duration))
    for k, v in list(p.return_planner.items()):
        val = get('/nidar/return/planner/' + k, v)
        if isinstance(v, bool):
            val = val.strip().lower() in ('1', 'true', 'yes', 'on') if isinstance(val, str) \
                else bool(val)
        p.return_planner[k] = type(v)(val)
    for k, v in list(p.return_speed_ff.items()):
        val = get('/nidar/return/speed_ff/' + k, v)
        if isinstance(v, bool):
            val = val.strip().lower() in ('1', 'true', 'yes', 'on') if isinstance(val, str) \
                else bool(val)
        elif isinstance(v, list):
            val = [val] if isinstance(val, str) else list(val or [])
        p.return_speed_ff[k] = type(v)(val)
    p.return_speed_ff['speed_mps'] = min(p.return_speed_ff['speed_mps'], 0.5)   # FUEL max_vel
    for k, v in list(p.camera_search.items()):
        val = get('/nidar/camera_search/' + k, v)
        if isinstance(v, bool):
            val = val.strip().lower() in ('1', 'true', 'yes', 'on') if isinstance(val, str) \
                else bool(val)
        elif isinstance(v, list):
            val = [val] if isinstance(val, str) else list(val or [])
        p.camera_search[k] = type(v)(val)
    p.camera_search['goal_tol_m'] = min(max(p.camera_search['goal_tol_m'], 0.05), 0.6)
    gmax = min(max(p.camera_search['goal_snap_max_m'], 0.05), 3.0)
    p.camera_search['goal_snap_max_m'] = gmax
    p.camera_search['goal_snap_radii_m'] = sorted(
        {round(min(max(float(r), p.camera_search['goal_tol_m']), gmax), 3)
         for r in p.camera_search['goal_snap_radii_m']
         if float(r) > p.camera_search['goal_tol_m'] + 1e-9})
    p.descend_accept = float(get('/nidar/descend/accept_radius', p.descend_accept))
    p.descend_timeout = float(get('/nidar/descend/timeout', p.descend_timeout))

    for k in list(p.entry):
        p.entry[k] = float(get('/nidar/entry/' + k, p.entry[k]))

    bt = get('/nidar/mission_bt', {}) or {}
    # Hardware (hardware.yaml loaded: /hardware exists, only by hw_mission.launch) defaults to the
    # old AUTO.LAND hand-off and log-only drift reactions until both are calibrated on hardware
    # logs. An explicit nidar.mission_bt.land_mode / drift_action wins on either.
    if get('/hardware', None):
        p.land_mode, p.drift_action = 'auto', 'log'
    br = bt.get('budget_return', {})
    br = br if isinstance(br, dict) else {}           # a scalar there: defaults (off)
    for k, v in list(p.budget_return.items()):
        val = br.get(k, v)
        if isinstance(v, bool):
            val = val.strip().lower() in ('1', 'true', 'yes', 'on') if isinstance(val, str) \
                else bool(val)
        p.budget_return[k] = type(v)(val)
    pb = p.budget_return
    pb['route_speed_mps'] = min(max(pb['route_speed_mps'], 0.05), 0.5)
    pb['check_period_s'] = max(pb['check_period_s'], 2.0)
    pb['map_wait_s'] = max(pb['map_wait_s'], 2.0 * pb['check_period_s'] + 1.0)   # >= 2 retries
    pb['trail_period_s'] = min(max(pb['trail_period_s'], 0.1), 10.0)
    p.fence_clamp = bool(bt.get('fence_clamp', p.fence_clamp))
    p.fence_clamp_inset_m = min(max(float(bt.get('fence_clamp_inset_m', p.fence_clamp_inset_m)),
                                    0.0), 0.2)
    p.guard_fence_ci = guard_fence_camera_init(get) if p.fence_clamp else None
    p.tick_hz = float(bt.get('tick_hz', p.tick_hz))
    p.status_hz = float(bt.get('status_hz', p.status_hz))
    # ~shadow (from nidar_mission.launch's mission_engine) overrides the config value.
    p.shadow = bool(get('~shadow', bt.get('shadow', p.shadow)))
    if not p.shadow:
        # In control the tree replaces the EDM's 20 Hz loop; its setpoint integration (approach
        # speed x dt) and command rate stay identical at the same rate.
        p.tick_hz = float(bt.get('active_tick_hz', 20.0))
    p.odom_timeout_s = float(bt.get('odom_timeout_s', p.odom_timeout_s))
    p.localisation_recover_s = float(bt.get('localisation_recover_s', p.localisation_recover_s))
    v = bt.get('battery_critical_v', None)
    p.battery_critical_v = float(v) if v is not None else None
    for k in ('mode_lost_s', 'descent_stall_s', 'descent_progress_m',
              'disarm_max_vz', 'disarm_max_speed', 'disarm_max_tilt_deg', 'land_range_lost_low_m',
              'land_range_lost_dz', 'range_fail_min_rel', 'range_fail_stale_s',
              'range_fail_const_s', 'range_fail_wall_s', 'relay_fault_hold_s',
              'relay_healthy_stale_s'):
        setattr(p, k, float(bt.get(k, getattr(p, k))))
    p.range_fail_check = bool(bt.get('range_fail_check', p.range_fail_check))
    p.tick_fail_max = int(bt.get('tick_fail_max', p.tick_fail_max))
    for k in ('fuel_silence_s', 'map_frozen_return_s', 'map_health_fresh_s', 'map_frozen_min_moved_m',
              'fuel_restart_timeout_s', 'fuel_restart_min_clock_s',
              'fuel_restart_max_coverage_pct', 'recover_settle_speed', 'recover_settle_max_s',
              'recover_spin_rate_dps', 'recover_spin_deg'):
        setattr(p, k, float(bt.get(k, getattr(p, k))))
    for k in ('lio_flow_max_err', 'lio_flow_hold_s', 'lio_flow_tau_s', 'lio_flow_stale_s',
              'lio_flow_max_sigma', 'lio_flow_min_rate_hz', 'lio_flow_rate_win_s',
              'complete_min_coverage_pct', 'complete_rearm_cooldown_s', 'land_descent_rate',
              'land_floor_below_pad', 'land_disarm_after_s', 'land_still_dz', 'land_brake_speed',
              'land_brake_max_s', 'land_disarm_max_range', 'land_max_lead', 'land_ground_range', 'land_ground_margin', 'land_ground_s', 'descend_settle_speed',
              'descend_settle_s'):
        setattr(p, k, float(bt.get(k, getattr(p, k))))
    p.lio_flow_check = bool(bt.get('lio_flow_check', p.lio_flow_check))
    for k in ('slip_window_s', 'slip_max_m', 'stuck_speed', 'stuck_min_dist', 'stuck_s',
              'stuck_backoff_m', 'stuck_backoff_s', 'stuck_wall_radius'):
        setattr(p, k, float(bt.get(k, getattr(p, k))))
    for k in ('slip_trips_max', 'stuck_backoffs_max'):
        setattr(p, k, int(bt.get(k, getattr(p, k))))
    p.stuck_escape = bool(bt.get('stuck_escape', p.stuck_escape))
    for k in ('stuck_hold_s', 'stuck_escape_backoff_m', 'stuck_escape_speed',
              'stuck_escape_timeout_s', 'stuck_disp_m', 'stuck_avg_speed', 'stuck_avg_s',
              'stuck_near_pad_m'):
        setattr(p, k, float(bt.get(k, getattr(p, k))))
    p.stuck_escape_max = max(0, int(bt.get('stuck_escape_max', p.stuck_escape_max)))
    p.stuck_escape_speed = min(max(p.stuck_escape_speed, 0.05), 0.3)     # never above 0.3 m/s
    p.stuck_hold_s = max(p.stuck_hold_s, 3.0)
    p.stuck_disp_m = min(max(p.stuck_disp_m, 0.1), 1.0)
    p.stuck_avg_s = max(p.stuck_avg_s, 1.0)
    for k in ('unstick_after_s', 'unstick_backoff_m', 'unstick_lead', 'unstick_hold_s',
              'unstick_timeout_s'):
        setattr(p, k, float(bt.get(k, getattr(p, k))))
    p.unstick_max = int(bt.get('unstick_max', p.unstick_max))
    p.unstick_check = bool(bt.get('unstick_check', p.unstick_check))
    p.slip_check = bool(bt.get('slip_check', p.slip_check))
    for k in ('drift_window_s', 'drift_base_m', 'drift_path_gain', 'drift_hard_m', 'drift_land_m',
              'drift_flow_lost_s', 'drift_backoff_m', 'drift_lead', 'drift_hold_s',
              'drift_backoff_timeout_s', 'dwell_s', 'dwell_radius_m', 'align_accept_m',
              'align_settle_speed', 'align_settle_s', 'align_timeout_s', 'align_chase_max_m', 'drift_apply_m', 'land_corr_tau_s',
              'land_xy_freeze_m', 'land_lio_stale_s', 'align_avg_s', 'align_far_extra_s',
              'align_near_m', 'align_corr_tau_near_s', 'align_target_rate_mps', 'align_trim_gain',
              'align_trim_max_m', 'return_extend_s', 'return_extend_min_m', 'return_extend_progress_m', 'land_allow_s',
              'dwell_revive_coverage_pct', 'dwell_revive_margin_s', 'dwell_revive_info_s',
              'dwell_revive_lookback_s', 'plateau_detect_pct', 'plateau_fallback_s',
              'plateau_extend_cap_s', 'plateau_extend_no_start_s',
              'finish_revive_coverage_pct', 'rearm_min_interval_s'):
        setattr(p, k, float(bt.get(k, getattr(p, k))))
    p.dwell_revive_max = max(0, int(bt.get('dwell_revive_max', p.dwell_revive_max)))
    p.plateau_revive_max = max(0, int(bt.get('plateau_revive_max', p.plateau_revive_max)))
    p.finish_revive_max = max(0, int(bt.get('finish_revive_max', p.finish_revive_max)))
    p.drift_hard_trips = int(bt.get('drift_hard_trips', p.drift_hard_trips))
    p.dwell_check = bool(bt.get('dwell_check', p.dwell_check))
    p.dwell_trap = bool(bt.get('dwell_trap', p.dwell_trap))
    p.land_mode = str(bt.get('land_mode', p.land_mode)).strip().lower()
    if p.land_mode not in ('offboard', 'auto'):
        p.land_mode = 'offboard'
    p.drift_action = str(bt.get('drift_action', p.drift_action)).strip().lower()
    if p.drift_action not in ('react', 'log'):
        p.drift_action = 'log'
    p.starve_check = bool(bt.get('starve_check', p.starve_check))
    for k in ('starve_frac', 'starve_hold_s'):
        setattr(p, k, float(bt.get(k, getattr(p, k))))
    p.stuck_check = bool(bt.get('stuck_check', p.stuck_check))
    for k in ('height_check', 'tilt_check'):
        setattr(p, k, bool(bt.get(k, getattr(p, k))))
    for k in ('height_band_s', 'ceiling_hold_s', 'range_max_m', 'range_stale_s', 'height_min_rel',
              'height_cruise_rel', 'tilt_max_deg', 'tilt_hold_s'):
        setattr(p, k, float(bt.get(k, getattr(p, k))))
    p.complete_rearm_max = int(bt.get('complete_rearm_max', p.complete_rearm_max))
    p.fuel_restart_max = int(bt.get('fuel_restart_max', p.fuel_restart_max))
    return p
