# Wall-strike fix proposal (read-only analysis, 12 Nov 2026)

Scripts used (all `nice -n 19`, short windows): scratchpad/wall/{ext.py,an.py,ov.py,w.py,c2.py,mp.py,np_.py}.
Frames: bundle `streams.cmd` is camera_init (`x_w=-cy, y_w=cx-9.5`); world distances come from the arena mesh
(`g.py` point-to-triangle). "Corrected" cmd = cmd shifted by the instantaneous LIO-vs-truth offset, i.e. where the
vehicle would physically be if PX4 tracked the cmd perfectly.

## 0. Corrections to the working picture

| Strike | Who was commanding | Evidence |
|---|---|---|
| 173044 t≈705 | **FUEL** (traj_id 894-908), escape zone **active** | fuel.log 704.548: "start (8.30 5.08) inside the inflated band with 0.36 m raw clearance; escape zone r=1.0 m, clearance >= 0.35 m" |
| 194424 t≈487 | **Mission BT RETURN** (traj_id 3 = `FollowBreadcrumbs`, behaviours.py:759), *not* FUEL | exploration_completed at 458.5; cmd has zero velocity and steps every 0.5-1.5 s |
| 204554 t≈1190 | **Mission BT RETURN** (traj_id 3) | exploration_completed at 1182.6 |

So 2 of 3 strikes came from commands that never pass through FUEL's map, inflation, optimizer or checkTrajCollision.
Planner tuning alone cannot fix those. Raising inflation to 0.45 didn't help for the same reason.

Two more findings that change the margin budget:
* **The FUEL map dropped the wall the drone hit in 204554.** At the contact point (world -3.42,4.00) the 5x5-cell window
  went from 38 occupied (t 512-1112) to 0 occupied, all FREE (t ≥1142). Over the same interval total occupied voxels fell
  36 928 → 31 236. At the strike the FUEL map put the nearest occupied voxel 1.43 m from the true wall. (Total occupancy also
  stayed exactly constant from 752 to 1112 s, so the map stopped updating during the churn.) Only a map-independent check
  would have caught this.
* **LIO vs truth was 0.15-0.40 m during flight** (0.08 m at t=20, then 0.17-0.27 m in all three runs, 0.34-0.40 m in 204554
  at 820-1020 s). At the 173044 wall the FUEL map put the cmd 0.345-0.36 m from occupied voxel centres, while the truth
  (corrected) distance was 0.02-0.21 m. That is a 0.13-0.18 m map/pose-vs-truth gap, as large as the whole 0.13 m margin
  (0.40 − 0.2697). Localisation is not the *trigger*, but it uses up the margin the inflation was sized for.

## 1. Why setpoints end up inside the 0.40 m band (FUEL path)

1. **The escape zone legally plans at 0.30-0.35 m.** `exploration_manager/launch/algorithm.xml:391-395`
   (`escape_zone_radius 1.0`, `escape_min_clearance 0.30`, `escape_max_clearance 0.35`, `escape_ttl 10`). It is set in
   `path_searching/src/astar2.cpp:123-133` whenever the plan start is inside the band. `checkTrajCollision` accepts those
   cells (`plan_manage/src/planner_manager.cpp:113`, `isEscapePassable`, `plan_env/src/sdf_map.cpp:658-675`). A 1 m radius
   held for 10 s lets the trajectory run *along* the wall at 0.35 m, not just leave it. 173044 shows exactly this: the zone
   was active at 704.5 and the cmd stayed 0.345-0.36 m from map voxels until contact.
   Clearance is measured to voxel *centres*, so the real surface is up to 0.025 m closer.
2. **Nothing hard-checks the optimized B-spline.** `planExploreTraj` (`planner_manager.cpp:272-345`) fits a uniform B-spline
   to the A* path, which itself sits on the band edge. A uniform B-spline cuts corners, because it does not pass through its
   control points. The spline is then optimized with `optimize(ctrl_pts, dt, cost_func, 1, 1)` (l.342), which means 2000
   iterations but **5 ms** (`max_iteration_time2 0.005`, algorithm.xml:432). The distance term is soft:
   `bspline_optimizer.cpp:310-312` applies `(dist-dist0)^2` with `ld_dist 10`, against `ld_smooth 20` and
   `ld_feasi`/`ld_time`. No post-optimization rejection follows. `safetyCallback` (fast_exploration_fsm.cpp:603-613, 20 Hz)
   only triggers a replan and keeps flying the current trajectory. 309, 40 and 800 "collision at" lines appear in the three
   fuel logs.
3. **Viewpoints are a minor cause.** `frontier/min_candidate_clearance 0.10` + `viewpoint_standoff 0.25` (algorithm.xml:263,
   278) fall back to standoff 0 when nothing clears (`frontier_finder.cpp:834,900`), so corner targets like (-4,4) and (-7,-3)
   stay pickable. This drives the 204554 churn but did not cause a strike directly.

## 2. Why the drone lags then overshoots: the velocity feed-forward is discarded

**Root cause (bug):** `nidar_safety/scripts/flight_envelope_guard.py` publishes `/mavros/setpoint_raw/local` **only from
`timer_cb`** (l.780, 20 Hz). `fuel_cb` builds a target with velocity FF (type_mask l.553-558, velocity l.627-629) but only
stores it in `last_valid_command` (l.633). `timer_cb` then re-sends it with
`IGNORE_VX|IGNORE_VY|IGNORE_VZ` and velocity zeroed (l.718-734). PX4 therefore runs a pure P position loop.

Measured from the ULogs:
* `trajectory_setpoint.velocity` is NaN in **92-94 %** of samples (194424: 193/2516 finite, 173044: 212/3598).
* While cruising above 0.3 m/s, median position error / speed = **1.04 s** in both runs, and `1/MPC_XY_P = 1/0.95 = 1.05 s`.
  That is the P-only steady-state lag: 0.44 m/s × 1.05 s ≈ **0.46-0.49 m** of lag.
* The guard's step limiter (`max_setpoint_step_m 0.5`, `limit_setpoint_step` l.43-65, applied l.575-585) also keeps the sent
  setpoint ≤0.5 m from the *current* pose, on the chord toward the requested point. That carrot cuts corners.
* Overshoot example, 194424 481-484 s: the cmd stayed 0.42-0.55 m from the wall while the vehicle, carrying 0.6-0.7 m/s normal
  to the wall from the previous leg, closed to **0.15-0.27 m**. The vehicle ended up 0.25-0.35 m *beyond* the setpoint
  toward the wall. With no velocity reference, deceleration only starts once the position error turns around.

PX4 sim params (from the ULog): MPC_XY_P 0.95, MPC_XY_VEL_P_ACC 1.8, MPC_XY_VEL_D_ACC 0.2, MPC_ACC_HOR 3, MPC_JERK_AUTO 4
(not used in offboard). These are reasonable. **No FC parameter change is needed or proposed.**

## 3. Hard last-line guard: proposed design

Where: `flight_envelope_guard.py`, the single choke point for both FUEL and mission commands (it would have seen all three
strikes). The geometry goes in a new pure-numpy module `nidar_safety/src/nidar_safety/clearance.py`, unit-testable like
`limit_setpoint_step`.

Source: **the current LiDAR scan in body frame**, `/cloud_registered_body` (FAST-LIO, `laserMapping.cpp:1567`,
`scan_bodyframe_pub_en: true` in `FAST_LIO/config/mid360.yaml:30`; confirm the topic name in the onboard launch). This
needs neither the map nor localisation. That matters because in 204554 the map had erased the wall and LIO was 0.17-0.4 m
off. Keep points with |z_body| < 0.15 m and range 0.1-2.0 m (~1-3 k points), and cache them per scan (10 Hz).

Rules per accepted command (after the step limiter, before the boundary velocity clamp at l.599):
* `R_HARD = collision_radius + 0.05 = 0.32 m`, `R_SLOW = 0.60 m`, `K = 1.2 s^-1`.
* Rotate cmd into body: `c_b = R(yaw)^T (cmd - pose)`. If any obstacle point lies within R_HARD of the segment 0→c_b, shorten
  c_b to the last safe sample (0.05 m steps). If even the origin is < R_HARD, set the cmd to `pose + n·(R_HARD - d_min)`,
  where n is the unit vector pointing away from the nearest points (push-out).
* Velocity cap: with d_min and n from the scan, cap the velocity component toward the wall at `max(0, K·(d_min − R_HARD))`.
  That gives 0 at 0.32 m, 0.17 m/s at 0.46 m and 0.34 m/s at 0.60 m. Motion away from or along the wall is untouched.
* If the scan is older than 0.3 s, fall back to the existing behaviour (and the VISION_STALE path) and log it.
* Diagnostics: add `CLEARANCE_CLAMP`/`CLEARANCE_PUSH` codes to the existing diag CSV.

Cost: ~1-3 ms numpy per scan + O(N) segment test per command; with FF published at the incoming command rate (~100 Hz) the
segment test may need to run on a 30 Hz decimation. Risk: phantom points (props, landing gear, dust) → crop the body box
(|x|,|y| < 0.30 m). Pinch points narrower than 2×0.32 = 0.64 m can no longer be traversed. That is intentional (span 0.539 m).
The arena's doors (0.95-1.15 m) and the FUEL band (0.80 m minimum corridor) are wider. Real drone: **yes**, the main value
is there. It is a companion-computer change, not FC.

Rejected alternatives: (a) ESDF check inside traj_server: misses mission commands and the erased-map case. (b) `/map_2d`
EDT: localisation-dependent, though an acceptable fallback if the body cloud is unavailable. (c) PX4 collision prevention
(CP_DIST): not active in offboard, and an FC change.

## 4. Ranked minimal change list

### P1 — Send the velocity feed-forward to PX4 (bug fix; sim + real)
`nidar_safety/scripts/flight_envelope_guard.py`
* l.633 area (end of accept branch in `fuel_cb`): **add** `self.pub_target.publish(target)` right after
  `self.last_valid_command = target` / `self.last_valid_time = ...` (l.633-636), so each accepted command goes out
  immediately with its FF.
* l.713-734 `timer_cb`, `has_recent_valid` branch: old = always `IGNORE_VX|VY|VZ` + zero velocity. New: if
  `(now - self.last_valid_time) < 0.15 s` **skip publishing** (fuel_cb already streams at ≥20 Hz). Otherwise keep today's
  position-only hold with zero velocity, i.e. the current code. The 2.0 s hold window is unchanged.
* `test/test_flight_envelope_guard.py`: add a case asserting that an accepted command publishes with velocity not ignored,
  and that a stale (>0.15 s) command is re-sent position-only.

Expected: lag 0.46-0.49 m → ≲0.1 m and the overshoot mechanism goes away, because PX4 now gets the trajectory's
deceleration. The 0.5 m step limiter will almost never engage. Coverage/time: neutral to slightly better (fewer
"collision detected" replans because the vehicle stays on the planned spline). Risk: mission-mode commands that integrate
their own setpoint (`motion.position_cmd`, entry) now also get FF. Those already carry consistent vx/vy, and `toward()`/
`hold_at()` send zero, so nothing changes for them.

### P2 — Body-frame clearance guard (§3; sim + real)
New `nidar_safety/src/nidar_safety/clearance.py` (+ `setup.py`/`catkin_python_setup` in `nidar_safety/CMakeLists.txt`). Hook
in `flight_envelope_guard.py` between l.585 (after step limiter) and l.599 (velocity clamp). Add params under
`safety.guard.clearance` in `nidar_config/config/mission_config.yaml` (enable, hard_m 0.32, slow_m 0.60, gain 1.2,
cloud_topic), wired through `scripts/apply_mission_config.py`. Expected: catches all three strike geometries. Coverage loss:
small. It only bites below 0.60 m and only on the wall-normal component; FUEL already plans ≥0.40 except in the escape zone.

### P3 — Make the RETURN leg clearance-aware (sim + real)
`nidar_mission_bt/src/nidar_mission_bt/behaviours.py:759`: `toward(c.pose, c.yaw, wp, 1.0, 3)` → first move `wp` outward to
≥0.45 m clearance using the `/map_2d` wall cells the tree already caches (`cache.py:69`; reuse the push direction already
used by `_check_stuck`, l.763+). Then call `toward(..., 0.6, 3)` (lead 1.0 → 0.6). The 204554 crumb at (-3.62,3.73) was 0.21 m
from the true wall. Expected: return time +5-10 %, no coverage effect. P2 covers this case anyway, so P3 can wait if
time is short.

### P4 — Tighten the FUEL escape zone (sim + real)
`fuel/fuel_planner/exploration_manager/launch/algorithm.xml`
* l.391 `astar/escape_zone_radius` 1.0 → **0.5**
* l.395 `astar/escape_ttl` 10.0 → **3.0**
* l.393 `astar/escape_min_clearance` 0.30 → **0.32** (= R_HARD; never plan where P2 would push back)

Exit only, no wall-following inside the band. Risk: a few more "stuck" → BT backoff events. Watch the stuck count in the
batch. No rebuild (params only).

### P5 (optional, needs a build) — Reject B-splines that end up inside the band
`plan_manage/src/planner_manager.cpp:342-343`: after `optimize`, sample the spline every 0.05 s. If any point has
`getDistance < obstacles_inflation - 0.05` and is not `isEscapePassable`, re-optimize once with `ld_dist` ×3. If it still
fails, return failure so the FSM replans. Only do this if P1+P2 batches still show sub-0.40 m tracking; it costs some
planning time and adds no_path events.

Not recommended: raising `obstacles_inflation` again (already shown to cost 12 m² and still strike), and any MPC_* change.
**If someone later wants MPC_XY_P/MPC_XY_VEL_* changed on the real aircraft, that is an FC parameter change and needs the
user's explicit approval.**

## 5. Cheap verification plan

1. **Offline, no sim (minutes, nice'd):** unit tests for `clearance.py` (segment clamp, push-out, velocity cap). Replay the
   three strike windows: feed corrected cmd + truth pose + a mesh slice at z±0.15 (as a stand-in for the scan) through
   `clearance.py`. Pass: the clamp/cap engages ≥0.5 s before truth clearance < 0.27 m in all three.
2. **P1 alone, 2 runs** on arina_v3_tough. Pass: ULog `trajectory_setpoint.velocity` finite in >90 % of offboard samples;
   cruise error/speed < 0.3 s (`scratchpad/wall/ov.py`); no motor saturation outside contact; coverage ≥ last batch median.
3. **P1+P2(+P4), 10-run batch** (same harness as the 15-run trials). Pass: 0 strikes (motor saturation + drop); min truth
   centre-to-mesh clearance ≥ 0.30 m in every run, p1 ≥ 0.33 m; coverage median within −5 % of the 0.40 baseline;
   mission time within +10 %; diag CSV shows CLEARANCE_* events counted, not continuous (<2 % of commands).
4. **P3** checked in the same batch on the RETURN legs: min clearance on traj_id 3 ≥ 0.40 m.

Relevance to the real drone (prop radius 0.2435 m): P1, P2, P3 and P4 all apply. P1 is the most important: on hardware the
P-only lag would be the same 1/MPC_XY_P plus real latency. None of them touch FC parameters.
