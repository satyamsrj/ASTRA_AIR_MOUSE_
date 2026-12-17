# 2026-11-27 plan_home: map-planned RETURN route (with review fixes)

## Why

In the last maze run, RETURN retraced 123 crumbs: 51.9 m in 300 s, then timed out and landed
4.7 m from the pad. The known-free route was about 22 m. Centring was added because in RETURN
the drone sat about 0.415 m from walls (guard hard limit 0.40), and the guard's clamp cut the
setpoint lead by about 50%. Guard, inflation and FC values are **unchanged**.

## What

### exploration_node: `/planning/plan_home` (`nav_msgs/GetPlan`)

The service lives in `exploration_manager/src/plan_home_service.cpp` and is registered at the
end of `FastExplorationFSM::init`. It works on FUEL's live SDFMap, in frame `map_ros/frame_id`
(camera_init).

1. **Height.** Planning z is `req.start.pose.position.z` when it lies inside the planning box
   (the BT sends `cruise_z_camera_init`). Otherwise it is `~plan_home/z_cruise`, else
   `/traj_server/traj_server/z_cruise`, else 1.24.
2. **Goal.** The goal is moved to the nearest strict cell within `min(req.tolerance,
   max_goal_tolerance 0.6)`. The BT sends 0.15. The candidate must also be in line of sight of
   the requested goal (every sample known FREE), so it is never snapped across a thin wall.
3. **A\*.** A dedicated instance with its own parameters under `~plan_home/astar/`: lambda_heu
   1, 0.5 s, res 0.1, 300k nodes, escape_radius 0.5. It searches the cruise plane only
   (`planar_`), never uses an exploration escape zone (`allow_escape_ = false`) and never
   manages one (`manage_escape_ = false`). The nearest-admissible nudge stays in the plane. A
   start within 1% of an A\* cell edge is moved inside by at most 1 mm; this avoids an A\* issue
   that already existed: nodes collide in the index map and the search seals itself in. The
   shared `astar/*` values in algorithm.xml are unchanged.
4. **Shortcut.** A segment is accepted only if every sample at 0.05 m is in the box, known FREE
   (never UNKNOWN), non-inflated, with raw clearance >= min_clear. min_clear is
   `~plan_home/min_clear`, else `/nidar/return/planner/min_clear_m`, else 0.45.
5. **Centring** (`center_max_shift`, default 0.30; 0 = off). Resample at <= 0.3 m, then
   hill-climb raw clearance in 8 directions at 0.05 m steps, through FREE, non-inflated cells
   only. A second shortcut follows that may give back at most 0.05 m of the gained clearance.
   Then full verification. The un-centred path is kept if verification fails or if the minimum
   clearance got worse.
6. **Verification.** Every segment is re-checked at 0.05 m. Inside the band near the true start
   a sample must be known FREE with clearance >= max(0.32, clearance at the start - 0.02).
   Nothing passes -> **empty plan**.
7. **Cost.**
   - Clearance probes search rings outward in x/y with ±0.30 m in z, stop early, and are cached
     per voxel.
   - Wall-clock budget is `budget_s` 0.8 s. Past it, the shortcut keeps the remaining A\* nodes
     and centring is skipped, but verification always runs.
   - Offline calls took 2–31 ms.
8. **Log.** One line per call: cells expanded, A\* / shortcut / final length, waypoint count,
   mean/min clearance before -> after centring, ms, start inside the band, map FROZEN.

### path_searching/Astar

Two new public members, `planar_` (default false) and `allow_escape_` (default true). With the
defaults the old behaviour is unchanged. The class layout changed, so path_searching,
active_perception, plan_manage and exploration_manager were all rebuilt.

### Mission tree (`nidar_mission_bt`)

- **Crumb history.** `Breadcrumbs.history` / `history_tags` hold every crumb laid, append-only.
- **Map route.** Used only while **no drift shift is applied**, because the map is in the
  drifted LIO frame and untagged.
  - The request runs in a background thread (`ActiveOutputs.plan_home`). The tree holds a fixed
    point for at most 2 s; the tick and heartbeat are never blocked. A request that is still
    outstanding is logged.
  - The plan is rejected if it ends more than `goal_tol_m` (0.15) from the goal.
  - The route is resampled at 0.3 m, then the usual door tail is added. All tags are zero.
- **Corner-limited carrot.** On a map route the tree aims at the farthest planned point within
  the 1.0 m lead, never past the next corner (turn > 15°, the goal, the tail). Corners are
  accepted within 0.15 m (`interior_accept_m`), or after `corner_dwell_s` 2 s within 0.35 m if
  the guard holds the drone off. The test follower stays within 0.12 m of the polyline at an L
  corner, and the planned return takes 20.0 s against 31.1 s for the trail.
- **Drift during a map route.** If a drift shift is applied while flying a map route, the tree
  switches to the crumb graph (or the trail). It does not replan.
- **Crumb graph.** Dijkstra on the drift-corrected positions (`p - tag`) to the crumb nearest
  the unshifted goal. Edges join consecutive crumbs, plus crumbs closer than `crumb_link_m`
  (0.5) whose tags agree within 0.05 m. Waypoints keep their tags. If there is no graph route,
  the trail is flown exactly as before.
- **Replans.** At most 3, after 2 stuck back-offs on a map route. The stuck timer is reset on
  every new route and every request. The deadline, `_extend` and `_refresh` are unchanged.
- **Disabled.** `enabled: false`, or a missing parameter, gives exactly the old waypoints, tags
  and note (tested). Bool parameters given as strings (`'false'`) are parsed.

### mission_config.yaml

`nidar.return.planner` holds enabled, service, min_clear_m, resample_m (0.3),
interior_accept_m, goal_inside_m, goal_tol_m, max_replans, replan_backoffs, call_timeout_s,
service_wait_s and crumb_link_m. `apply_mission_config.py --check` reports 0 changes; no launch
or generated file changed.

## Verification (no sim run)

- **Build.** `catkin build exploration_manager` builds the whole chain. No new warnings.
- **Tests:**

  | Suite | Before | After |
  |---|---|---|
  | nidar_mission_bt | 203/203 | 223/223 (20 in `test_planhome.py`) |
  | nidar_safety | 259/259 | 259/259 |
  | nidar_config | 44/45 | 44/45 |

  The nidar_config failure was there before: `test_hw_safety_params` fuel_map 36 x 16.
- **Offline C++ check.** `tools/plan_home_offline_check.cpp`, output in
  `tools/plan_home_offline_check_run.log`. It uses a private rosmaster on port 11399 and a
  synthetic map, no Gazebo. All 10 cases pass:
  - six routes, each with 0 bad samples at 0.02 m and centred minimum clearance 0.45–0.67 m
  - thin-wall goal: not snapped across, empty plan
  - start in unknown space: empty plan
  - start inside the band: escapes
  - exploration escape zone active over the band: ignored, and the route is clean

## Roll back

From the repo root:

    patch -p1 -R < PLANNING_DOCS/patches/2026-11-27_plan_home/plan_home.patch
    cd catkin_ws && catkin build exploration_manager     # rebuilds the chain (astar2.h)

Alternatively, copy `orig/` back and delete the 3 added files (`plan_home_service.h/.cpp`,
`test_planhome.py`); `files.txt` lists every touched file. To disable without reverting, set
`nidar.return.planner.enabled: false`.
