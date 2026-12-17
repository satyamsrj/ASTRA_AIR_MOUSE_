# Fix B: clearance-aware CameraSweep goals

## What
* `behaviours.py` `CameraSweep`: a goal whose plan_home answer is EMPTY (the service's "no known-free
  cell with min_clear within tol of the goal") is asked again, same goal, with the next radius of
  `camera_search.goal_snap_radii_m` (default in params.py `[]`, shipped yaml `[0.9, 1.5]`, each <=
  `goal_snap_max_m` 1.5). When no radius helps the goal is SKIPPED with a note
  ("CAMERA SWEEP goal (x, y) skipped: no known-free cell with the planner min_clear within R m of it
  (min_clear not lowered); N skipped, next goal"). A skip is not a plan failure (`fails` unchanged), so
  three unreachable goals no longer end the sweep via `max_plan_failures`; timeouts / missing service
  are still counted failures. The "plan ends X m from the goal" check uses the tolerance actually asked.
* `plan_home_service.cpp`: the request-tolerance cap (hard-coded 0.6) is now
  `/nidar/return/planner/max_goal_tolerance_m` (else 0.6). The service still snaps only to cells that
  pass `strictOk(min_clear_)` and are joined to the goal by a known-free segment (`nearestStrict`), so
  min_clear (0.45) and the "never across a wall" rule are unchanged. Without the C++ change the BT
  still works (requests are clamped to 0.6 and fall through to the skip).
* `mission_config.yaml`: `camera_search.goal_snap_radii_m`, `goal_snap_max_m`,
  `return.planner.max_goal_tolerance_m: 1.5`. `params.py`: new keys + clamping (>= goal_tol_m, <=
  goal_snap_max_m, sorted/unique). `apply_mission_config.py validate()`: radii ascending and <= service
  cap, and `return.planner.min_clear_m >= 0.45` (guard against lowering it).
* Tests: `nidar_mission_bt/test/test_camerasweep_clearance.py` (8), `nidar_config/test/test_snap_radii_validation.py` (4).
  C++ `g++ -std=c++14 -fsyntax-only` on plan_home_service.cpp: clean (PCL 1.10, ROS noetic includes).

## Why (evidence)
batch10 runs 223940, 225611, 230901, 232251 (`coverage_return_rca/b10/*/raw/fuel.log.gz`): each logs exactly 3
`[plan_home] no known-free cell with 0.45 m clearance within 0.40 m of the goal` (12 total), 0.1 s apart,
e.g. goals (0.24,-1.18), (0.24,-2.68), (0.24,-7.47) at t=796 s, and (0.24,-8.97), (0.29,-0.88),
(0.24,-7.47) at t=650 s: three consecutive failures = `max_plan_failures` 3, so the whole sweep ended
without flying anything. All the goals sit at x~0.24 (the wall side), i.e. the tracker proposes
viewpoints inside the inflated margin.

## Risk
* A snapped viewpoint can be up to 1.5 m off the ideal one: lower framing gain (the tracker keeps
  scoring from the real pose, so the sweep ends on target_pct / budget as before).
* A larger tolerance means a larger `nearestStrict` ring search (up to 15 rings at 0.1 m res.,
  clearance results are cached); the service has its own 2.6 s budget.
* If a run reports a goal "planned" 1.2-1.5 m from the tracker goal, check framing in the run's
  camera coverage log.
* No clearance, inflation, inset or guard distance is reduced.

## Rollback
`patch -R -p1 < patch.diff` from the repo root (the new test files become empty; delete them), or copy
`orig/` over the repo. Config-only rollback: set `goal_snap_radii_m: []` (the BT reverts to the old
behaviour exactly; then also `max_goal_tolerance_m` is unused).
