# Fix F: return wall-hold escape (replan, then slow back-off)

## What
`behaviours.py FollowBreadcrumbs` gets a second stuck mechanism that does NOT depend on the distance to the waypoint:
`_check_escape()` (called from `update()` right after `_check_stuck`) starts a hold timer whenever
`c.ground_speed() < stuck_speed` (0.08 m/s). After `stuck_hold_s` (8 s) it fires an escape; escapes alternate
1) **replan** from the current pose (`_request_plan(initial=False)` -> plan_home, the normal poll/fallback path
applies), 2) if still held another 8 s: **back-off** (`_start_escape_backoff` / `_run_escape`): target 0.6 m
away from the nearest wall chosen by the new pure helper `logic.safe_backoff` (steps along `c.wall_push`, rejects
any sample that is closer to an occupied point than the start, minus 2 cm; None if < 0.15 m is possible), falling
back to `ctx.crumbs.backoff_route` (the flown trail, as the un-stick uses) when no wall is mapped within
`stuck_wall_radius`; commanded with `motion.toward(..., lead = stuck_escape_speed <= 0.3 m, keep_yaw=True)`; aborts
if the vehicle gets > 5 cm closer to a wall than at the start, after `stuck_escape_timeout_s` (8 s), or on a pilot
takeover. At most `stuck_escape_max` (4) escapes per return (2 replans + 2 back-offs). Every step is logged
("RETURN ESCAPE n/N: held X s ... replanning | backing off ... | back-off done/timed out/aborted | budget spent").
No planner configured -> the first escape goes straight to the back-off. Blocked while pending plan, existing
back-off, corner dwell, relocalising or pilot.
Config: `mission_bt.stuck_escape`, `stuck_hold_s`, `stuck_escape_max`, `stuck_escape_backoff_m`,
`stuck_escape_speed` (params.py clamps to 0.05..0.3), `stuck_escape_timeout_s`; generator `validate()` rejects
speed > 0.3, hold < 3 s, max outside 0..8. The existing `_check_stuck` (3 s, `stuck_min_dist` 0.30, 6 per mission) is untouched.
Tests: `test_return_escape.py` (23: timing, replan-then-back-off, alternation and max, any-distance, moving, reset,
off switches, no-planner, trail fallback, abort, timeout, pilot, safe_backoff geometry, param clamps, shipped yaml),
`nidar_config/test/test_escape_validation.py` (4).

## Why (evidence)
`coverage_return_rca/NOTES.md`: "b10 run4: plan_home OK 650.8 (29.2 m); cmd speed<0.02 for 67% of 255 s return, gt
path 50.7 m" and "b8 run5: hover cam (6.9,-3.7) 828-1116" (the return hovered 288 s at a wall). `_check_stuck`
cannot fire there: it needs `d >= stuck_min_dist`, resets on any speed >= 0.08, and shares a whole-mission cap of 6.

## Risk
* A back-off during a return moves the vehicle (0.6 m) near walls: bounded by the monotone-clearance rule, the 0.3 m
  setpoint lead (the flight envelope guard still clamps near walls) and the abort; the replan comes first.
* "Slow" is a setpoint-lead cap (the same convention as the drift back-off); the actual speed is set by the PX4
  position loop. Verify on a log (cmd lead <= 0.3 m, gt speed) before relying on it.
* A legitimately slow return (< 0.08 m/s for 8 s, e.g. waiting on the guard) would trigger a replan; harmless, bounded by 4.
* Not run in simulation (not allowed here); unit-level only.

## Rollback
`stuck_escape: false` (or `stuck_escape_max: 0`) in mission_config.yaml restores the old return exactly. Full
rollback: `patch -R -p1 < patch.diff` (delete the 2 new test files), or copy `orig/` back.
