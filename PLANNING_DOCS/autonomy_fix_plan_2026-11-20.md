# Autonomy fix plan (20 Nov 2026)

Four open simulation issues: FUEL map freeze, near-wall jerk, Opus review MAJOR-5, rear blind-spot validation.
The hard limit (0.40 m) and the brake's stopping guarantee stay as they are. No FC changes.

## Margin changes already tried, and why they are out of scope
| Attempt | Result |
|---|---|
| Guard slow_m 0.60 / 0.65 / 0.70 / 0.85 | Narrower zones touched walls; 0.85 made the drone jerky (j_rms 1.10 -> 1.43, batch i -> k) |
| FUEL obstacles_inflation 0.45 (12 Nov) | Stalled and still struck walls; reverted |
| FUEL dist0 change (round 2 E, 17 Nov) | Worse safety and coverage; rolled back |

Conclusion: the jerk comes from how the guard limits motion, not from where it starts. The fix
changes the mechanism and keeps every margin.

## Workstreams (no shared files)

### WS-1 FUEL map freeze (Sonnet)
Files: `catkin_ws/src/fuel/fuel_planner/plan_env/**` (map_ros.cpp, sdf_map.*),
`exploration_manager/src/fast_exploration_fsm.cpp`, `exploration_manager/include/**`,
`active_perception/src/frontier_finder.cpp` and its header.
1. Instrument map_ros: cloud and pose callback counts, sync drops, every early return with its reason,
   scan-to-pose stamp gap, last map-update time. Log at 1 Hz (throttled), plus a ROS topic
   `/sdf_map/health` (std_msgs/String JSON).
2. Find the freeze cause from the code path (time sync queue, pose out of map bounds, a stuck flag)
   and fix the root cause if the code shows it.
3. Freeze guard: while the map has not updated for > 3 s, frontiers are not retired and the
   "no frontier -> FUEL completed" exit is blocked. FUEL holds or replans instead.
4. Optional fault: map frozen 30 s while the drone moved > 3 m -> publish a fault the BT can read.
5. Build FUEL (catkin), no simulation.

### WS-2 Guard mechanism + MAJOR-5 (Sonnet)
Files: `catkin_ws/src/nidar_safety/scripts/clearance.py`, `flight_envelope_guard.py`,
`catkin_ws/src/nidar_safety/test/test_clearance.py`, `test_flight_envelope_guard.py`,
`catkin_ws/src/nidar_config/config/flight_envelope_guard.yaml`, the guard section of
`mission_config.yaml` (no other section).
1. Measure first: from existing s1 and s3 guard CSVs, rank which guard mechanism produces the
   near-wall jerk (brake, cap, push/clamp, accel FF, position smoothing).
2. Limit only the velocity component toward the wall. The tangential (along-wall) part passes
   through untouched, and the limit is C1-continuous in distance (no corners at slow_m).
3. MAJOR-5: position smoothing never moves the setpoint toward a sector that has no recent LiDAR
   return (unseen) or toward a wall closer than slow_m.
4. Keep hard_m 0.40, slow_m 0.85, the brake's stopping guarantee and the rear cap. Unit tests for
   each change. No simulation.

### WS-3 Review (Opus)
After WS-1 and WS-2: review both diffs for correctness and safety regressions (wall strikes,
stuck states, frontier logic). Blockers are fixed before the batch.

### WS-4 Validation batch (main session, Haiku monitor)
One 10-run batch with everything applied, which also validates the rear blind-spot fix.
Pass bar against s1:
- 0 SAFETY aborts and 0 wall strikes.
- 0 map freezes, or a freeze held without early "FUEL completed".
- Coverage median >= s1.
- j_rms below s1's 1.45.
- Rear contacts lower than batch k.

A failing workstream is reverted with its patch in `PLANNING_DOCS/patches/2026-11-20_autonomy/`.
