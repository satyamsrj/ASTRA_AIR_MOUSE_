# Fix A (FUEL planner): smoother hand-over, fewer replans, yaw and speed caps (17 Nov 2026)

Source: `PLANNING_DOCS/jerky_motion_diagnosis_2026-11-17.md`, causes 1, 5 and 6. The code comments are tagged `2026-11-17 smooth A`.
Status: built, plus an offline check (below). **Not flown.** The 10-run sim batch is the real test.

## Rollback
- Everything: `cd /home/developer/NIDAR && tar xzf PLANNING_DOCS/patches/2026-11-17_smooth/before_A_snapshot.tar.gz`, then `catkin build --no-deps active_perception exploration_manager plan_manage`.
- Or: `git apply -R PLANNING_DOCS/patches/2026-11-17_smooth/A_planner.patch` (checked with `--check -R`), then the same build.
- Most changes can also be switched off with parameters, with no rebuild (see the per-change "Undo").
- The snapshot also holds `nidar_bringup/launch/nidar_fuel_upstream.launch`. That file is unchanged.

## Files
- `catkin_ws/src/fuel/fuel_planner/plan_manage/src/traj_server.cpp` (most of the change)
- `catkin_ws/src/fuel/fuel_planner/exploration_manager/src/fast_exploration_fsm.cpp`
- `catkin_ws/src/fuel/fuel_planner/exploration_manager/include/exploration_manager/fast_exploration_fsm.h`
- `catkin_ws/src/fuel/fuel_planner/exploration_manager/include/exploration_manager/expl_data.h`
- `catkin_ws/src/fuel/fuel_planner/active_perception/include/active_perception/frontier_finder.h`
- `catkin_ws/src/fuel/fuel_planner/active_perception/src/frontier_finder.cpp`
- `catkin_ws/src/fuel/fuel_planner/exploration_manager/launch/algorithm.xml`

## Changes

### 1. Hand-over bridge (cause 1): traj_server.cpp `cmdCallback`, `evalBridge`, `oldTrajState`
- **Old:** when `replanCallback` had cut the trajectory and the new one had not arrived yet, the server published the cut point with v = a = 0. That is the 0.6 → 0 → 0.6 m/s dip. All 19 hold onsets on 16 Nov came from about 0.6 m/s (0.27-0.98).
- **New:** this applies only when the trajectory was cut, i.e. `traj_duration_` is shorter than the spline's natural length (a replan is pending):
  - For `bridge_time` = 0.3 s (clamped to ≤ 0.3), the server keeps commanding the old spline past the cut. That motion was already collision-checked. Past the spline's natural end it extrapolates along the end velocity with a = 0.
  - After that, it brakes along the bridge-end velocity with a cosine speed ramp at peak deceleration `bridge_brake_acc` = 1.5 m/s². From 0.6 m/s that takes 0.63 s and 0.19 m. It then holds.
- **Deviation from the brief:** the brief said "extrapolate along the end velocity, a = 0". I follow the old spline instead, because a straight line leaves the checked path on curves. In the arc test the bridge stayed within 5 mm of the arc. A straight line would not.
- **Original behaviour kept:**
  - A trajectory that runs to its natural end still holds its end point with v = a = 0.
  - On NO_FRONTIER the FSM now publishes `/planning/finish_hold` (std_msgs/Empty, new topic) just before FINISH. traj_server then uses the old stop. If the bridge had already started, it stops where the command is, with no jump back.
  - The next accepted bspline clears the flag (the FINISH re-check found more work).
- **Continuity when the new trajectory takes over (switch blend):**
  - On the first tick inside a new trajectory, the server measures the offset between the last command (extrapolated to now) and the new spline, in position, velocity and acceleration.
  - It fades the offset out over `blend_time` = 0.25 s with a cosine weight.
  - A position offset over `blend_max_offset` = 0.15 m (XY) is not blended. That case keeps the old jump, with a warning.
- **Also fixed:**
  - `t_cur < 0` used to publish uninitialised pos/vel/acc ("invalid time"). It now re-sends the previous command.
  - `jer` was uninitialised in the end branch. It only fed the energy sum.
- **Supporting FSM change (`callExplorationPlanner`):**
  - Old: `start_time = (now > time_r) ? now : time_r`. New: always `time_r`.
  - The start state is taken from the old trajectory at `time_r`, so a slow plan stamped "now" replayed the new trajectory from a point the command had already passed. That was a backward step of v·(latency − replan_time).
  - So that traj_server's stale guard (late > 0.5 s) does not undo this, it now keeps the bspline's own timing when the spline at that timing is within `blend_max_offset` of the last command. Otherwise the old re-time/reject logic runs unchanged.
- **Undo:**
  - `traj_server/bridge_time: 0.0` and `traj_server/blend_time: 0.0` give the old end-branch behaviour.
  - The `start_time` change and the keep-timing check need the patch reverted. The old line is quoted in a comment at fast_exploration_fsm.cpp:438.

### 2. replan_time mismatch (cause 1): traj_server.cpp `main`
- **Old:** `nh("~").param("fsm/replan_time", 0.1)` read `/traj_server/fsm/replan_time`, which nothing sets, so it got 0.1. The planner uses 0.2.
- **New:**
  - It reads the private param if set.
  - Otherwise it reads `/exploration_node/fsm/replan_time` (0.2 from algorithm.xml).
  - Otherwise it uses 0.2.
  - The value and its source are logged at start.
- **Effect:** the cut moves from replan + 0.4 s to replan + 0.5 s.
- **Undo:** set `<param name="fsm/replan_time" value="0.1"/>` inside the traj_server node in `nidar_bringup/launch/nidar_fuel_upstream.launch`.

### 3. Earlier replan trigger (cause 1): algorithm.xml
- **Change:** `fsm/thresh_replan1` 0.5 → **0.8** s.
- **Why this option:**
  - It is a one-parameter change with no new code path.
  - The alternative ("time_to_end > replan_time + margin") is the same test with a computed threshold. With replan_time 0.2 and a realistic margin (planning plus FSM queueing, about 0.17 s median, p90 about 0.23, tails over 0.4 s) it lands at about 0.6-0.8 s anyway.
  - 0.8 s leaves about 0.6 s of slack after the 0.2 s replan_time.
- **Cost:** the "traj fully executed" replan fires 0.3 s earlier on every trajectory.
- **Undo:** set it back to 0.5.

### 4. Redundant replans (cause 5): fast_exploration_fsm.cpp EXEC_TRAJ, `canSkipReplan`; frontier_finder `isFrontierCovered(pos, tol, near_covered)`
- **Old:**
  - "cluster covered" fired whenever ANY frontier in the map-update box got covered.
  - "periodic" fired every 1.5 s.
  - On 16 Nov, 134 of 209 replans kept the identical target.
- **New:** a "cluster covered" or "periodic" replan is skipped only when ALL of these hold:
  - `fsm/skip_redundant_replan` is true (the code default is false; algorithm.xml sets true).
  - No covered frontier owns a viewpoint within `fsm/skip_target_tol` = 1.0 m of the committed target (`ed_->last_next_pos_`).
  - The trajectory is younger than `fsm/skip_max_age` = 3.0 s, so the tour is still re-optimised at least every 3 s.
  - It has more than `fsm/skip_min_time_left` = 1.0 s left.
  - There is a committed target, it is not yet reached (`target_reached_dist`), and it still has a live viewpoint within `target_match_dist`.
  - The vehicle is within 0.5 m of the trajectory's current point, so PLAN_TRAJ's divergence check still gets to run.
- **Never skipped:** the collision replan (`safetyCallback`) and "traj fully executed".
- **Unchanged:** `last_progress_time_` (the stall clock) is still updated on every covered detection, skipped or not.
- **Undo:** `fsm/skip_redundant_replan: false`, which restores upstream exactly.

### 5. Yaw-rate cap (cause 6): traj_server.cpp `cmdCallback`
- **Change:** the published yaw is rate-limited from the last published yaw at `traj_server/max_yaw_rate` = **0.8 rad/s**, and `yaw_dot` is clamped to ±0.8.
- **Old:** no cap. FUEL commanded up to 6.2 rad/s, against PX4's 1.05.
- **Continuity:** the limiter state persists across trajectory switches and the bridge, so there are no jumps.
- **Side effect:** large turns now take longer, e.g. 3 rad takes about 3.8 s. Heading lags FUEL's plan during big swings.
- **Not done:** there is no yaw-acceleration limit. The rate can step from 0 to 0.8.
- **Undo:** `traj_server/max_yaw_rate: 0` disables it.

### 6. Speed cap (cause 5, optional): traj_server.cpp `cmdCallback`
- **Change:** the XY velocity feed-forward is capped at max_vel × 1.1 = **0.66 m/s**.
  - max_vel comes from `/exploration_node/manager/max_vel` (0.6). It can be overridden with `traj_server/max_vel`; the factor is `traj_server/max_vel_factor`.
- **Old:** no cap. FUEL's own command was above 0.66 m/s 13.5 % of the time.
- **Only velocity is capped.** The position setpoint still follows the spline. Re-timing the spline would desynchronise the planner's replan seed.
- **Limit of the fix:** where the spline itself is faster, PX4's position term still pulls ahead. This is a partial fix.
- **Undo:** `traj_server/max_vel_factor: 0`.
- max_vel/max_acc (0.6/0.3) are set in `nidar_fuel_upstream.launch` as include args. They were not changed.

## Build
`catkin build --no-deps active_perception exploration_manager plan_manage` → `[build] Summary: All 3 packages succeeded!`
- The compiler warnings in the touched files are all pre-existing int/size_t loop comparisons: traj_server.cpp calcPathLength, bspline parse loops and test(); fast_exploration_fsm.cpp visualize and frontierCallback. None come from the new code.

## Offline check (no simulation)
- Files: `A_harness.cpp` here; output in `A_harness_output.txt`.
- **Method:**
  - The harness `#include`s the real traj_server.cpp and drives `bsplineCallback`, `replanCallback`, `finishHoldCallback` and `cmdCallback` at 100 Hz with simulated time (`ros::Time::setNow`).
  - It uses synthetic splines: a straight line and a 1 m arc, both at 0.6 m/s.
  - It needs a private rosmaster on port 11399 (PerceptionUtils reads params).
  - "OLD" emulates the previous settings (replan_time 0.1, no bridge, blend or caps, start_time = now).

| Case | OLD max Δv per tick / min speed | NEW |
|---|---|---|
| New trajectory 0.45 s after the replan | 0.60 / 0.00 (dip) | 0.000 / 0.600 |
| 0.65 s (inside bridge) | 0.60 / 0.00 | 0.000 / 0.600, no position step |
| 0.95 s (after braking starts) | 0.60 / 0.00 | 0.009 / 0.529, position step 0.001 m |
| Never (plan fails) | instant stop at cut x = 0.84 | smooth stop at x = 1.27 (0.43 m further: cut +0.06, bridge 0.18 along spline, brake 0.19) |
| NO_FRONTIER | instant stop | instant stop at the cut (x 0.90, cut moved by replan_time 0.2) |
| Yaw spline at 6 rad/s | 6.0 rad/s | 0.80 rad/s, continuous across the switch |
| 0.8 m/s spline | 0.80 | 0.66 |
| Arc, bridge window | n/a | ≤ 5 mm off the arc |

This checks only the server logic on synthetic inputs, not flight.

## Risks to watch in the batch
- **Wall clearance.** A failed or slow replan now commands up to about 0.43 m further than before (0.18 m along the checked spline, then about 0.19 m straight along the tangent). The guard (hard limit 0.40 m) stays the safety layer. A wall-strike regression is a fail.
- **Heading lag** from the 0.8 rad/s yaw cap. Watch survivor detection and coverage time.
- **Skip logic.** Fewer replans means map changes are picked up up to about 3 s later; collision replans are unaffected. Watch coverage and the "replan skipped" INFO lines (`[FSM] ... replan skipped`).
- **New topic** `/planning/finish_hold`. traj_server logs "planner reported NO_FRONTIER: no hand-over bridge."
- **Out of scope** (diagnosis A, "viewpoints beyond the stopping distance"): FUEL trajectories still end at rest at nearby viewpoints.
