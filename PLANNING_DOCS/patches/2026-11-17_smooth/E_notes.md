# Fix E: planner round 2 (17 Nov 2026)

Status: built, plus offline checks. **Not flown.** The lead runs the 10-run batch.
Code tag: `2026-11-17 smooth E`. Round-1 (A) changes stay as they are.

## Rollback
- Everything: `cd /home/developer/NIDAR && git apply -R PLANNING_DOCS/patches/2026-11-17_smooth/E_planner2.patch` (the reverse-apply check passes), then rebuild.
- Or restore the files from `before_E_snapshot.tar.gz` (`tar xzf ... -C /home/developer/NIDAR`). It holds exploration_manager src, include and algorithm.xml, active_perception src and include, plan_manage traj_server.cpp, planner_manager.cpp and include, bspline_opt, and nidar_fuel_upstream.launch, all as they were after round A.
- Per change, with no rebuild (parameters only): see "Undo" under each change.
- Rebuild: `source scripts/setup_env.sh; cd catkin_ws; catkin build --no-deps active_perception exploration_manager plan_manage`.

## Measurements before the change (s1 batch, 10 runs, 59.5 min, 20261117_102238..115456)
Scripts and outputs are in `/home/developer/nidar_analysis/jerk_2026-11-17/history/E_measure/`: `e_measure.py`, `e_dips2.py`, `e_corr.py`, `e_wall.py`, `e_views.py`, and per-run results in `e_s1.jsonl`. The dip definition is the one in smooth_metrics.py (a 0.25 m/s fall below the running peak, then a 0.25 m/s rise).
- **Where the flown dips come from.** Ground truth shows 10.0 dips/min. A dip counts as FUEL-caused when a dip in FUEL's own command lies within 1 s of it.
  - FUEL-caused: 6.0/min.
  - Guard only: 1.0/min.
  - Neither, i.e. tracking: 2.6–3.2/min.
  - FUEL's own command dips 8.9/min.
- **Viewpoint switches are the main cause.** 7.0 of FUEL's 8.9 dips/min happen at a viewpoint switch.
  - The target is held until the vehicle is within 0.4 m of it (`target_reached_dist`). At the switch the old view is a median 0.39 m away (p25 0.30, p75 0.47), so the leg has slowed onto it.
  - The new view is a median 1.05 m away; 47 % are under 1.0 m. The turn at the view is a median 29°; 35 % are over 60°.
  - Only 1.9 dips/min happen while the view stays the same.
- **Viewpoint distance against stopping distance.** v²/2a = 0.6 m.
  - Distance at plan time: median 1.07 m. 19 % are under 0.6 m, 48 % under 1.0 m, 62 % under 1.5 m (the "close" branch). Branches: close 2790, mid 762, far 992.
  - 16 % of plans have to start braking at once (d < v0²/2a + 0.1).
- **Trajectories that end at rest.**
  - Only 0.7/min trajectories run to their natural end (v = 0 hold, 0.47 s/min).
  - Trajectories are short-lived: about 454 per run, one every 0.77 s. "Traj fully executed" triggers 32.5 replans/min.
  - The leg does not stop in mid-air. It slows onto a near view and is then re-targeted.
  - The offline harness also shows FUEL's MINTIME optimiser often ending a leg well short of its goal: the end cost, `ld_end` 0.5, is weak against the time cost. This was not changed.
- **Redundant-replan skip, 12.0/min.** 18 % of FUEL dips have a skip in the preceding 2 s, against 31 % of random instants. Skips are not a dip driver.
- **Yaw.** The command sits at the 0.8 rad/s cap 27 % of the time, and 6.75 of the 8.9 FUEL dips/min have |yaw_dot| ≥ 0.75 during the dip. The turns come with the view switch (the new view's yaw), so they are mostly the same events as above. Not changed.
- **Speed cap 0.66 against spline speed.**
  - The velocity is capped 19.5 % of the time. During those periods the position-derived spline speed is a median 0.70 m/s, p95 0.87, max 1.17.
  - The position therefore runs ahead of the velocity feed-forward by a mean of 0.066 m/s while capped. That is the position-term surge.
- **Wall clearance** (2D distance to occupied voxels at z 1.10–1.60 m, final map snapshot):
  - FUEL command: median 0.68 m, p05 0.50. 29 % under 0.6 m, 82 % under 0.85 m.
  - Vehicle (EKF): median 0.65 m.
  - The best clearance within 0.5 m of the command has a median of 0.96 m, so there is a median 0.22 m of centring slack.
  - In 33 % of the time even a perfectly centred vehicle would be under 0.85 m (corridors under 1.7 m wide).
  - Guard `clr_dmin` (raw LiDAR, 3D band): median 0.58 m, 90 % under 0.85 m.
  - Chosen viewpoints: median 0.60 m from the wall, 20 % under 0.50 m.
  - The 0.25 m viewpoint standoff (about 0.65 m) is honoured rarely: 1087 of 1174 viewpoint diag lines show the no-standoff fallback pass.

## Changes (old → new)

### 1. Pass-through at close views (cause: view switches)
- `exploration_manager/src/fast_exploration_manager.cpp`:
  - Parameters at :59-68.
  - `local_tour_ok` at :162, set after the local refine.
  - Hold release at :281-288.
  - Close branch at :479-541.
- `expl_data.h`: the `pass_through_*` params at :157-168 and the `pass_through_active_` / `pass_through_view_` state at :61-63.
- **Old:** a close leg (< 1.5 m) was `planExploreTraj(A* path to view)`, which ends on the view at zero end velocity in its initial polynomial.
- **New:** if `exploration/pass_through` is on and all of the conditions below hold, the leg is A*(pos → view) + A*(view → next local-tour view), shortened and truncated at `pass_through_max_len` (3.0 m). The plan crosses the view at speed. Conditions:
  - this call has a local tour;
  - no escape zone is in use and the start is not blocked;
  - the view and the next view are not in the inflated band;
  - the next view is at least `pass_through_min_sep` (0.5 m) beyond;
  - the turn at the view is at most `pass_through_max_turn_deg` (100°);
  - the second A* reaches its goal without escape;
  - the leg gains more than 0.3 m.
- A passed-through view releases the target hold within `pass_through_reached_dist` (0.7 m) instead of 0.4 m.
- Any failure falls back to the old leg. Yaw is still planned to the first view's yaw, over the longer leg.
- New log line: `[FUEL] smooth E pass-through: view X m, leg Y m, turn Z deg.` (throttled to 1 s).
- `algorithm.xml:218-228`: `pass_through` true, `max_len` 3.0, `min_sep` 0.5, `max_turn_deg` 100, `reached_dist` 0.7. The code default is false.
- **Undo:** `exploration/pass_through` false.
- **Offline check** (`E_opt_harness.cpp` / `E_opt_harness_output.txt`, the real optimiser with planExploreTraj's settings, free space, view 1.2 m ahead, next view 1.5 m on at 45°): the pass-through leg crosses the view at 0.77–0.81 m/s from start speeds of 0.0/0.2/0.5 m/s. The leg that ends on the view collapses in time in this harness, which is the MINTIME effect above, so it is not a fair speed comparison. Real effect: the batch.

### 2. Wall centring (safety-increasing only)
- `algorithm.xml:432-436`: `optimization/ld_dist` 10 → 20.
- `algorithm.xml:460-463`: `optimization/dist0` 0.5 → 0.6. The ESDF is built from the 0.40 m-inflated map, so repulsion now starts about 1.0 m from the wall surface instead of 0.9 m.
- A* and `obstacles_inflation` (0.40) are unchanged, so no door closes. The cost is soft and cannot block a path; the 11 Nov 414 s stall came from the A*-level inflation.
- **Offline check** (`E_opt_harness_output.txt`, analytic corridors with the 0.40 inflation; median of 7 runs):

  | Case | wall min/mean, old (0.5, 10) | wall min/mean, new (0.6, 20) |
  |---|---|---|
  | 1.6 m corridor | 0.470 / 0.676 m | 0.491 / 0.724 m |
  | 2.0 m corridor | 0.518 / 0.770 m | 0.538 / 0.836 m |
  | 1.2 m corridor | 0.600 (centred) | 0.600 (unchanged) |
  | 1.0 m door | min 0.471 | min 0.488, passes |
  | 0.9 m door | min 0.450 (geometric limit) | min 0.450, passes |
  | 1.6 m corner | 0.79 | 0.79 (unchanged) |

  The gain is modest (+0.02 m min, +0.05–0.07 m mean): starts and ends are fixed by the current state and the view, so the soft cost can only move the middle of a leg.
- `frontier_finder.cpp:37-38,835-846,909-911`, `frontier_finder.h:183-185`, `algorithm.xml:303-307`: a new middle viewpoint standoff tier, `frontier/viewpoint_standoff2` 0.15 (about 0.55 m from the wall). It is tried after the 0.25 tier and before the no-standoff fallback.
  - Old: passes {0.25, 0}. New: {0.25, 0.15, 0}.
  - The last pass is unchanged, so no frontier can be lost.
  - 72 % of the views under 0.75 m had a 0.75 m spot within 0.5 m.
  - Note: the DIAG line's "pass 2" is now the old fallback; it used to be "pass 1".
- **Undo:** `ld_dist` 10.0, `dist0` 0.5, `viewpoint_standoff2` 0.

### 3. Speed cap made position-consistent (cause: position-term surges)
- `plan_manage/src/traj_server.cpp`: globals at :99-112, cap block at :634-679, params at :881-888.
- `nidar_fuel_upstream.launch:91-96`: `traj_server/cap_position` true, `cap_max_lag` 0.3, `cap_catchup_tau` 0.5.
- **Old:** only the XY velocity feed-forward was capped at 0.66 m/s. The spline position kept its own speed.
- **New:** while capped, the withheld distance builds up as `cap_lag_`.
  - The sent XY position is spline − lag, and the sent velocity is its true derivative.
  - The positive along-track acceleration is removed while capped.
  - After the episode the lag is paid back at min(|lag|/0.5 s, the speed headroom to the cap), so the speed stays continuous and never exceeds the cap.
  - The lag is bounded at 0.3 m. Beyond that the spline position passes through, as in A.
  - The lag carries over trajectory switches. It lives only in the output, so FUEL's replan seed and the blend and bridge still work in spline space.
- **Offline check** (`E_ts_harness.cpp` / `E_ts_harness_output.txt`, the real traj_server, spline at 0.72 or 0.85 m/s with a 90° turn and a hand-over):
  - 0.72 m/s, typical of s1:
    - pos/vel mismatch per tick: 0.0006 m (A) → 0.0000 m (E).
    - position speed: 0.720 → 0.662 m/s.
    - PX4-style v_ff + 0.95·error: 0.744 → 0.661 m/s.
    - lag: max 0.094 m, back to 0 by the end.
    - max |dv| per tick: 0.0070 m/s, continuous.
  - 0.85 m/s: the lag reaches its 0.3 m bound. Position speed 0.850 → 0.792, v_ff + P·error 0.945 → 0.678 m/s.
- **Undo:** `traj_server/cap_position` false (the code default is false).

## Build
`catkin build --no-deps active_perception exploration_manager plan_manage` → all succeeded, no failures. Every compiler warning in the touched files is on pre-existing lines (sign-compare, format and the misleading-indentation of the sampleViewpoints loop, which was already there in build 025).

## Risks to watch in the batch
- **Wall clearance.**
  - A pass-through leg runs up to 3 m and past the view, along A* checked against the inflated map; the FSM collision check still applies.
  - The position-consistent cap makes the command lag the spline by up to 0.3 m. The lag is behind, along the path already flown, so it is not toward unflown space.
  - The guard is unchanged.
  - Watch the closest wall distance and wall contacts, which are a fail.
- **Narrow doors.** A* and the inflation are unchanged, so passability is unchanged. The stronger soft cost can bend legs in doors only within the free gap (harness: no loss).
  - A pass-through is skipped when the start is blocked or an escape zone is in use, so the escape path is not altered.
  - Watch the "No path" and "kinodynamic replan failed" counts, and any stall over 60 s.
- **Coverage time.**
  - Views are crossed at speed and released within 0.7 m. A view whose frontier is not yet covered may be re-picked, and that turns the vehicle back: watch target churn ("Next view" changes) and `plans_same_target`.
  - The middle standoff tier may pick a view with slightly lower visibility.
  - The higher `ld_dist` can lengthen legs slightly.
  - Compare the coverage time and final coverage against s1.
- **Speed.** The 0.66 cap now actually holds, so mean speed may drop slightly; it was surging to about 0.7–0.9 m/s before.
- **Not addressed.**
  - Yaw-limited turns: a 0.8 rad/s cap at view switches. With pass-through the yaw has the longer leg to turn.
  - Tracking dips, about 2.6–3.2/min.
  - The weak `ld_end` against the MINTIME time cost.
  - max_acc is unchanged (mission_config.yaml is not mine); no change is requested.
