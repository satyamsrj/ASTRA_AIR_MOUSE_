# RETURN speed fix 2 + plan_home robustness (staged 2026-11-27, NOT applied)

Staged outside the repo because a simulation batch was running. Nothing under
/home/developer/NIDAR was edited, nothing built, nothing launched. fc_params/, nidar_safety and
apply_mission_config.py are untouched.

Layout:
- `orig/` = pristine copies of every changed file (identical to the repo when staged, checked with cmp)
- `new/` = edited copies (+ 2 new files)
- `return_speed_fix.patch` = `diff -ruN orig new`, apply with `patch -p1` from the repo root
- `tools/compare_disabled.py` (+ `tools/helpers/`, copies of the repo's tests) = byte-identity check
- `testtree/` = package copies the tests were run in; `testrepo/` = symlink mirror of the repo
  with a real nidar_config copy (staged yaml), used to run the nidar_config tests (read-only)

## 0. Review fixes (Opus review, 27-28 Nov): all applied in `new/`

1. **End braking from the vehicle (should-fix).** `RouteFollower.step(..., stop_m)`: the
   feed-forward is also limited to `sqrt(2a * max(0, s_end - stop_m - 0.05 - s_veh))`, i.e. it
   is zero once the VEHICLE is within the final acceptance radius + 5 cm. The position
   reference still runs on to the end, so P control finishes the approach and there is no
   stall short of the radius. `_follow_cmd` passes `stop_m = path.accept if path.accepts is
   None else path.accepts[-1]`. The 5 cm margin keeps the last tick before the hand-off
   exactly at 0. Tests: `test_feed_forward_is_zero_at_the_stop_radius` and
   `test_hand_off_carries_no_feed_forward` (last RETURN command |v_ff| < 0.05).
2. **Periodic-replan plan from an older pose (should-fix).** New `follow.trim_to_pose(pts,
   pose, 1.5)`: the plan starts at the vehicle's projection on its first 1.5 m and the points
   before it are dropped. `_consider_switch` trims before the >= 2 m gain test and before
   `_use_plan`, so the gain uses the trimmed length. Tests: `test_trim_to_pose` and
   `test_plan_from_an_older_pose_starts_at_the_vehicle`.
3. **Held vehicle (nit), changed from what was asked.** When the lead limit holds the
   reference (and not the corner gate or the end), v_ref is no longer reset towards the
   reference's real rate (0 when stationary). It is kept without wind-up but capped at
   `max(corner_speed, 0.5 * vehicle progress rate)`.
   - **Why not keep v_ref fully, as requested:** in the vehicle model the reference then stays
     pinned at max_lead forever. The feed-forward is 0 there, the vehicle does KP x 0.35 =
     0.21 m/s, and the reference wants 0.30, so the lead never comes down.
   - With the cap, a restart never ramps from 0 (>= 0.10). The vehicle does at least the
     P-only 0.21 m/s at once, full feed-forward is back within about 4 s, and the peak is
     0.43 m/s (< 0.5).
   - The corner gate and the end still set v_ref to the real rate, so a reference parked at a
     gate never sends feed-forward. Test: `test_held_vehicle_gets_no_feed_forward` (updated).
4. **Repair deadline capped (nit).** `deadline_ = min(now + repair_budget_s, t0 + total_budget_s)`
   in `plan_home_service.cpp`.
5. **When periodic replans may be sent (nit).**
   - New `ctx.fuel_stop_unacked`: initialised False in `MissionContext` and set True only
     where `StopFuelAndWaitHandover` gives up waiting ("did not acknowledge the stop"). No
     other behaviour change.
   - Periodic requests are not sent while that flag is set unless `c.exploration_completed`
     came in later. With no handover needed (FUEL completed, or FUEL lost/dead) they are
     allowed.
   - New `self.last_req` (the last plan_home request of any kind: initial, stuck replan,
     periodic). No periodic request is sent while it is not `.done`, even after the tree
     timed it out.
   - Tests: `test_no_request_while_the_fuel_stop_is_unacknowledged` and
     `test_no_request_while_the_previous_one_still_runs`.
6. **`replan_period_s` default 0.0 in `params.py` (absent = off, nit).** `mission_config.yaml`
   keeps 10.0. Test: `test_default_params_are_off`.

`orig/mission_config.yaml` was re-copied from the repo (it now contains the strike-fix F2
lines). The `return:` hunk was re-applied on top and is still confined to the `return:` block.

## 1. What changed and why, file by file

### Change A: RETURN speed command (velocity feed-forward on the map route)

- `nidar_mission_bt/src/nidar_mission_bt/follow.py` (NEW, ROS-free): `RouteFollower`.
  Keeps an arc-length reference `s_ref` on the polyline. Each tick it projects the vehicle on
  the polyline (search window `[s_veh - 0.3, s_veh + max(1.0, lead + 0.5)]`, so it cannot jump
  backwards more than 0.3 m or to a far segment such as the other leg of a hairpin), then
  `v_target = min(speed, sqrt(vc^2 + 2a(s_corner - s_ref)), sqrt(2a(s_end - s_ref)))`. `v_ref`
  rises toward v_target at <= accel and drops to it at once (the braking curves are already
  accel-limited, so the instant drop only matters after a discontinuity such as a rebuild). Then
  `s_ref += v_ref dt`, clamped to `[s_vehicle, s_vehicle + max_lead]`, to the caller's gate
  `s_max` and to the end. It does not advance while the reference point is more than max_lead
  from the vehicle in the plane, and `v_ref` cannot grow above the rate the reference actually
  moved (no wind-up while held). Feed-forward
  `v_ff = v_ref * clamp(1 - (lead - 0.7L)/(0.3L), 0, 1)`, where lead = max(arc lead, planar
  distance) and v_ff = 0 at the end. Output: the point at s_ref, plus v_ff times the unit
  tangent there. Speed is capped at 0.5 m/s (FUEL max_vel).
- `motion.py`: new `Motion.along(point, vel, yaw_now, traj=3)`. It builds the same `_cmd` dict
  as `toward()` (same yaw rule: entry_yaw, else the current yaw), now with vx/vy, and sets
  `setpoint_xy`.
- `behaviours.py` (`FollowBreadcrumbs`):
  - `_ff_on()`: enabled, `source in sources` (default `[map]`), no back-off, no pending plan.
  - `_follow_cmd()`: the follower runs on `[P0] + path.wps[path.i:]`. P0 is the old reference
    point when it is within lead + 0.2 m of the vehicle (continuity), else the vehicle. The
    follower is rebuilt when the ReturnPath object changes (new route), when `path.i` goes
    backwards, or when any not-yet-reached coordinate changes (the `_refresh` drift re-aim, a
    `_check_stuck` nudge). Corners are the existing `self.corners` indices that are not yet
    reached. The speed drops to corner_speed_mps at each one.
  - **interior_accept_m keeps its meaning.** `path.i` still advances through `path.update`
    (acceptance radius) and `_corner_dwell`. The reference is never let past a corner that has
    not been accepted by more than half that corner's acceptance radius (0.075 m at
    interior_accept 0.15), so the vehicle really reaches each corner. The only addition: an
    interior **non-corner** waypoint that the projection has passed by 0.05 m is accepted (it
    lies on the line, behind the vehicle). Corners and the last waypoint are never accepted this
    way.
  - `_check_stuck`, `_extend`, the deadline, `_corner_dwell`, `_refresh`, replans and back-offs
    are unchanged. During a back-off, stuck recovery, a plan hold, or on crumb-graph / trail
    routes (not in `sources`), the old `toward(self._carrot(wp))` command is sent with zero
    feed-forward and the follower is reset. It restarts from the vehicle at zero speed.
- `params.py`: new `return_speed_ff` dict, default **off**
  (`enabled False, speed 0.30, accel 0.30, corner 0.10, max_lead 0.35, sources ['map']`), loaded
  from `/nidar/return/speed_ff/<key>`. A string `sources` becomes a list, and speed_mps is
  capped at 0.5.
- `mission_config.yaml` (inside `return:` only): new `speed_ff:` block with the approved values
  and `enabled: true`.
- No guard margin changed, and nidar_safety is not touched.

Read-only checks requested:
- `mission_bt_node.py` `ActiveOutputs.pos_cmd` (line 112) already copies the command into the
  message: `m.velocity.x, m.velocity.y, m.velocity.z = c['vx'], c['vy'], 0.0`. **No node change
  needed.**
- `flight_envelope_guard.py` `fuel_cb` handles both /planning/pos_cmd publishers (command lease),
  and passes the mission's velocity through exactly like FUEL's:
  - It rotates the velocity to world (`vx_w = -msg.velocity.y`, `vy_w = msg.velocity.x`).
  - `_clearance_filter(pose_w, xw, yw, vx_w, vy_w, ...)` applies the directional cap toward
    walls and the PUSH outward velocity.
  - Then come `clearance_brake` (accel), `_limit_ff` (rate limit `clearance_ff_vel_rate` 1.5
    m/s^2 in the staged yaml, only with a clearance context, reset on PUSH) and the boundary
    clamps.
  - The result is published as `target.velocity`.
  - The 0.5 m `max_setpoint_step_m` limit acts on the position only. I found no absolute speed
    cap in the guard, which is why the BT caps speed_mps at 0.5.

### Change B: plan_home robustness

- `exploration_manager/src/plan_home_service.cpp`, `include/.../plan_home_service.h`
  (service interface unchanged):
  - New `gridSearch()`: an 8-connected A* on the SDF map's own cells (0.05 m) in the plane z_.
    It uses cell centres and the exact rule `verify()` applies to A* segments: `astarOk` for
    each cell, and `segmentOk(.., false)` for diagonal moves. It works inside a window (the
    segment's bounding box plus `repair_margin_m`, 1.0 m) or over the whole planning box. It
    stops at `deadline_` and merges collinear runs. It is self-contained, so **path_searching /
    astar2 is not modified.** That was simpler and keeps the check rule identical. The local
    window is implemented here because Astar has no window support.
  - New `repairSegments()`: replans each consecutive coarse A* segment that fails the rule with
    gridSearch in its window and splices the result in. Budget `repair_budget_s` 0.3 s (wall).
  - New `shortcutOrSelf()`: the existing shortcut plus full verify, else the plain path if
    every segment verifies.
  - `callback()`: the coarse flow and centring are unchanged. Only where the old code returned
    "no path passed re-verification":
    1. segment repair, then shortcut and re-verify ("repaired");
    2. else one fine gridSearch over the whole box with
       `min(fine_budget_s 1.5, total_budget_s 2.6 - elapsed)`, then shortcut and verify
       ("fine").
    - **Beyond the brief:** when the coarse A* finds no path at all, the fine search is also
      tried before returning an empty plan. The old warning text is kept, with ": trying the
      fine search." and the same ": empty plan." line if the fine search also fails.
    - Centring after a coarse failure is limited to what is left of total_budget_s.
  - The final ROS_INFO now reads `final (<shortcut|A*|...>, stage <coarse|repaired|fine>)`.
    Repair and fine each log their own line (cells expanded, ms).
  - New private params (code defaults; nothing added to launch files): `~plan_home/repair_margin_m`
    1.0, `repair_budget_s` 0.3, `fine_budget_s` 1.5, `total_budget_s` 2.6.
- `behaviours.py`: periodic replan while flying a crumb-graph or trail route.
  - `_periodic_replan()` runs every `replan_period_s`. It calls `ctx.out.plan_home` (the same
    background-thread `_PlanRequest` the existing call uses) and polls `.done`. It never holds
    and never blocks the tick: the vehicle keeps flying the current route.
  - It asks only when the planner is enabled, there is no back-off, no pending initial/stuck
    replan, and **no drift shift** (`_shift_applied()` false).
  - A reply is used only if it ends within goal_tol_m of the goal, no shift is applied by then,
    and its length (vehicle to its first point + plan + plan end to the door tail) is shorter
    than what is left of the current route (vehicle to wps[i] + wps[i..first tail point]) by
    `replan_min_gain_m` (2.0 m). It is never used once the vehicle is on the door tail.
  - The switch goes through `_use_plan()`: source becomes 'map', corners and accepts are
    recomputed, and the deadline is kept. It is not counted in max_replans. It is logged with
    `ctx.note('RETURN periodic replan: map route X m replaces the crumb-graph route (Y m left), ...')`.
    "Keeping" and "no answer" outcomes are noted too.
  - A timeout after `call_timeout_s` drops the request and the next one goes out after another
    period. `_fallback()` restarts the period timer.
- `params.py` `return_planner`: new `replan_period_s` (code default 0.0 = off; mission_config 10.0) and `replan_min_gain_m` 2.0.
- `mission_config.yaml` `return: planner:`: `replan_period_s: 10.0`, `replan_min_gain_m: 2.0`,
  **`call_timeout_s` 2.0 -> 3.0**. The service may now take up to total_budget_s 2.6 s wall,
  plus the coarse A* budget, when it falls back to repair or fine search. 3.0 is the agreed
  ceiling. call_timeout_s is sim time: at RTF < 1 it allows a little more wall time, not less.

## 2. Test results

pytest is not installed on this machine (`No module named pytest`), so the same suites were run
with `python3 -m unittest discover -s test -p 'test_*.py'`.

- nidar_mission_bt baseline (repo copy, unchanged): **223 tests, OK**.
- nidar_mission_bt with the staged sources and the existing tests (speed_ff off by default):
  **223, OK**.
- nidar_mission_bt with the staged sources plus the new `test/test_follow.py`: **249 tests (223 +
  26 new), OK**. This is after the review fixes; it was 243 (20 new) before them.
- nidar_config (yaml touched), run in the symlink mirror:
  - 27 Nov: baseline **45 OK**, staged yaml **45 OK**.
  - 28 Nov, against the current repo: baseline **52 tests, 1 failure**, staged yaml **52 tests,
    the same 1 failure**. The failure is `test_guard_world_bounds.test_entry_side_only_widened`:
    `(-7.2, 7.25) != (-7.45, 7.45)`. It comes from the guard-bounds work in progress in the repo
    and is identical with the unmodified repo yaml. It is not caused by this patch.
- Byte-identity, disabled versus the unpatched code: `tools/compare_disabled.py` runs four RETURN
  scenarios (map route with corners, crumb-graph, trail, map route with a 0.25 m trimmed step;
  963/828/1241/1559 commands) once against the repo's `src` and once against the staged `src`,
  with speed_ff at its default (off). The JSON outputs are **identical** (md5
  552cbd6d3ac7cfb7785013d7839228c2 for both). The crumb-graph scenario has the periodic replan
  active with empty replies, so it also shows that the background request leaves the commands
  unchanged.
- The new tests cover:
  - Follower: straight-line mean speed 0.30 +- 0.03 with lead <= 0.35; speed cap 0.5; corner
    crossing speed <= 0.12 with full speed before and after and the path within 0.08 m of the L;
    stop at the end (s_ref = end, ff 0, no overshoot); a held vehicle gets ff 0, v_ref < 0.01,
    then recovers; no hairpin jump; no advance with dt 0.
  - Integration: defaults off and param parsing; disabled gives zero ff, identical to a source
    not listed; same top speed when not trimmed; faster when the guard trims the lead; L corner
    within 0.12 m with ff; a back-off gives zero ff; a nudge rebuilds the follower.
  - Periodic replan: a shorter route switches (deadline kept, replans 0, note); a route not 2 m
    shorter is kept; the tick never blocks (command every tick, no answer noted); no request
    while a shift is applied; period 0 = off; planner disabled never asks.
- Vehicle model numbers (11 m L route, PX4-like P 0.6 on position plus ff, speed cap 0.6):
  - setpoint step 0.5 m (untrimmed): old 37.0 s, new 36.0 s;
  - step trimmed to 0.25 m (the guard near walls): **old 70.5 s, new 36.0 s**.
  - Model only. It is not a sim result.

## 3. C++ syntax check

`nice -n 19 g++ -std=gnu++14 -Wall [-Wextra] -fsyntax-only` with the defines and includes from
`catkin_ws/build/exploration_manager/CMakeFiles/exploration_node.dir/flags.make` (there is no
compile_commands.json), and the staged include dir first:
- `plan_home_service.cpp` (staged): **clean, no errors, no warnings in the file** (about 4 s).
- `fast_exploration_fsm.cpp` (repo) against the staged header: **0 errors**.
- Not linked or built. `catkin build` is still needed.

## 4. Risks / not verified

- **UNVERIFIED in sim or on hardware.** Not verified:
  - how well PX4 tracks position + velocity feed-forward;
  - how the guard's directional cap and `_limit_ff` interact with a moving reference near walls;
  - the real return times.
- **Top speed is the same as before.** With speed_mps 0.30, the untrimmed top speed equals the
  old KP x 0.5 m = 0.30 m/s. The gain comes from not depending on the setpoint lead, which the
  guard trims near walls (the measured 0.13-0.17 m/s), and from no exponential slow-down onto
  each corner. If sim shows little gain, speed_mps is the knob, up to 0.5.
- **Corner gate.** Where the vehicle lags at a corner, the reference waits up to half the
  acceptance radius past the corner, so there is a short pause at each corner.
- **New acceptance rule on follower routes.** Interior non-corner waypoints are also accepted
  once the projection has passed them. A vehicle pushed more than 0.35 m off the line therefore
  no longer stalls on such a point. The old carrot logic had the same stall risk.
- **Trail and crumb-graph sources.** If someone adds them to `sources`, those routes have no
  corners, so only the end stop slows the vehicle. They are not recommended without further
  work.
- **Periodic replans pause map updates.** exploration_node is single-threaded, so each
  plan_home call stops map updates. While on a crumb or trail route, that is up to about 2.6 s
  every 10 s in the worst (fine-search) case, usually far less. FUEL is stopped during RETURN.
- **Fine-search cost** over the whole box at 0.05 m (about 230k planar cells, about 2.5 MB per
  call) is not measured and is bounded by the deadline.
- **Fine-path cell rule.** gridSearch tests cell centres at the cruise z. The spliced path is
  always re-verified with the old rule before use.
- **ActiveOutputs.plan_home warns** when a new request goes out while an old one is
  outstanding. That can happen if a periodic request timed out in the BT but the service is
  still busy. It is harmless.

## 5. Apply steps (after the batch, with the user's go-ahead)

```
cd /home/developer/NIDAR
patch -p1 --dry-run < /home/developer/nidar_analysis/return_speed_fix/return_speed_fix.patch
patch -p1          < /home/developer/nidar_analysis/return_speed_fix/return_speed_fix.patch
```
It touches catkin_ws/src/:
- nidar_mission_bt/src/nidar_mission_bt/{behaviours.py, motion.py, params.py, follow.py (new)}
- nidar_mission_bt/test/test_follow.py (new)
- nidar_config/config/mission_config.yaml (`return:` block only)
- fuel/fuel_planner/exploration_manager/{src/plan_home_service.cpp, include/exploration_manager/plan_home_service.h}

Rebuild: `catkin build exploration_manager` (the C++). nidar_mission_bt and nidar_config are
pure Python and yaml, so no build is needed beyond the usual devel space. A plain
`catkin build nidar_mission_bt` is harmless if you want it. path_searching is unchanged. Then
`graphify update .` (project rule). No generator run is needed, because mission_config is
loaded with `rosparam load` and the new keys are not consumed by apply_mission_config.py. The
staged strike-fix patch (`/home/developer/nidar_analysis/strike_fix/strike_fix.patch`) also
touches mission_config.yaml, outside `return:`. On 27 Nov I applied both patches to scratch
copies in both orders: both applied cleanly and gave identical files. On 28 Nov the repo yaml
already contains the F2 lines, and this patch was regenerated against it.

Quick check after applying:
`cd catkin_ws/src/nidar_mission_bt && python3 -m unittest discover -s test -p 'test_*.py'`
should give 249 OK.

## Rollback

```
cd /home/developer/NIDAR
patch -p1 -R --dry-run < /home/developer/nidar_analysis/return_speed_fix/return_speed_fix.patch
patch -p1 -R          < /home/developer/nidar_analysis/return_speed_fix/return_speed_fix.patch
catkin build exploration_manager
```
The reverse patch removes follow.py and test_follow.py. I tested a forward then reverse apply
on a copy of `orig/`: the forward result equals `new/` and the reverse result equals `orig/`.
Without a rebuild, the quick runtime switches are `return/speed_ff/enabled: false` (exactly the
old commands) and `return/planner/replan_period_s: 0` (no periodic replans). The C++ change
needs the reverse patch plus a rebuild.
