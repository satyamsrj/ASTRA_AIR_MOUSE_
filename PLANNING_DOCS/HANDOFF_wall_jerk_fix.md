# Hand-off: stop wall strikes and jerky motion, and prove it (22 Nov 2026)

**For:** the Claude Code session that works in the `ASTRA_AIR_MOUSE` repo (branch `feat/jetson-deployment`).
**From:** an analysis of the 22 Nov zip of that branch. The patch in Appendix A was written against those
files and applies cleanly to them. It has **not** been compiled, simulated or flown.

Your job: apply the changes below one step at a time, build, and run a simulation batch after each step.
Keep each change only if its numbers pass. Report back with run ids, CSV paths and numbers.

---

## 0. Rules that come before this document

1. Read `CLAUDE.md`, `context/README.md` and `context/working_rules.md` first. They override this
   document where they conflict.
   - No commits or pushes without the user's OK.
   - No `git checkout` or `git stash` on the dirty tree.
   - Nothing sent to the flight controller.
   - No changes to failsafe or radio parameters.
   - Jetson is read-only.
   - No builds or edits while a sim batch is running.
2. Before editing any file, copy it to `PLANNING_DOCS/patches/2026-11-22_wallfix/<step>/`, so every step
   can be rolled back on its own.
3. Never claim a result without the run id, the CSV path and the number.
4. Keep `TASK_STATUS.md` current after every step.
5. If `graphify-out/graph.json` exists, use graphify as `CLAUDE.md` says, and run `graphify update .`
   after code edits.

## 1. The problem in four lines

1. **The margins don't add up.**
   - The sim flies an Iris with a 0.384 m collision radius against a 0.40 m planner band, which leaves
     1.6 cm of margin against about 16 cm of tracking lag.
   - The escape zone (0.32 m) allows the props to touch by design.
   - The real drone's radius is 0.2435 m.
2. **FUEL publishes unchecked trajectories.**
   - The B-spline optimizer's obstacle and vel/acc terms are soft costs, and the feasibility step is
     commented out (`planner_manager.cpp`).
   - The only check, `safetyCallback`, runs after the drone is already flying the trajectory, which
     causes a contact plus a stop-and-go replan.
3. **The guard fights the planner.**
   - Its slow zone starts at 0.85 m while FUEL flies at 0.40 m, so in 1-2 m corridors it rewrites 36 % of
     commands.
   - Position, velocity and acceleration then disagree, PX4's P-loop amplifies the mismatch into surges,
     and tracking lag grows.
4. **Yaw is planned at 60 deg/s but flown at 46 deg/s (0.5 rad/s near walls).**
   - On big turns the drone flies sideways or backwards into the rear blind band of the 20-deg-pitched
     Mid-360.
   - That matches the 18 of 23 impacts where the wall was behind the drone.

The evidence for each line, with file and line numbers, is in the companion `README.md`, if the user
shared it.

## 2. Airframe size used everywhere

| Item | Value |
|---|---|
| Prop-tip circle diameter (real drone, 7 in props) | **0.487 m** (radius 0.2435 m) |
| Recommended limit for this mission | 0.50 m; absolute max 0.55 m (see Section 7) |
| Sim collision radius to model | **0.2435 m** (today: 0.384 m Iris) |

---

## 3. Steps, in order

Each step ends with a **10-run sim batch** on the active 8 m arena (`arena.active`, then
`apply_mission_config.py`). Compare it with the latest accepted batch on the metrics in Section 4.

### Step 1: Sim airframe = real airframe

**Why:** every sim result so far describes a vehicle 14 cm wider in radius than the real one, in the same
corridors.

**Do:**
- Find the vehicle model used by the sim launch (`nidar_sim/launch/nidar_sim.launch`; the model is likely
  `nidar_sim/models/iris_vlp16/` plus the PX4 Iris it includes).
- Change the rotor and arm collision geometry so the furthest collision point in XY is 0.2435 m from the
  centre.
- If practical, set real mass (3.0-3.5 kg; use 3.2) and matching inertia. Leave PX4 tuning untouched in
  this step.
- Update every hard-coded radius that refers to the sim airframe (grep `0.384`, `0.2697`, `0.27`) in
  comments and configs.

**Verify:**
- A script (extend `scripts/check_mount_geometry.py` or write a new one) parses the spawned SDF and prints
  the max XY collision extent. It must be 0.2435 ± 0.005 m.
- 1 hover run: the vehicle holds 1.5 m within ±0.05 m for 30 s. A mass change can need `MPC_THR_HOVER` in
  the sim params only.
- 10-run batch: this is the **new baseline**. All later steps compare against it, not against older
  batches.

### Step 2: FUEL trajectory validation and yaw budget (Appendix A patch)

**Do:**
- Apply the patch from the repo root:
  ```bash
  patch -p1 --dry-run < appendix_a.patch
  patch -p1 < appendix_a.patch
  ```
  Save Appendix A to a file first.
- Build: `catkin build plan_manage exploration_manager` (or the workspace's usual command).

**What it changes:**
- `FastPlannerManager::validateLocalTraj()` samples every new trajectory at 0.02 s before publishing. It
  rejects the trajectory if it enters the inflated band outside an active escape zone, or if it starts
  inside the band and moves toward the wall (3 cm tolerance).
- On rejection, `planExploreMotion()` restores the trajectory still being flown and returns FAIL. It also
  feeds the existing `target_fail_streak_`, so a target with no clear trajectory is released.
- It logs `[validate] trajectory over limits` with peak |v| and |a|. That is log-only unless
  `manager/validate_enforce_feasibility` is true.
- `exploration/yd` and `manager/max_yawdot` change from 60 to 45 deg/s.

**Verify:**
- The build is clean, with no new warnings in the changed files.
- **Unit test (add it):** a gtest or rostest on `validateLocalTraj` with a synthetic `SDFMap`: one wall
  plane, inflation 0.40, all three cases.
  - A straight trajectory 0.6 m from the wall passes.
  - A trajectory that crosses to 0.3 m from the wall is rejected.
  - A trajectory starting 0.35 m from the wall and moving away passes.
  - If building an `SDFMap` in a test is too heavy, extract the sampling loop into a free function that
    takes callbacks, and test that.
- **Planner replay** (`tools/lio_replay/replay_planner.sh` plus `score_planner.py` on the latest bag):
  - The plan count must not drop by more than 20 %.
  - Record the rejected-trajectory count and the reasons.
- **10-run batch:** see Section 4.
- Also count in `fuel.log`:
  - `planned trajectory rejected` per minute.
  - `Replan: collision detected` per minute. This should fall sharply versus Step 1.
  - Any hold over 10 s without a published trajectory, which is a stall.

### Step 3: Margins that add up

`r_safe = r_body + e_track + e_loc + voxel/2 = 0.2435 + 0.08 + 0.03 + 0.025 ≈ 0.38 m`

**Do:**
- Keep `obstacles_inflation` 0.40 and `planner.min_clearance` 0.40.
- Escape zone (`algorithm.xml` and its source in `mission_config.yaml`, if generated):
  - `astar/escape_min_clearance` 0.32 → **0.33**.
  - `astar/escape_max_clearance` 0.35 → **0.37**.
  - Both stay below 0.40.
- Guard (the guard section of `mission_config.yaml`, then regenerate `flight_envelope_guard.yaml`):
  - `hard_m` 0.40 → **0.31**.
  - `slow_m` 0.85 → **0.38**.
  - Keep the brake's stopping guarantee, the rear cap, the step limiter and the box.

**Why:**
- The guard should be silent while FUEL flies a validated trajectory, and act only when the real vehicle
  deviates.
- Earlier narrow-zone attempts (0.60-0.70) touched walls because they ran on unvalidated trajectories and
  the 0.384 m airframe. Step 1 and Step 2 change both.

**This is a safety-margin change.** Run it as its own batch. Revert it on the first wall strike, or if any
run's minimum scan clearance falls below 0.30 m.

**Verify:**
- Update `nidar_safety/test/test_clearance.py` and `test_flight_envelope_guard.py` for the new values, and
  run them all.
- 10-run batch. Guard-modified commands should fall from about 36 % to under 5 %.

### Step 4: Speed limits for the final flights

**Do:**
- `max_vel` 0.6 → **0.5**.
- `max_acc` 0.3 → **0.4**. A little more acceleration gives fewer long slow ramps and less min-time
  stop-go.
- Apply these in both the sim and `hardware.yaml`.

**Verify:** 10-run batch. Coverage must still finish within the mission time limit in
`mission_config.yaml`.

### Step 5: PX4 tracking (sim only; prepare the hardware values, do not send them)

**Do:**
- Confirm the sim uses `MPC_XY_P` 0.6 and `EKF2_EV_DELAY` 90 ms (17 Nov item D).
- Try `MPC_XY_P` 0.5 against 0.6 in one 10-run batch each.

**Verify:** median |setpoint - pose| under 0.05 m and j_rms down. Write the chosen values into the pending
FC list in `context/hardware.md` for the user to approve. **Do not load them on the FC.**

### Step 6 (needs the user's decision first): LiDAR pitch

The Mid-360 covers -7..+52 deg of elevation. At 20 deg nose-down, the lowest rear ray is +13 deg above
horizontal.

**Option (a):** reduce the pitch to about 8 deg. The rear then sees horizontal, and the floor is still
hit about 5 m ahead.
- It needs consistent changes in four places: the sim mount, the FAST-LIO extrinsic, FUEL
  `perception_utils/lidar_pitch`, and the guard z band and rear-cone settings.
- Run it as a separate sim batch, and include a FAST-LIO drift check.

**Option (b):** keep 20 deg and rely on Step 2's yaw fix plus the rear cap.

Ask the user before starting (a).

---

## 4. Metrics, computed for every run of every batch

Use the existing guard CSV, Gazebo groundtruth, ulog and `fuel.log`. The 17 Nov "history agent" metrics
should still be reproducible: find their script, or rebuild it from
`PLANNING_DOCS/jerky_motion_diagnosis_2026-11-17.md`.

| Metric | Source | Pass (final) |
|---|---|---|
| Wall strikes / contacts: lateral accel > 3 m/s² with a wall within 0.5 m; hard hits ≥ 12 m/s² | groundtruth + ulog | **0** |
| Min clearance, groundtruth airframe to arena mesh | groundtruth + arena model | ≥ 0.08 m (body to wall) |
| Min clearance in the guard scan, `clr_dmin` | guard CSV | ≥ 0.32 m |
| Time under 0.40 m (`clr_dmin`) | guard CSV | report it; should fall each step |
| Guard-modified commands | guard CSV `decision` | < 2 % (today about 36 %) |
| j_rms of flown motion | groundtruth | < 1.0 m/s³ (today about 1.40) |
| Speed dips per minute / full stops per minute | groundtruth | < 4 dips per minute (today 11-13) |
| Median and max \|setpoint − pose\| | guard CSV | median < 0.05 m |
| Trajectories rejected per minute, plus the reasons | fuel.log | report it; no stall over 10 s |
| `collision detected` replans per minute | fuel.log | report it; should be near 0 after Step 2 |
| Coverage, normal finishes, safety landings | mission log | coverage median ≥ baseline; 0 SAFETY aborts |

**Keep/revert rule for each step:**
- Revert the step if it has 0 strikes but coverage drops by more than 10 points, or if a stall appears.
- Revert immediately if it has any strike, or any run under the clearance pass. Then diagnose that run
  from groundtruth before trying anything else.

## 5. Final acceptance (after all kept steps)

1. **Sim confidence batch:** **60 consecutive runs** with every Section 4 pass met and 0 strikes. That
   supports a strike rate under 5 % with 95 % confidence (rule of three). 20 clean runs only supports
   under 14 %. Any strike resets the count after its cause is fixed.
2. **Fault cases:** re-run the 22-case fault-injection set, and include the M1 and P cases that failed
   before.
3. **Hardware ladder:** stages T3-T5 in `PLANNING_DOCS/first_flight_test_pipeline_2026-11-04.md`.
   - Do the self-return check on `/cloud_registered_body` first. There must be no returns under 0.35 m;
     with `hard_m` 0.31 this matters even more.
   - Fly tethered, with the safety pilot on the RC kill switch and position takeover.
   - Fly a single corridor section before the full arena.
   - Prepare everything on the FC side for the user to approve and load. Do not load it yourself.

## 6. Report back to the user in this format

For each step:
- What changed, with files, and where the rollback copy is.
- Build and unit-test results.
- Batch id, path to the batch CSV, and a table of every Section 4 metric against the baseline.
- The keep or revert decision and why.
- Open risks.

Then update `TASK_STATUS.md`. Do not commit unless the user says so.

## 7. Frame size (for the user's records)

**Mission limits** (`PLANNING_DOCS/Mission Brief - NIDAR AirMouse.md`, section 9):
- The launch area is 2 ft × 2 ft (0.61 m square). The whole drone must start inside it, so the prop circle
  must be **≤ 0.61 m**.
- Corridors are at least 1.0 m clear. The sim arena has doorways of about 0.95 m.

**Fit test:** in a 0.95 m doorway the planner needs:
- An inflation of at least r_safe (r_body + 0.135 m).
- A free centre-line of at least one map voxel (0.05 m), so inflation ≤ 0.45 m.

Together that gives r_body ≤ 0.315 m, so **D ≤ 0.63 m is the theoretical ceiling with zero spare**.

| Prop-circle D | Gap each side, 0.95 m door | Gap each side, 1.0 m corridor | Verdict |
|---|---|---|---|
| 0.45 m | 0.25 m | 0.275 m | most margin; smaller props, less payload |
| **0.487 m (current)** | 0.23 m | 0.257 m | **use this**: r_safe 0.38 fits under the 0.40 band |
| 0.50 m | 0.225 m | 0.25 m | recommended upper size |
| 0.55 m | 0.20 m | 0.225 m | absolute max; margins go thin, so expect more guard action |
| 0.61 m | 0.17 m | 0.195 m | launch-box limit; do not build this |

**Prop guards:** if you add them, the outside of the guard ring is the diameter that counts. Keep it
≤ 0.55 m. Guards turn a light touch into a bump instead of a prop strike, which helps the last line of
safety.

---

## Appendix A: patch (`fuel_validate_traj.patch`)

Save everything between the fences as `appendix_a.patch` in the repo root.

```diff
--- a/catkin_ws/src/fuel/fuel_planner/plan_manage/include/plan_manage/plan_container.hpp
+++ b/catkin_ws/src/fuel/fuel_planner/plan_manage/include/plan_manage/plan_container.hpp
@@ -125,6 +125,14 @@
 
   double clearance_;
   int dynamic_;
+
+  /* post-optimisation validation (validateLocalTraj) */
+  bool validate_traj_ = true;             // reject trajectories that enter the inflated band
+  double validate_dt_ = 0.02;             // sampling step [s]
+  double validate_band_tol_ = 0.03;       // allowed clearance loss while leaving the band [m]
+  bool validate_reject_unknown_ = false;  // also reject samples in UNKNOWN cells
+  bool validate_enforce_feasibility_ = false;  // reject if |v| or |a| exceed accept_vel/acc
+  double obstacles_inflation_ = 0.4;      // copy of sdf_map/obstacles_inflation
   /* processing time */
   double time_search_ = 0.0;
   double time_optimize_ = 0.0;
--- a/catkin_ws/src/fuel/fuel_planner/plan_manage/include/plan_manage/planner_manager.h
+++ b/catkin_ws/src/fuel/fuel_planner/plan_manage/include/plan_manage/planner_manager.h
@@ -44,6 +44,10 @@
   void setGlobalWaypoints(vector<Eigen::Vector3d>& waypoints);
 
   bool checkTrajCollision(double& distance);
+  // Checks the trajectory the last plan call wrote to local_data_ BEFORE it is published.
+  // false + reason when it enters the inflated band (outside an active escape zone), moves
+  // closer to a wall while starting inside the band, or (optionally) breaks vel/acc limits.
+  bool validateLocalTraj(std::string& reason);
   void calcNextYaw(const double& last_yaw, double& yaw);
 
   PlanParameters pp_;
--- a/catkin_ws/src/fuel/fuel_planner/plan_manage/src/planner_manager.cpp
+++ b/catkin_ws/src/fuel/fuel_planner/plan_manage/src/planner_manager.cpp
@@ -1,5 +1,7 @@
 // #include <fstream>
 #include <plan_manage/planner_manager.h>
+#include <cstdio>
+#include <string>
 #include <plan_env/sdf_map.h>
 #include <plan_env/raycast.h>
 
@@ -37,6 +39,13 @@
   nh.param("manager/control_points_distance", pp_.ctrl_pt_dist, -1.0);
   nh.param("manager/bspline_degree", pp_.bspline_degree_, 3);
   nh.param("manager/min_time", pp_.min_time_, false);
+  nh.param("manager/validate_traj", pp_.validate_traj_, true);
+  nh.param("manager/validate_dt", pp_.validate_dt_, 0.02);
+  nh.param("manager/validate_band_tol", pp_.validate_band_tol_, 0.03);
+  nh.param("manager/validate_reject_unknown", pp_.validate_reject_unknown_, false);
+  nh.param("manager/validate_enforce_feasibility", pp_.validate_enforce_feasibility_, false);
+  nh.param("sdf_map/obstacles_inflation", pp_.obstacles_inflation_, 0.4);
+  if (!(pp_.validate_dt_ > 0.0)) pp_.validate_dt_ = 0.02;
 
   bool use_geometric_path, use_kinodynamic_path, use_topo_path, use_optimization,
       use_active_perception;
@@ -123,6 +132,94 @@
   return true;
 }
 
+// 2026-11-22: planExploreTraj() and kinodynamicReplan() accept whatever the B-spline optimiser
+// returns. Its obstacle term (optimization/dist0) and its vel/acc terms are SOFT costs, and the
+// upstream feasibility / time-reallocation step is commented out, so a trajectory that cuts
+// into the 0.40 m inflated band was published, flown, and only then caught by safetyCallback()
+// -- a "collision detected" replan with the vehicle already moving toward the wall (stop-go
+// jerk plus a contact when the catch comes late). This checks the whole trajectory first; the
+// caller keeps flying the previous (already validated) trajectory and replans on rejection.
+bool FastPlannerManager::validateLocalTraj(std::string& reason) {
+  if (!pp_.validate_traj_) return true;
+
+  NonUniformBspline& traj = local_data_.position_traj_;
+  const double dur = traj.getTimeSum();
+  if (!(dur > 0.0)) {
+    reason = "zero-length trajectory";
+    return false;
+  }
+
+  char buf[200];
+  const double max_r = pp_.obstacles_inflation_ + 0.1;
+  const Eigen::Vector3d p0 = traj.evaluateDeBoorT(0.0);
+
+  // A vehicle that already stands inside the band (tracking error, drift) must still be able
+  // to plan its way out, so samples are accepted while the trajectory is still in the band it
+  // started in AND is not getting closer to the nearest wall. Once it has left the band, any
+  // re-entry is a rejection.
+  bool in_start_band = sdf_map_->getInflateOccupancy(p0) == 1 && !sdf_map_->isEscapePassable(p0);
+  double best_clear = in_start_band ? sdf_map_->getRawClearance(p0, max_r) : 0.0;
+
+  for (double t = 0.0; t <= dur + 1e-6; t += pp_.validate_dt_) {
+    const double tt = std::min(t, dur);
+    const Eigen::Vector3d p = traj.evaluateDeBoorT(tt);
+
+    const bool inflated =
+        sdf_map_->getInflateOccupancy(p) == 1 && !sdf_map_->isEscapePassable(p);
+    if (inflated) {
+      if (in_start_band) {
+        const double c = sdf_map_->getRawClearance(p, max_r);
+        if (c + pp_.validate_band_tol_ >= best_clear) {
+          best_clear = std::max(best_clear, c);
+          continue;
+        }
+        snprintf(buf, sizeof(buf),
+                 "moves toward a wall inside the band at t=%.2f/%.2f s (%.2f %.2f %.2f): "
+                 "clearance %.2f m < %.2f m",
+                 tt, dur, p(0), p(1), p(2), c, best_clear);
+        reason = buf;
+        return false;
+      }
+      snprintf(buf, sizeof(buf),
+               "enters the inflated band at t=%.2f/%.2f s (%.2f %.2f %.2f), raw clearance %.2f m",
+               tt, dur, p(0), p(1), p(2), sdf_map_->getRawClearance(p, max_r));
+      reason = buf;
+      return false;
+    }
+    in_start_band = false;
+
+    if (pp_.validate_reject_unknown_ && sdf_map_->getOccupancy(p) == SDFMap::UNKNOWN) {
+      snprintf(buf, sizeof(buf), "passes UNKNOWN space at t=%.2f/%.2f s (%.2f %.2f %.2f)", tt,
+               dur, p(0), p(1), p(2));
+      reason = buf;
+      return false;
+    }
+  }
+
+  // Dynamic limits. Reported always (so logs show how often the soft limits are broken),
+  // enforced only with manager/validate_enforce_feasibility.
+  NonUniformBspline vel = traj.getDerivative();
+  NonUniformBspline acc = vel.getDerivative();
+  double v_max = 0.0, a_max = 0.0;
+  for (double t = 0.0; t <= dur + 1e-6; t += pp_.validate_dt_) {
+    const double tt = std::min(t, dur);
+    v_max = std::max(v_max, Eigen::Vector3d(vel.evaluateDeBoorT(tt)).norm());
+    a_max = std::max(a_max, Eigen::Vector3d(acc.evaluateDeBoorT(tt)).norm());
+  }
+  if (v_max > pp_.accept_vel_ || a_max > pp_.accept_acc_) {
+    ROS_WARN_THROTTLE(1.0,
+        "[validate] trajectory over limits: |v| %.2f (accept %.2f), |a| %.2f (accept %.2f)%s",
+        v_max, pp_.accept_vel_, a_max, pp_.accept_acc_,
+        pp_.validate_enforce_feasibility_ ? " -> rejected" : "");
+    if (pp_.validate_enforce_feasibility_) {
+      snprintf(buf, sizeof(buf), "over dynamic limits: |v| %.2f, |a| %.2f", v_max, a_max);
+      reason = buf;
+      return false;
+    }
+  }
+  return true;
+}
+
 // !SECTION
 
 // SECTION kinodynamic replanning
--- a/catkin_ws/src/fuel/fuel_planner/exploration_manager/src/fast_exploration_manager.cpp
+++ b/catkin_ws/src/fuel/fuel_planner/exploration_manager/src/fast_exploration_manager.cpp
@@ -454,6 +454,11 @@
     return FAIL;
   }
 
+  // validateLocalTraj (below) may reject what the branches write into local_data_; the FSM
+  // then seeds its next replan from local_data_, which must still be the trajectory that
+  // traj_server is flying, not the rejected one.
+  const LocalTrajData flying_traj = planner_manager_->local_data_;
+
   const double radius_far = 5.0;
   const double radius_close = 1.5;
   const double len = Astar::pathLength(ed_->path_next_goal_);
@@ -512,6 +517,30 @@
                  ed_->target_fail_streak_, streak_s);
         frontier_finder_->requestRetireFrontierNear(next_pos);
         ed_->has_last_target_ = false;
+        ed_->target_fail_streak_ = 0;
+      }
+      return FAIL;
+    }
+  }
+
+  // 2026-11-22: never publish a trajectory that cuts into the inflated band (see
+  // FastPlannerManager::validateLocalTraj). A target that keeps producing such trajectories
+  // escalates through the same streak as an unreachable one and is released.
+  {
+    std::string why;
+    if (!planner_manager_->validateLocalTraj(why)) {
+      planner_manager_->local_data_ = flying_traj;
+      if (ed_->target_fail_streak_ == 0) ed_->target_fail_streak_start_ = ros::Time::now();
+      ++ed_->target_fail_streak_;
+      const double streak_s = (ros::Time::now() - ed_->target_fail_streak_start_).toSec();
+      ROS_WARN_THROTTLE(0.5, "[FSM] planned trajectory rejected (streak %d over %.1f s): %s",
+                        ed_->target_fail_streak_, streak_s, why.c_str());
+      if (ed_->target_fail_streak_ >= ep_->target_fail_limit_ &&
+          streak_s >= ep_->target_fail_min_seconds_) {
+        ROS_WARN("[FSM] no clear trajectory to target %d cycles over %.1f s; releasing it.",
+                 ed_->target_fail_streak_, streak_s);
+        frontier_finder_->requestRetireFrontierNear(next_pos);
+        ed_->has_last_target_ = false;
         ed_->target_fail_streak_ = 0;
       }
       return FAIL;
--- a/catkin_ws/src/fuel/fuel_planner/exploration_manager/launch/algorithm.xml
+++ b/catkin_ws/src/fuel/fuel_planner/exploration_manager/launch/algorithm.xml
@@ -168,7 +168,12 @@
     <param name="exploration/top_view_num" value="15" type="int"/>
     <param name="exploration/vm" value="$(eval 1.0 * arg('max_vel'))" type="double"/>
     <param name="exploration/am" value="$(eval 1.0 * arg('max_acc'))" type="double"/>
-    <param name="exploration/yd" value="$(eval 60 * 3.1415926 / 180.0)" type="double"/>
+    <!-- 2026-11-22: 60 -> 45 deg/s. traj_server flies yaw at most 0.8 rad/s (45.8 deg/s) and the
+         guard 0.5 rad/s near walls, but the yaw time lower bound (time_lb) and the tour costs were
+         computed at 60 deg/s, so on a large heading change the position trajectory ended while the
+         nose was still turning: the vehicle flew sideways/backwards into the LiDAR's rear blind
+         band (the 18/23 rear impacts). Plan with the rate that is actually flown. -->
+    <param name="exploration/yd" value="$(eval 45 * 3.1415926 / 180.0)" type="double"/>
     <param name="exploration/ydd" value="$(eval 90 * 3.1415926 / 180.0)" type="double"/>
     <param name="exploration/w_dir" value="1.5" type="double"/>
     <param name="exploration/tsp_dir" value="$(find lkh_tsp_solver)/resource" type="string"/>
@@ -212,7 +217,7 @@
     <!-- Yaw rate limit for the yaw B-spline. Was never set, so planner_manager defaulted it
          to -1 and generated yaw trajectories with NO rate limit: measured peak 111 deg/s
          against a 60 deg/s airframe limit. -->
-    <param name="manager/max_yawdot" value="$(eval 60 * 3.1415926 / 180.0)" type="double"/>;
+    <param name="manager/max_yawdot" value="$(eval 45 * 3.1415926 / 180.0)" type="double"/>;
     <param name="exploration/target_switch_margin" value="3.0" type="double"/>
     <param name="exploration/target_reached_dist" value="0.4" type="double"/>
     <param name="exploration/target_match_dist" value="3.5" type="double"/>
@@ -372,6 +377,19 @@
     <param name="manager/use_optimization" value="true" type="bool"/>
     <param name="manager/use_active_perception" value="true" type="bool"/>
     <param name="manager/min_time" value="true" type="bool"/>
+    <!-- 2026-11-22: validate every optimised trajectory BEFORE it is published
+         (FastPlannerManager::validateLocalTraj). Rejects any trajectory that enters the
+         obstacles_inflation band outside an active escape zone, or that moves closer to a wall
+         while starting inside the band. The previous trajectory keeps flying; the FSM replans.
+         Watch the "[FSM] planned trajectory rejected" count in fuel.log during the batch. -->
+    <param name="manager/validate_traj" value="true" type="bool"/>
+    <param name="manager/validate_dt" value="0.02" type="double"/>
+    <param name="manager/validate_band_tol" value="0.03" type="double"/>
+    <!-- true also rejects trajectories through UNKNOWN cells: safer, but expect more replans
+         near frontiers. Try it in a sim batch before the final test. -->
+    <param name="manager/validate_reject_unknown" value="false" type="bool"/>
+    <!-- false: only log "[validate] trajectory over limits"; true: reject (uses accept_vel/acc). -->
+    <param name="manager/validate_enforce_feasibility" value="false" type="bool"/>
 
   <!-- kinodynamic path searching -->
     <param name="search/max_tau" value="0.8" type="double"/>
```
