# TASK_STATUS (updated 3 Dec 2026)

## 3 Dec: real-drone bringup for S4 (feat/jetson-deployment, commits 556b7107..47a11931, pushed)
- FC load set = generated nidar_fc_load.params (41 params, no failsafe/RC/battery/geofence/radio/lens/MPC_THR_HOVER).
  Loaded over TELEM3 after a 1018-param backup (Jetson ~/nidar_onboard/logs/fc_load_20261203/), reboot, 41/41 match.
  extras.txt on the SD card: range 44-50 Hz at the Jetson.
- airmouse_hw hardware-only profile from Air_Mouse.STL (PLANNING_DOCS/patches/2026-12-03_hw_s4/airmouse_hw/README.md):
  EKF2_EV_POS 0.0943/-0.0233/-0.0425; hw_bringup runs FAST-LIO/guard/FUEL/mission with it.
- Radio = RC receiver telemetry on RC IN (no MAV_0). Kill switch ch 8 on FC (team-owned).
- Bench network: home Wi-Fi (Jetson 192.168.1.9, laptop 192.168.1.7), allow_lidar_subnet_wifi true on the Jetson only.
  Travel router before the arena.
- Bringup fixes: MAVROS distance_sensor plugin (own plugin list), guard diag log path, FAST-LIO msg dependency,
  make_context PX4 paths, verify-fc waits for the full list, no SENS_TFLOW_CFG, g2_check param parser.
- Result: stack UP (run 20261203_173505, CAMERA=0), G2 PASS, readiness 13/14 (battery 55% < 60%).
- Next: charge battery -> S4. Rebuild the image from 47a11931 (container has hw_drivers.launch, plugin list,
  hw_bringup.sh, g2_check.sh copied in). Open: MTF-01P x/y, EKF2_IMU_POS (FC +0.051 m), camera, travel router.
  Jetson-side tests: test_vehicle_profiles needs the PX4 tree (not in the image).

## 28-29 Nov: batches 10-11, hardware-readiness fixes (committed locally, not pushed)
- Commits: 6eebc3a7 (hardware-readiness push: camera 25 deg, coverage tracker, BT unstick/sweep, plan_home)
  and f1783e06 (29 Nov fixset: survivor geotag, sweep goals, exploration revive, frontier retirement, return escape).
- Batch 10 (maze15_batch10_final_20261128): 0 contacts, survivor gates failing (basis for the 29 Nov fixset).
- Batch 11 (maze15_batch11_fixset_20261129, 5 runs 20261129_073310..085052): 0 contacts; survivors 24/30;
  geotag median 0.13-0.21 m; coverage 91.4-95.9 %. Runs 2 and 3 hit the 300 s return limit and landed
  1.82 m and 8.01 m off the pad. Root cause: unreachable return corners (analysis: SIMULATION_LOGS/batches/slow_return_rca).
- Batch 12 (maze15_batch12_return_20261129, commit f1a34d84, return fixes 1-3): pad 0.17-0.31 m in 5/5
  (batch 11: 3/5); returns 33-129 s, no timeout or descend-in-place; 0 contacts; min gap 0.046 m;
  survivors 25/30; geotag median 0.10-0.19 m; coverage 89.2-94.3 %. Run 5 was re-run after an interrupted session.
  Score: SIMULATION_LOGS/batches/maze15_batch12_return_20261129/BATCH12_SCORE.md.
  Return stall: FIXED in sim (batch 12).
- Batch 12 open items: run 4 coverage 89.2 % (plan: PLANNING_DOCS/COVERAGE_90_RESEARCH_PLAN_2026-11-29.md,
  phases 1-2 running); run 1 geotag 3.01 m outlier; run 5 3/6 survivors; hardware checks listed below.
- Archived 29 Nov: batch 12 copied to SIMULATION_LOGS/batches; runs 100849, 103020, 104411, 105941, 114537
  as .tar.gz in SIMULATION_LOGS/run_bundles/2026-11-29 (sources kept in logs/runs).
- F3 (guard scan closure) is OFF since 28 Nov (door-jamb contacts in batch 9); re-enable needs a doorway-aware
  redesign. Safety test now asserts yaml == mission_config and F3 False; 288 tests pass.
- Housekeeping 29 Nov: old PX4 1.14.3 tree removed from git (history keeps it); assets/cad/AirMouse.STL (50 MB) git-ignored;
  logs of batches 10-11 and run bundles copied to SIMULATION_LOGS (gitignored).
- Open items: planner corner placement; F3 redesign; sim z-origin offset (target height 0.46 is sim-only);
  hardware checks: verify_competition_specs, apply_hardware_config, Jetson CPU, kill switch channel 8 vs 5,
  COM_OBL_RC_ACT / COM_RC_OVERRIDE decision, drift detector calibration.

## 25 Nov: AirMouse sim vehicle (uncommitted)
- New profile `airmouse_mid360` from AirMouse.STL (VEHICLE=airmouse_mid360 ./scripts/test_takeoff.sh false),
  PX4 airframe 1046, guard cylinders r 0.097 (0.245 m from centre), Mid-360 pitch 14.2 deg, margins unchanged.
  SITL run 20261125_200516: armed, took off, explored 65 s, loc. error median 0.045 m. Spec verifier PASS.
- Open for the user: nose direction (STL -Z), min_inflation_margin 0.078, masses/motors/camera assumed.
  Notes + patch + rollback: PLANNING_DOCS/patches/2026-11-25_airmouse/.

## 22-23 Nov: wall contact, pad return, jerk (latest first)
- Committed 23 Nov: guard stop fix (P1), ground-truth contact monitor, pad return fix (P2),
  textured launch pad, GCS upgrade (next waypoint, map orientation, polish), docs and rollback patches.
- Evidence (ground truth, real 0.487 m prop circle): 0 wall contacts in 31 runs (x500S/R, x500J,
  demo 20261123_043130, x500K); pad within 0.5 m: 8/10 (J), 7/10 (K), demo 0.44 m; entry = exit verified.
- Jerk NOT solved: median j_rms ~1.38 (target <= 1.0). Tried and rolled back: FUEL command shaper
  (worse, ~1.51) and guard output limiter + push smoothing (x500K, median 1.38, no gain).
- Next (user approved 23 Nov): hand-off doc Step 3 (guard hard 0.31 / slow 0.38, escape 0.33/0.37),
  then Step 4 (max_vel 0.5, max_acc 0.4), then Step 5 (sim MPC_XY_P 0.5), each a 10-run batch,
  revert on any contact.
- Demo videos: nidar_analysis/final_demo_20261123/ (2D render), simulation_result_video/ (Gazebo, not in git).


Living status for the real-drone issue fixes. Doc for the team: https://claude.ai/artifact/LzhH2zUWrX9iMD67A5p987
Scratchpad (session files): /tmp/claude-1000/-home-developer-NIDAR/a61482bf-75ee-47fa-8365-8454e5b7c0d4/scratchpad

## Completed
- I1 height-following (laserMapping.cpp, built), I2 BT safety rules (55 unit tests pass), I3 FAST-LIO voxels 0.25 (nidar_mapping.launch). All uncommitted.
- Fixed-config batch in arina_v3_tough (gcsrun/arena3_fixed_20261029_runs.csv): 5 runs done, run 6 cut when the session ended (no summary).
  Runs 1-5: 0 flight terminations; coverage 66/54/46/89/41 %; missions 815/549/970/1533/873 s.
  Runs 1-2 ended in late FAST-LIO blow-ups caught by the BT (land in place). Run 5 LIO max error 0.22 m.
- I5 root cause found: 0.95-1.15 m doorways vs 0.40 m band on 0.1 m cells; planning box cut at +/-6.8 m.
- Downward (upside-down) LiDAR ray-cast estimate done (scratchpad/lidar_down/summary.txt, heights.txt).
- Planner CPU baseline (0.1 m map): 40 % mean / 79 % p90 of one core, 1.5 GB RSS (scratchpad/cb/baseline_cpu.txt).

## Decisions (user)
- Planner fix = C + B: map 0.05 m, band 0.35 m, A* 0.1 m, guard/explore to +/-7.25 m; generator margin floor 0.10 -> 0.08 m.
- Apply C+B only after the batch (batch is now over).
- Upside-down LiDAR: implement and trial. Takeoff on flow/TFmini to a switch height (user suggested 3 m), then FAST-LIO.
- Real arena height will be 8 m: extend sim arena walls if possible.
- Agents: cheaper models where the work allows.

## Files changed (this phase)
- C+B APPLIED 11:55 (cb_planner.patch): algorithm.xml, nidar_fuel_upstream.launch, mission_config.yaml,
  apply_mission_config.py; generator run (8 values: resolution 0.05, inflation 0.35, box to +/-7.05,
  guard to +/-7.25). 55 unit tests pass. Rollback: `patch -R -p1 < scratchpad/cb/cb_planner.patch` + generator.
- I4 fixed in scratchpad/gcsrun/bench_eval2.sh (safety/return reason outranks touchdown; .bak kept).
  Re-labelled batch: runs 1, 2, 4 = SAFETY localisation diverged; runs 3, 5 = RETURN "FUEL completed".

## 8 m wall ray-cast result (scratchpad/lidar_down/walls8/)
- Sideways (weakest horizontal, median/worst10%): upright now 556/302; upside-down level 223/139 (0.40x).
  Floor voxels: upright 20, upside-down 302. Over the pad upright beats upside-down at every height (3 m: 198 vs 131).
- => With 8 m walls the upside-down mount LOSES sideways; it only wins vertically. Mount change on hold: asked user.

## C+B test flight result (logs/runs/20261029_115410, 11:53-12:02)
- Planner: 0 "No path" failures (before: 931-21,102 per run), 18 plan fails. Coverage 47% at 447 s.
- At 471.5-472 s the drone centre came within 0.23 m of a wall at world (-5.46, 5.76), less than
  the 0.27 m airframe radius: roll 22 deg, fell 1.5 m -> 0.35 m in 1 s. BT floor rule then landed it.
  Not flight-terminated. FAST-LIO max error 0.23 m. Whole flight min clearance 0.22 m, 0.7 s under 0.27 m.
- Matches the rollout checklist's roll-back trigger (propeller strike with the thinner band). Asked user.
- Planner CPU sample: none (sampler waited 120 s then the process ended; to redo).

## Decision: upright mount kept (user, after 8 m wall ray-cast). Next: 8 m-wall copy of the tough arena.

## After the wall strike (user: 0.40 m band on the fine map)
- obstacles_inflation back to 0.40 (8 cells at 0.05 m), MIN_CLEARANCE_MARGIN back to 0.10; generator applied (1 value).
  Map 0.05 m, A* 0.1 m, box/guard +/-7.25 m, frontier counts x4, sim map 36x16x4 all KEPT.
- Second test flight started ~12:15: gcsrun/cb40_test_runs.csv, log cb40_test.log, CPU -> scratchpad/cb/cb40_cpu.txt.
- 8 m arena built, NOT active: nidar_sim/models/arina_v3_tough_8m (walls x4 above slab, z max 8.0),
  mission_config arenas.arina_v3_tough_8m; generator --check = 0 changes. Switch: arena.active + generator.

## Second test flight result (0.40 band, logs/runs/20261029_120516, 12:04-12:14): CRASH
- 0 "No path" failures again. Coverage 31%. Flight terminated (fd_roll at 574 s).
- Drone reached world x 7.01 (east strip opened by the wider planning area), centre 0.06 m from a wall,
  then climbed to 4.97 m truth; BT ceiling rule fired at TFmini 2.08 m but the climb continued; flipped.
- DIAGNOSED (cb/clr.py, streams): the wider planning area is NOT involved (target was the E room, x 6.08).
  A) 546.8 s: trajectory 47 commanded its end point (world 6.08,-1.45) at once, a 3.8 m setpoint jump;
     the drone dashed at ~2.5 m/s (max_vel 0.6), came 0.25 m from walls, dropped to 0.47 m, recovered.
  B) 558-561 s: hovering at that target, directly over survivor 3 (6.0,-1.5). TFmini read the survivor;
     I1's 2 s obstacle limit expired -> FAST-LIO re-anchored height to the survivor (-0.38 m) -> PX4 climbed.
     Repeated at 568.8 s. EKF2 height then diverged from FAST-LIO (EKF -0.57 m vs LIO 1.6 m vs truth 1.9 m),
     ceiling rule's land-in-place used that wrong height, climbed to 4.2 m, flipped at 574 s.
- Proposed fixes (awaiting user): re-anchor only after horizontal travel; PX4 height to raw TFmini on a
  height-band trigger; setpoint-jump limiter + find why traj 47 jumped.

## 8 m arena flight (user request)
- arena.active -> arina_v3_tough_8m, generator applied (world regenerated). Revert: active: arina_v3_tough + generator.
- One flight started ~12:40: gcsrun/walls8_test_runs.csv, log walls8_test.log. Fixes 1-3 NOT applied yet.

- RESULT (logs/runs/20261029_122230): CRASH fd_roll at 808 s, coverage 30%, airborne 768 s.
  FAST-LIO much stronger: n_eff median 559 (2 m walls: 237-263), eig_min median 38.5 / p10 17.5 (2 m: 12.5-15.1 / 3.2-3.5).
  LIO error median 0.08, max 0.66. 0 "No path", 0 re-anchors. Hovered ~25 s near (-6.4, 0), then
  at 804-805 s trajectory 269 jumped the setpoint 2.4 m -> dash, 0.30 m from a wall, fell to 0.38 m, rolled over.
  Same setpoint-jump pattern as flight 2 event A (Fix 3 targets it).

## Fixes 1-3 (user approved, 3 agents on different models, started ~12:45)
- Fix 1 (Sonnet): laserMapping.cpp re-anchor only after >= 0.5 m horizontal travel (hard cap 20 s). Needs catkin build fast_lio.
- Fix 2 (Haiku): BT publishes /localization/height_fault on above/below band; relay sets EKF2_RNG_CTRL 1 +
  EKF2_HGT_REF 2; start-up restores 3/0. Files: relay_odometry.py, behaviours.py, mission_bt_node.py, tests.
- Fix 3 (Fable): flight_envelope_guard.py setpoint step limiter (max_setpoint_step_m 0.5) + find why traj 47 jumped.
- ALL THREE WRITTEN (not built, not flown). Fix 2: 56 unit tests pass. Fix 3: 6 limiter unit tests pass.
- Fix 3 Part A finding, CONFIRMED from events.jsonl: with the 0.05 m map, time from trajectory publish to
  execution (PUB_TRAJ) is median 0.9-3.3 s, p90 3.9-5.2 s, up to 9.4 s; with the 0.1 m map it was <= 0.4 s.
  Plans per flight fell from ~700 to 47-268. Stale trajectories -> traj_server (traj_server.cpp:306-325)
  jumps to the spline end point. => the finer map (B) overloads single-threaded exploration_node.
  This also explains the low coverage. Decision needed on B before more flights.
- User chose "slim the fine map": sdf_map/ground_height -1.0 -> 0.3 (algorithm.xml), sim map_size_z 4 -> 2
  (nidar_fuel_upstream.launch); map_ros.cpp cloudPoseCallback now skips clouds while the sensor is outside the map.
  traj_server.cpp (Sonnet agent): late spline (>0.5 s) re-timed if its start is within 0.5 m of odom, else rejected;
  first tick never jumps to the end point. NOTE hardware.yaml fuel_map z is still 4 (fine with ground 0.3).
- BUILT 13:2x: fast_lio, plan_env, plan_manage, exploration_manager OK. Unit tests: BT 56 OK, guard 6 OK.
- Test flight with ALL fixes in the 8 m arena started: gcsrun/fixes_8m_runs.csv, CPU -> scratchpad/cb/fixes_cpu.txt.
- RESULT fixes flight (logs/runs/20261029_124253, 8 m arena): NO crash; FAST-LIO median 0.05 / max 0.19 m;
  0 re-anchors; 0 "No path"; 44 late trajectories re-timed, 0 jumps. Coverage 43%, ended by the floor rule
  after pressing a wall at (-5.67,-2.1) (centre 0.21-0.29 m from the wall, bobbing 0.36-1.47 m), landed upright.
  Planning cycle still ~6 s: PLAN_TRAJ/PUB_TRAJ median 5.6-5.8 s, only 46 plans. FUEL's own planning takes 0.02 s;
  the FSM timer just doesn't run for ~6 s. Slimming the map (4 -> 2 m) did not help.
- ROOT CAUSE (code read): sdf_map.cpp clearAndInflateLocalMap stamps a spherical kernel (~2,145 voxels at step 8)
  for every occupied voxel in the local box, incl. the whole virtual-ceiling layer -> ~30x the 0.1 m work.
- Fix in progress (Sonnet agent): exact Euclidean-distance-transform dilation, identical result, O(N).
- EDT inflation built (sdf_map.cpp; equivalence test 60/60 identical, scratchpad/inflate_test/t.cpp).
- RESULT EDT flight (logs/runs/20261029_130434, 8 m arena, 13:04-13:13): FIRST FULL MISSION.
  Coverage 93%, ended "RETURN required: coverage plateau", flew home, landed on the pad (-0.14, -9.78), 5 survivors.
  Planning: PLAN_TRAJ median 0.40 s (was 5.75), PUB_TRAJ median 0.00 (was 5.60); 550 plans (was 46).
  FAST-LIO median 0.08 / max 0.44 m. 8 "No path", 1 re-timed, 0 rejected, 0 re-anchors, no crash.
  Planner CPU 61% mean / 84% p90 of one core, 764 MB (baseline 0.1 m map: 40% / 79%, 1.5 GB).
  Still: min wall clearance 0.21 m, ~3 s under the 0.27 m airframe radius -> watch in the batch.
- 7-run batch in the 8 m arena STARTED 13:15 (user approved): gcsrun/batch8m_runs.csv, log batch8m.log.
- BATCH RESULT (gcsrun/batch8m_runs.csv, 13:15-14:33): 7/7 normal finishes ("coverage plateau" -> return ->
  landed on the pad within 0.3 m), 0 crashes, 0 safety landings. Coverage 87-95% (median 91%).
  Survivors reported 6,7,5,5,5,4,6 of 6 (7 = a duplicate). Missions 440-732 s. Plans 432-756/run, planning median 0.38-0.49 s.
  FAST-LIO median 0.08-0.12 m, max 0.25-0.45 m. "No path" 0-30.
  OPEN: every run passed closer to a wall than the 0.27 m airframe radius: min 0.15-0.18 m, 2.6-8.2 s per run
  under 0.27 m (truth vs mesh-slice outlines; no contact effects seen). Survivor de-duplication (one run counted 7).
- 14:50 CHAIN STARTED (user approved): gcsrun/chain_reg5_8m15.sh, log chain.log.
  5 runs arina_nidar -> gcsrun/reg_old5_runs.csv, then arena back to arina_v3_tough_8m, 15 runs -> s15_8m_runs.csv.
  mission_config backup before switching: scratchpad/mc.bak. Arena line 39 is edited by the chain script.
  If interrupted: check which CSV is incomplete; set arena.active (line 39) + run apply_mission_config.py.
- Old-arena regression DONE (reg_old5_runs.csv): 5/5 normal finishes, 0 crashes, coverage 86-95%, survivors 6,3,4,6,6.
- BT CPU review (Sonnet, read-only, scratchpad/bt_review/): tree's own work ~0.1-0.4% of ~6% node CPU; rest is
  rospy/clock floor + callbacks. Proposals (NOT applied, wait for batch end + user OK):
  1) tick_ms list sorted at 2 Hz and kept up to 100k -> bounded deque (~0.2-0.5%, growing);
  2) map_cb converts /map_2d every second for the return-leg wall push only -> make lazy (~0.4-1.5%);
  3) maybe drop the tf2 listener if frames allow (verify first); 4) root.tick_once() (~0.03%). Not: 10 Hz ticks.
- 15-run 8 m SESSION DONE 18:08 (s15_8m_runs.csv; per-run table: python3 scratchpad/cb/batch_clr.py s15_8m_runs.csv arena3/w14.npy):
  13/15 normal finishes (plateau -> return), 2 safety landings, 0 crashes/terminations.
  Run 1 tilt rule (pressed a wall, 92%, 7 survivors = duplicate), run 5 floor rule at 159 s (41%, ~1 m off path at a corner).
  Coverage of 13 normal runs 86-95% (median 88%); survivors 4-6 (+ run 1's 7).
  Min wall clearance (truth vs mesh slice): 0.15-0.28 m; 13/15 runs dipped under 0.27 m, 0-22 s per run (run 1 22 s, run 13 13.6 s, run 3 12.1 s).
  PX4 estimate vs truth: max 0.26-0.47 m, p95 0.19-0.40 m (run 1: max 1.35 m, around the wall press).
  NOTE: groundtruth.npz 'est' is in a rotated frame: est = (gt_y+9.5, -gt_x-9.5).
  Planning latency not in the bundle (summary has plan_fail/replan counts only); not measured for this session.
- Graphify: graph refreshed 29 Oct 17:12 (user). Local hooks added (.claude/settings.local.json + .claude/hooks/graphify_auto.sh,
  git-excluded): async Stop -> graphify update if code newer than graph and no sim running; >1 h idle / compact -> graphify-first reminder.
- (old) NEXT after it: 5-run old-arena regression (needs user go-ahead), Jetson CPU check; commit only if asked.
- Agents edit only; no builds/launches. After the 8 m flight: review diffs, build, unit tests, 1 test flight.

## Tests running
- None. Chain finished 18:08. A stale `bench_eval2.sh 1 2 cb_test_runs.csv` (PID 10517, from the 11:57 C+B test) is still alive;
  asked the user whether to stop it.

## Blockers / open questions
- 8 m walls change the upside-down case (the upright mount's sideways weakness came from 2 m walls) -> re-run ray-cast with 8 m walls before the mount change.
- 3 m takeoff conflicts: guard z 1.45-1.55 m, BT ceiling rule (TFmini > 1.8 m), pre-flight check wants EKF2_EV_CTRL 11.

## Committed + pushed 30 Oct (user request): aac2d8fe..b1ebabb6 on feat/jetson-deployment (7 commits).
Left uncommitted by user choice: catkin build-profile files, root arina.version3_tough.stl, this file.

## Jetson G1 re-run on b1ebabb6 (1 Nov; Jetson side by its own session, config merged)
- FAST-LIO 0.25 m replay of lio_inputs_20261022_200925_0: 9.98 Hz, 0 gaps; latency alone 23.7/31.4/42.6 ms,
  loaded (TRT detector cores 4-5 + core 3 at 100%) 14.5/19.9/37.5 ms; RAM 3.6 GB; 55.7 C.
- Trajectory vs truth (score_lio.py, scratchpad/g1v2/): laptop 0.08/0.13/0.21 m, Jetson alone 0.08/0.13/0.20,
  Jetson loaded 0.07/0.12/0.20 (med/p90/max), 0 jumps -> Jetson = laptop within 1 cm. STEP 3 PASS.
  (0.5 m grid on this bag at G1 was 0.06/0.11-0.12/0.14-0.17.)
- SSH key laptop container -> astra@192.168.55.1 works (user added). Use for reads/copies only; ask before changes.
- Open: step 4 planner replay (needs new 8 m bag), step 5 closed loop, step 6 30-min thermal; replay_lio.sh default
  voxels still 0.5 (asked user whether to change to 0.25).

## Next exact action (awaiting user)
1. User decision: apply BT CPU proposals 1-3?
2. Wall clearance / corner tracking analysis (runs 1, 5, 13, 3 + 7-run batch): commanded vs flown path at corners,
   and how much of the gap is the ~0.3 m estimate error.
3. Survivor de-duplication (7 counts). 4. Jetson CPU check (G1). 5. Team doc update. Commit only if asked.

## Mid-360S on the Jetson (2 Nov) - VERIFIED receiving
- LiDAR found passively on eno1: 192.168.1.187 (not .112), already targeting host .50.
- User ran: eno1 192.168.1.50/32 + route 192.168.1.187/32 (Wi-Fi stays 192.168.1.14/24), ufw allow in on eno1.
- Jetson ~/nidar_onboard/config/hardware.yaml: model mid360s, lidar_ip 192.168.1.187 (backup hardware.yaml.bak_20261102);
  generated MID360_config.json regenerated (Mid360s schema).
- Driver-only test (own master 11413): /livox/lidar 10.000 Hz, ~20k pts/scan (13k valid, 0.1-9.3 m),
  /livox/imu 199.97 Hz, |a| 0.994 g at rest; eno1 ~2290 pkt/s; driver stopped after. Logs ~/nidar_onboard/logs/livox_check_164829.
- Repo hardware.yaml still says mid360 / .112 (not changed in git).
- Live static FAST-LIO test (2 Nov, 3 agents, logs ~/nidar_onboard/logs/live_lio_test, scratchpad/live_lio): odom 10.00 Hz, 0 gaps,
  latency 31/55/88 ms; static drift 1.2 cm over 240 s, max excursion 1.6 cm, yaw +0.11 deg; n_eff ~524; restamp not needed
  (offset 0.1 ms). Load: eno1 2285 pkt/s 23.9 Mbit/s, 0 drops; Ethernet IRQ+NET_RX all on core 0 = 6-8% of it; driver 12-15%,
  livox_restamp.py 12-16%, FAST-LIO 24% of a core (unpinned). MAXN_SUPER, 51 C. Monitor: no flags, no leftovers.
  Notes: hardware uses nidar_sim_mid360.yaml (sim config); TFmini absent -> unpinned z warning every 4 s (expected on bench).

## 2 Nov: A + B items implemented (5 agents + Opus review), uncommitted
- FUEL: vis clouds only when subscribed, no per-call ofstream, traj_server trail 2 cm spacing + 20k cap,
  B11 sdf_map/inflate_esdf_rate_hz (default 0 = unchanged; reviewer: 4-5 Hz when enabled; not yet replay-tested).
- hardware.yaml: fuel_map.z 2.0, mid360s @ .187, time_sync auto (none mode saved ~1-2%: rospy IMU cost).
- nidar_hw_mid360.yaml = overlay (path_en/scan_bodyframe off) loaded after the sim yaml (verified merge).
- livox_restamp none/monitor mode + clock_ok; commander gate clock_ok; bringup gate 3x False; repin additions.
- Detector survives TRT drop (healthy flag; GCS bridge ignores unhealthy); coverage_reporter numpy 12x.
- BT: deque, lazy /map_2d (AnyMsg), /tf_static only, tick_once. g2_check.sh (read-only).
- Tests: hardware 24, config 10, BT 58, mission 7, perception 24 all OK; FUEL builds; e2e SITL 90%/6 survivors normal.
- Next: commit+push (ask), Jetson image rebuild + config-diff, Jetson replay B11 on/off.

## PX4 1.16.2 simulation migration (6-9 Nov) - uncommitted, user asked to finish all phases
- Plan: PLANNING_DOCS/px4_1162_simulation_migration_plan_2026-11-06.md. Benchmark and per-phase results: PLANNING_DOCS/px4_1162_migration_benchmark_2026-11-06.md.
- Tree simulation/PX4-Autopilot-v1.16.2 (untracked, full clone, built). Switch: PX4_SIM_VERSION in scripts/setup_env.sh, default still 1.14.3.
- Phases 1-3 passed; 4 not passed; 5 complete with misses (Ef_3 tilt 15.7 on survivor_2).
- Phase 6 attempt a stopped by the rule at 3 runs. Attempt b: 15 normal, 0 safety, 0 crash; misses: coverage min 85, time 809 s, pad 0.24/0.47 m, localisation 0.095 m.
- 1.14.3 reference on the same code: gcsrun/p6_114_ref_runs.csv. 2 of 15 before a machine restart (both pass all bars); resumed 9 Nov 08:12.
- Code changes, all in sim and stack, none on the FC:
  - Mission tree: disarm needs the rangefinder; low-range disarm; descent lead 0.6 m; pad settle; ceiling 1.95 m held 1.0 s.
  - Relay: height fault uses CutHeight; envelope x max 18.5.
  - mission_config: accept_radius 0.25, range_max_m 1.95.
  - 1.16.2 airframes: EVP_NOISE 0.10, EVP_GATE 10, ACC_B_NOISE 0.02, MPC_LAND_SPEED 0.4.
- Scratch: p4/ (cases, rescore.py), p6/ (evalp6.py, watch.sh, start*.sh), status/phase_status.txt.
- Next: finish the reference, compare, decide Phase 7 (default switch, docs). FC parameter suggestions need user approval.

- 9 Nov 09:33 UTC: 1.14.3 reference reached 10 of 15 runs: 7 normal / 3 safety (all "below the height band" floor trips: runs 4, 8, 10) / 0 crash. Its normal runs pass every bar (cov 91/87, pad 0.13/0.24, time max 700, loc 0.080). 1.16.2 attempt b: 15/0/0 but misses pad 0.24/0.47, loc 0.095, cov min 85, time max 809. Batch still running; Phase 7 awaits the user's decision.
- 9 Nov ~09:45 UTC: user asked to stop and commit. 1.14.3 reference stopped at 10 of 15 (run 11 aborted), simulation stopped, 10-min monitor cron cancelled. Pushed 4 commits to origin/feat/jetson-deployment (2d298689..82de13cb). 1.16.2 tree now rebuilt from simulation/px4_1162_overlay/setup.sh (tree gitignored). Phase 7 (default switch + docs) not done; awaits the user's decision on the pad/localisation misses.
- 9 Nov 10:20 UTC: **Phase 7 complete** (user said proceed). Default PX4_SIM_VERSION is now 1.16.2; 1.14.3 selectable. Check missions: 1.16.2 87% / 510 s / pad 0.10 m; 1.14.3 91% / 619 s / pad 0.22 m; both normal. 99 unit tests pass. Docs updated. Not committed yet. Crash/topple risk review (3 Sonnet agents) in scratchpad/risk/{mission_code,sim_evidence,fc_hardware}.md; fixes await the user.

## 2026-11-12 — wall strikes, fault-injection set, fixes (user approved all changes)
- Batch d (15, 0.40 inflation): 13 normal, 2 SAFETY = wall strikes (runs 3, 15); bars fail (cov min 37, pad, loc, time 759).
- Batch e (0.45 inflation, 4 runs, auto-stopped): wall strike again + 414 s frontier stall -> reverted to 0.40.
- Root cause (Opus): guard dropped velocity feed-forward (P-only lag ~0.5 m + overshoot); return leg has no clearance check; escape zone let FUEL hug walls. PLANNING_DOCS/wall_strike_fix_proposal_2026-11-12.md
- Applied 03:35: P1 velocity FF, P2 body-scan clearance guard, P4 escape zone; HW1 Jetson scan_bodyframe_pub_en true; import-path fix. Rollback: PLANNING_DOCS/wall_strike_fix_changelog_2026-11-12.md
- Fault-injection set (22 cases, pre-fix code): A/A2/B/E x3, S1/S2 x2, P2 PASS; M x2 FAIL (mission node killed -> drone keeps flying, 8-12 m drift, no stop) ; P x2 FAIL (POSCTL with no RC in sim drifts 8 m; partly test-design).
- Next: 2 check missions (batch f, running), mission-heartbeat watchdog (staged, Sonnet), re-run M/P, 10-mission batch.
- 12 Nov 06:10-07:49 FINAL batch i (all fixes: P1 FF, C2-C5 guard 0.40 m, P4, M1 watchdog, PT1/PT2 pilot): 10/10 normal, 0 SAFETY, 0 terminated. cov med 92 (min 75 run 2), surv med 5.5, time max 1205 (run 2; others 324-619), pad med 0.37 (max 6.33 run 2), loc med 0.101.
  - Contacts 32 in 1.48 h (median 1.5/run vs 4 baseline), 1 hard hit, 11 saturation events, no strike falls. Guard clr_dmin tracks truth (r 0.89), no blind spot.
  - Run 2: LIO drift 0.3 -> 1.6 m from t~700 s, FUEL no-path churn, guard held drone near SW wall ~470 s, return never left the room, landed 6.33 m off. Undetected localisation divergence = open risk for hardware.
  - Open: LIO-drift detection, residual light contacts, pad/loc bars, EDM+GCS pilot latch, hardware tests (pilot takeover, kill switch, body-scan self-return check, FC param approvals). Nothing committed.
- 12 Nov 09:36-11:05 batch k (round 2: guard braking/predictive/hold/memory + BT drift/dwell/landing): 10/10 normal, 0 SAFETY, 0 terminated. cov med 89.5 (min 85), surv med 5.5, time max 573 (pass), pad med 0.18 max 0.54 (run 6), loc 0.104.
  - Walls vs batch i: wall contacts (lateral accel > 3 m/s^2 near wall) 8 vs 32; motor saturation 2 vs 11; min wall 0.192 vs 0.162 m; closest-after-entering-0.40 median 0.34 vs 0.26 m; entries < 0.30 m 28. Hard (>= 12 m/s^2) count not re-measured.
  - Landing: all OFFBOARD descent; AlignOverPad never converged (all hit 20 s timeout at 0.09-0.32 m); run 6 descent drift 0.57 m from hover wobble +/-0.3 m and xy freeze at 0.25 m.
  - Loc: FAST-LIO itself ~0.18 m vs truth (lever-arm fit), EKF only ~0.01 m worse -> gap is FAST-LIO, not EKF (contradicts issue-3 hypothesis; EKF2_IMU_CTRL test lower value).
  - Drift: 1 soft false alarm (run 5, 1.5 m back-off, harmless). Run 1 cov 85 %: early plateau + 50 s no-path stall.
  - Next: hover wobble / align convergence, descent xy freeze, FAST-LIO accuracy, drift false-alarm margin.

## 2026-11-16 — Sponsorship pitch: raw simulation footage + pitch content
- Pitch content: `PLANNING_DOCS/pitch/sponsorship_pitch_content_2026-11-16.md` (numbers sourced; real-flight lines added from FC logs 71 / 104).
- Raw footage (outside repo): `/home/developer/nidar_pitch_video/run1/` — Gazebo `cam_overview.mp4`, `cam_follow.mp4`, `cam_top.mp4` (1920x1080 15 fps, mp4v, ~299 s each) + GCS `gcs.webm` (1920x1080 20 fps VP8, ~493 s); per-frame time CSVs + gcs_meta.json. User asked for raw only (no editing).
- Run used: `logs/runs/20261116_092529`, started from GCS START. Armed 39 s, OFFBOARD the whole mission, exploration complete 242 s, landed and disarmed by the mission at ~299 s (sim time). Coverage 82.3 %, loc median 0.086 m, not terminated.
- Recording tools (scratchpad, session-only): video/rig (Gazebo camera rig), video/gcs (playwright GCS recorder).

## 2026-11-17 — Jerky exploration motion: diagnosis + fixes A/B/D, batch s1 running
- Diagnosis: `PLANNING_DOCS/jerky_motion_diagnosis_2026-11-17.md` (4 Sonnet analysis agents; run 20261116_092529 + 76-run history).
- Applied (user approved "go ahead with the fixes"; phase C clearance-margin change NOT applied):
  - A FUEL: hand-over bridge instead of zero-velocity hold, replan_time 0.2 in traj_server, thresh_replan1 0.5→0.8, redundant-replan skip, yaw-rate cap 0.8 rad/s, speed cap 0.66. Built (3 pkgs OK).
  - B guard: brake smoothing/ramp/jerk limit (v_dead 0.15), accel-FF ramp, sector filter + hysteresis, continuous sent position, FF rate limits, new CSV cols. hard 0.40 / slow 0.85 unchanged. Tests clearance 65, guard 96 OK.
  - D sim only: airframe 1026 MPC_XY_P 0.6, EKF2_EV_DELAY 90. Real FC files untouched.
  - test_hw_safety_params BAT1_CAPACITY expectation 15000→10000 (follows 14 Nov battery change).
- Rollback: `PLANNING_DOCS/patches/2026-11-17_smooth/` (before_*_snapshot.tar.gz, *.patch, *_notes.md).
- Batch s1 (10 runs) started 10:21:56 via scratchpad/p6/startn_nostop.sh s1; Opus review + Opus monitor running.
- Batch s1 result (10:22-12:02, runs 20261117_102238..115456): 10/10 finished, 0 crash, 0 terminated; 9 normal RETURN + 1 SAFETY landing (run 6, 111428: FAST-LIO drift 1.50 m detected -> landed, loc max 1.59 m). Coverage median 89.7 % (85.1-94.5), survivors 5-6 (median 5), airborne 374-658 s, loc median 0.094 m.
  - Smoothness (same metric as history): flown j_rms median 1.45 (range 1.41-1.62) vs batch k 1.43 -> NO improvement in flown jerk; stop-go 4.4/min (k 4.0), dips 10.2/min (k 11.0), mean v 0.47.
  - Command layers did improve: FUEL zero-velocity time 8.5 -> 4.5 %, guard-sent jerk 1.84 -> 1.63, v p95 0.89 -> 0.81. Guard modifies 40 % of rows (k 36 %).
  - Wall (guard clr_dmin, LiDAR): min 0.167-0.282 m per run, time < 0.40 m 6.8-10.6 % (16 Nov run 14.9 %). Contact analysis not run.
  - Opus review + Opus monitor stopped by usage limit (resume after reset). Fixes verified active in logs (traj_server smooth-A banner, 71 replan skips/run, MPC_XY_P 0.6, EV_DELAY 90, new guard columns).
- Round 2 (user: "fix the remaining jerky motion"): E FUEL pass-through at close views, wall centring (ld_dist 10->20, dist0 0.5->0.6 also in mission_config.yaml, standoff2 0.15), position-consistent speed cap; F guard urgent-bypass only when straight course reaches hard_m (brake_urgent_path). Tests: clearance 71, guard 102, config/BT OK. Rollback E_*/F_* in patches/2026-11-17_smooth/. Batch s2 (10 runs) started 18:08.
- Batch s2 result (18:08-20:28, 11 attempts, runs 20261117_180852..202004): 7 normal RETURN, 1 SAFETY height-band drop (run 4, 184516, clr_dmin min 0.125 m -> likely wall contact), 1 suspended (185507, not counted), run 6 ended "touchdown confirmed" cov 75, run 10 cov 58 ("FUEL completed" early). Survivors 6/6 in 7 runs. Mission times 450-791 s (k max 573).
  - Smoothness: flown j_rms 1.46 (s1 1.45, k 1.43) -> still NO improvement; stop-go 5.0/min (worse), dips 10.6. FUEL cmd jerk 1.39 -> 1.13 and guard-sent 1.63 -> 1.55 improved, flown motion did not.
  - Wall: per-run min clr_dmin 0.125-0.255 m; time < 0.40 m 6.0-14.0 % -> no better, run 4 worse. Round 2 NOT an improvement; rollback of E (and possibly F) recommended, awaiting user.

## 2026-11-18 — Round 2 rolled back; rear blind spot fix started
- Opus review (rollback decision): KEEP A, B, D; ROLL BACK E, F. Applied: F then E reversed (git apply -R), dist0 0.5 restored in mission_config.yaml, config regenerated (0 drift), FUEL rebuilt (3 pkgs OK), tests clearance 65 / guard 96 OK.
- Key finding: rear LiDAR blind spot (Mid-360 pitched 20 deg nose-down -> rear lowest ray ~+13 deg; guard z band -0.30..+0.15 m sees no rear wall). 18/23 impacts (k/s1/s2) had the wall >130 deg behind; strike 20261117_184516 guard read 0.72-0.79 m vs true 0.20 m.
- Sonnet agent implementing: world-frame rear wall memory + backward-speed cap in blind sectors (rollback in PLANNING_DOCS/patches/2026-11-18_rear/).
- Rear blind-spot fix applied (guard only): rear band top 0.15->0.30 m for >=110 deg off nose, world-frame RearMemory (20 s, 5 cm, 2 m), backward cap 0.25 m/s into blind sectors. Tests clearance 75, guard 103 OK. Rollback PLANNING_DOCS/patches/2026-11-18_rear/. Model replay of 184516: corner seen 0.64->0.40 m (guard had read 0.72-0.79). Batch s3 (10 runs) started.
- Batch s3 STOPPED after 2 runs (user): 20261118_151426 cov 74 %, 20261118_152703 cov 46 %, both "FUEL completed" early -> rear fix suspected. Sonnet agent investigating which rear layer (cap / memory / band) causes it.
- GCS wall-clearance panel APPLIED (guard topic /nidar/guard/clearance 5 Hz JSON, bridge+backend, WallClearancePanel on Simulation + Hardware pages; frontend built). Patches/rollback: scratchpad/gcs_wall/patches (copy to PLANNING_DOCS before session ends). Not yet verified live.
- Checklist artifact v3 published (6S2P, kill ch 8 vs 5 note, rear guard check 4.10, sim gate 18 Nov).
- s3 low coverage cause: FUEL sdf_map freezes mid-flight (not the rear fix); freezes s3 3/4, s2 2/11, s1 0/10, north rooms during FAST-LIO degeneracy.
- Jetson Wi-Fi link (10.155.90.25 / PC 10.155.90.32): Jetson-side config edited (jetson_ip, gcs_ip, gcs_url). FC SER_TEL3_BAUD 57600->921600 (user OK); TELEM3 verified two-way. Bringup stops on FC param check (20 real diffs listed; failsafe/RC group awaiting user decision).
- FC port plan (user): TELEM1 flow, TELEM2 ESC telemetry, TELEM3 Jetson, GPS2 radio. FC set MAV_0_CONFIG 202, SER_GPS2_BAUD 57600 (user OK). Repo: radio_port GPS2, esc_telemetry_port TELEM2 (DSHOT_TEL_CFG 102), generator learns GPS2; nidar_hw.params regenerated; config tests OK. Jetson copy of the new port lines + FC post-reboot check still pending.

## 2026-11-20 — Autonomy fixes (map freeze, guard mechanism, BT limit); batches s4-s6
- Plan: PLANNING_DOCS/autonomy_fix_plan_2026-11-20.md. Patches/rollback: PLANNING_DOCS/patches/2026-11-20_autonomy/.
- WS-1 FUEL: /sdf_map/health (1 Hz JSON), sync fallback (gap <= 0.10 s), freeze guard (no frontier retire / no finish while map frozen), fallback stamp dedup. Root cause of freeze NOT found. Built OK.
- WS-5 BT: return 'FUEL map frozen' when update_age_s >= 45 s in EXPLORATION (map_frozen_return_s). Tests 166 OK.
- WS-2 guard: wall-normal sectors (line fit), C1 wall-normal-only cap, normal-only PUSH/CLAMP, MAJOR-5 position protection. fit_margin 0.12 + new brake law tried in s4 -> jerk 1.75 (worse; brake on far from walls) -> reverted to round-B brake, fit_margin_m 0. Tests clearance 102, guard 120 OK.
- s4 (5 runs, margin 0.12): cov median 86, j_rms 1.75, 0 SAFETY.
- s5+s6 (8 runs, shipped config): cov median 89 (85-95), j_rms median 1.40 (s1 1.45), stop 4.7 %, 0 in-flight SAFETY, 0 map-freeze early finish. s6 run 4 (20261120_153024) flagged "SAFETY: localisation lost" AFTER landing (LiDAR empty near floor) -> false alarm; BT check should ignore LAND/after touchdown (TODO).
- Analysis: /home/developer/nidar_analysis/guard_s4/where.py (stops/jerk by wall distance).
- Open: false localisation-lost on landing; Drive upload (rclone auth/quota; needs own client ID); F450 sim profile (awaiting specs); commit done 20 Nov.

## 2026-11-20 — AUDIT of all sim results (corrections)
- Independent audit of 62 run bundles (i, k, s1-s6, pitch): /home/developer/nidar_analysis/audit_2026-11-20/report.md + runs.csv. Medians confirmed (s1 cov 89.6 / j 1.450; s4 86.0 / 1.751; s5+s6 89.05 / 1.396 / stop 4.7 %).
- CORRECTIONS to earlier entries:
  - "0 map freezes since the WS-1 fix" is WRONG: freezes in 075644 (400 s, ended FUEL completed 62.9 %), 144932 (165 s, recovered), 153024 (267 s to landing, FUEL completed), 181012 (125 s). /sdf_map/health reported ok (scans integrated) during all of them -> the 45 s BT return never fired. The freeze is downstream of integration (map content stops changing); detection must use voxel change / coverage growth while moving.
  - s2 184516 was a CRASH (wall contact 0.20 m while guard LiDAR read 0.72-0.89 m, fell, tipped over), not a height-band SAFETY landing.
  - s6 153024 SAFETY 'localisation lost' was IN FLIGHT (1.5 m up, entrance), not post-landing; landed 2.32 m from the pad.
  - Pitch 181012 landed 12.15 m from the pad inside the arena (drift trip -> RETURN timeout 11/71).
  - s1 111428 landed 9.16 m from the pad; s1 also had a 60 s freeze (111428). s4 081028 had a hard drift trip; s4 075644/081028 landed 0.69/0.91 m off the pad (BT believed 0.06/0.07 m).
- Other findings: prop-disc overlap with walls in 58/60 runs (sim rotors give no contact force; real props would strike); guard LiDAR distance does not track true contacts; batch CSV end_reason is not a reliable outcome; align-over-pad never converges (every run lands on DESCEND timeout).

## 21 Nov 2026 — F450 baseline batch f450c, jerk + freeze root causes, fixes applied (uncommitted)
- Logs zip: /home/developer/NIDAR/nidar_trial_logs_20261121.zip (10 GB, unzip -t OK; NIDAR/logs + ~/.ros/log + old scratchpad bags/logs/csv). Originals kept.
- Baseline f450c (8460fa15 + F450 profile, 10 runs 16:54-18:57, audit /home/developer/nidar_analysis/batch_f450_10_20261121/audit.jsonl + truewall.json):
  cov median 89.5 / mean 82.8 (min 31.4 run 173710); on pad 7/10, pad median 0.31 m, worst 3.49 m (182553, entrance); map freeze in 4/10 (165501, 171125, 173710, 181331);
  j_rms median 1.36 (1.04-1.48); 1 in-flight SAFETY (181331 drift 0.85 m + flow lost, landed 0.28 m); true centre-to-wall min 0.179 m (181331), median 0.287 (< 0.345 prop reach in all 10); box contact in 3/10.
- Commit-outcome history: /home/developer/nidar_analysis/history_2026-11-21/commit_outcomes.md (j_rms 0.87-0.96 to 11 Nov, 1.10 batch i, 1.43 batch k, ~1.4 since).
- Jerk root cause: guard brake (clearance.brake_accel_smooth) singular at hard_m (5 mm eps) and urgent path bypasses smoothing into PX4 accel FF; brake = 72-94 % of FF jerk energy. Fix: clearance_brake_t_min_s 0.1 (floor stop distance at v_n*t_min). Partial: est. j_rms -0.07..-0.15.
- Freeze root cause: FAST-LIO /cloud_registered uses raw state z while odometry z is rangefinder-pinned; ZPIN pull-back gated at |dz| < 1 m, so after a vertical runaway the cloud sinks 13-37 m below FUEL's map slab -> 0 voxel changes while scans integrate. 12/12 freeze runs since 29 Oct coincide with |dz| > 0.8 m. Fix: publish/cloud_z_align (cloud shifted to pinned z), FUEL content-frozen health (30 s / 3 m), BT 45 s return on content_age_s. Estimator runaway itself not fixed (zpin_reanchor_s staged, default off).
- Patches, notes, rollback: PLANNING_DOCS/patches/2026-11-21_jerk_freeze/ (before_snapshot.tar.gz, before_dirty.diff; `git apply -R` each patch). Built fast_lio plan_env exploration_manager plan_manage; tests 444 OK.
- Next: verification batch f450fix (10 runs), compare vs f450c, then commit + push if better.

## 22 Nov 2026 — x500 fix C + dropout patches batch, follow-ups F1-F3 (uncommitted)
- Applied (13:11): fix C (zrow FAST-LIO measurement + re-anchor), dropout patches 01 (FAST-LIO non-finite state guard), 02 (line-buffered log), 03 (BT rangefinder-fail 0.25 s wall-time confirm). Rollback: PLANNING_DOCS/patches/2026-11-22_fixC_dropouts/.
- Batch x500C (10 runs 14:35-16:18, /home/developer/nidar_analysis/batch_x500_fixC_20261122/monitor_summary.md): on pad 6/10; arina_nidar 2/3, nidar_arena 3/4 (run 6 152801 entrance 2.79 m), **arina_v3_tough 0/3** (145711, 152431, 160843: FAST-LIO divergence loc_max 10.9/16.1/50.2 m, 'below the height band', 2 hard contacts). NON-FINITE 0/10.
- Follow-ups applied 16:19 (rollback PLANNING_DOCS/patches/2026-11-22_followups/): F1 guard clearance scan-stale needs 0.25 s wall time (clearance_stale_wall_s); F2 BT non-finite odometry = localisation lost at once; F3 FAST-LIO drops non-finite IMU samples. Build OK, tests all OK (guard 122, clearance 109, BT 188). Not flown.
- Next: root-cause arina_v3_tough divergence (read-only), then a regression batch with F1-F3 on user's go-ahead. Open: restore target arina_v3_tough vs _8m.
- Competition spec check (user rule 22 Nov): context/competition_rules.md + competition_specs.yaml + nidar_config/scripts/verify_competition_specs.py. arina_nidar valid; nidar_arena FAIL (0.88 m pinch near (-2.0,-1.2)); arina_v3_tough INVALID (walls 2.0 m); arina_v3_tough_8m FAIL corridor; real-drone prop guards undeclared.
- 22 Nov 18:50: x500F batch (arina_nidar x5, nidar_arena x5): 10/10 landed, 6/10 PAD-OK (<0.5 m GT), rest 0.50-0.83 m,
  0 contacts/freezes/NONFINITE. Committed + pushed fe140426 (feat/jetson-deployment). Next: FIX_PLAN_2026-11-22.md P1 (wall contact).
- 22 Nov 20:3x: P1 guard stop fix + GT contact monitor (motor cut, sim only) + P2 pad align/return fix applied (uncommitted, rollbacks in
  PLANNING_DOCS/patches/2026-11-22_guard_stopfix and _p2_align_return); 486 unit tests OK. Next: batch_x500S (10 runs) to verify in sim.
