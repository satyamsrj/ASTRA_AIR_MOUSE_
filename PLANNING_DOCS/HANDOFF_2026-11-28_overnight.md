# Handoff — 28 Nov 2026, 20:48 UTC (overnight hardware-readiness push)

Read first: this file, `/home/developer/nidar_analysis/BENCHMARK_hw_ready.md` (pass/fail sheet), memory `overnight-decisions-nov28.md`.
Branch `feat/jetson-deployment`, everything UNCOMMITTED. Rules: context/working_rules.md (no FC changes, no repo edits/builds while a batch runs, kill by PID/PGID, no `pkill -f`, judge runs by ground-truth landing).

## Goal (user, 28 Nov evening)
Fix the open sim errors overnight with minimal sim time and make the sim ready for hardware tests by the morning of 29 Nov, judged by the benchmark. At the end: update the artifact https://claude.ai/artifact/VoguZApYXB49Yzs7Ujqhss (read it first with Artifact action=read, then update in place) into a level-wise hardware setup/verification guide (bench/config -> sensors+EKF on ground -> tethered hover -> guard push near wall -> short corridor -> full mission), with pass criteria from sim results + rollback per level.

## User approvals (28 Nov ~20:35, already given — do not re-ask)
- Guard push/brake also close on LiDAR scanned distance (F3).
- Yaw-rate cap ~30 deg/s near walls -> ALREADY in guard (`clearance_yaw_rate_max 0.5` rad/s when `clr_near_wall`); no change needed, just confirm it is active.
- EKF2 optical-flow tuning in SITL only (FC untouched; FC values only as recommendation). Plan: offline study; put in a batch only if strikes persist after F3.
- Re-fit survivor detector `target_height_m` (0.35) from batch-8 detection logs (also used on hardware).
- Camera tilt 25 deg down (real A8 mini mount allows it) -> sim + detector geometry.
- Missions may fly up to 25 min total -> camera sweep phase before RETURN within 1500 s.
- After final check batch passes: commit locally on feat/jetson-deployment, NO push.
NOT approved: letting the eff_* fence yield / reducing the inset.

## Applied today (all tests passing at apply time; rollbacks in PLANNING_DOCS/patches/)
- 2026-11-27_strike_fix: F1 boundary clamp yields to guard push/brake; F2 arena-derived guard bounds.
- 2026-11-28_bounds_inset: maze15 guard bounds inset 0.25 m -> fence x +-7.00, y_max 7.00 (`guard.inner_bounds_inset_m`).
- 2026-11-28_return_speed: RETURN speed feed-forward (RouteFollower, 0.30 m/s) + plan_home segment repair/fine search + periodic replan on crumb routes. exploration_manager rebuilt.
- 2026-11-28_survivor_fix: seated survivor mesh (catkin_ws/src/nidar_sim/models/survivor_seated/, copied .dae), S1/S3/S4 moved >= 0.26 m off grid lines, placement check in generator/verifier, detector per-tick JSONL log (`/tmp/survivor_detector.jsonl` -> bundle raw/survivor_detector.jsonl.gz via pack.py --det-log), `[DET-STATS]` line.
- Test counts after apply: nidar_safety 268, nidar_config 70, nidar_mission_bt 249, nidar_perception 34 (needs ROS sourced), tools/flightlog 4 — all OK.

## Results so far (Gazebo truth; score.py + /home/developer/nidar_analysis/score2.py)
- Batch 6 (strike fix F1+F2, 10 runs): 9 clean, pad 0.11-0.30 m; run 7 outer-wall strike (-> inset fix).
- Batch 7 (all fixes incl. return speed, 5 runs): 4 clean, pad 0.09-0.17 m, return 26 m in 117-126 s (vs 166-263 s batch 6); run 3 (20261128_191917) strike.
- Strike RCA #2 (`/home/developer/nidar_analysis/strike_rca2/`, report in chat only): interior wall y=6.41, EXPLORATION, triggered by BT Unsticker backing off FORWARD with a 108 deg turn (entry_yaw) on a hysteresis-held FUEL stuck flag; root cause same as 27 Nov: EKF velocity biased +0.34 m/s away from wall, guard push/brake use EKF velocity -> push absorbed. F1 worked; fence capped position push (secondary).
- Survivor RCA (`/home/developer/nidar_analysis/survivor_rca/report.md`): detector fine (24/24 when framed); camera never aimed at 21-36 % of mapped area (yaw follows path, LiDAR-only objective); S3/S4 hidden pockets; exploration ends with 600-1200 s unused.

## RUNNING NOW
- **Batch 8** `/home/developer/nidar_analysis/maze15_batch8_survivors_20261128/` (5 runs, new seated survivors, all fixes so far). Runs 1-2 done normally (20261128_200654 cov 96, 20261128_202323 cov 89); run 3 started 20:38; ends ~21:25. 6 survivor models confirmed loaded in run 1. Its Haiku monitor DIED (rate limit) — nobody watches it: check batch.log, `stop_sim.sh` only if frozen. Score when "batch end": `cd <dir>; for n in 1..5: python3 score.py $PWD $n; python3 ../score2.py $PWD`.
- An hourly self check-in cron (:17) exists in the OLD session only (dies with it).

## The 3 builder agents — ALL STOPPED at 20:4x by the 5-hour usage limit (resets 23:20 UTC); partial work only, nothing applied
1. **Guard F3** — staging `/home/developer/nidar_analysis/night_guard_f3/` (only `work/` so far). Was adding pure helpers to nidar_safety/scripts/clearance.py (after push_velocity). Task: per-sector scanned-distance closing rate; inward speed = max(EKF, scan closing); scan-closed integral escalation of the outward push while d < hard_m and not increasing, cap `clearance_push_vel_max_scan` 0.6; brake uses same inward speed; flag `clearance_scan_closure` (False = identical); params via mission_config guard.clearance + generator; closed-loop test reproducing run 191917 (bias 0.34, scan d = true-0.08) must keep true d > 0.30.
2. **Camera 25 deg + coverage tracker** — staging `/home/developer/nidar_analysis/night_camera/` (orig/, new/, work/). Was about to edit mission_config `camera:` (pitch_deg -15 -> -25) and grep all pitch definitions (sim SDF x500_mid360.sdf ~L253-291 re-solve, hardware TF/hardware.yaml, detector). Then new node nidar_perception/scripts/camera_coverage_tracker.py publishing JSON std_msgs/String `/camera_coverage/status` {t,frame,free_cells,framed_cells,framed_pct,reachable_unframed} and `/camera_coverage/goals` {t,frame,goals:[{x,y,yaw,gain,tx,ty}]} in camera_init, framed test ported from survivor_rca/camera_coverage.py, launched for sim + hw, offline validation vs survivor_rca/camera_coverage.json, CPU < 10 % core.
3. **BT Unsticker + camera sweep** — staging `/home/developer/nidar_analysis/night_bt/` (orig/, new/). Was at "Now the C++ edits" (tiny FUEL stuck-reason/stuck-clear topic in fast_exploration_fsm.cpp). Task: Unsticker keeps current yaw, no back-off while FUEL only holds stuck for hysteresis, target by path length backwards; CameraSweep phase between exploration end and RETURN using the tracker goals + plan_home GetPlan to arbitrary goal + RouteFollower, dwell 2 s facing goal, stop on budget (elapsed + est. return >= 1500 s), no goals, target %, 3 plan failures, drift_shift != 0, stale topic; config `camera_search:` (enabled, max_mission_s 1500, max_sweep_s 600, ...); disabled = identical.
**Resume:** after 23:20 send each agent a SendMessage to continue (only works from the old session). From a NEW session, spawn fresh Sonnet agents with the task text above, telling them to reuse the partial staging dirs (verify orig/ is cmp-identical to the repo first).

## Next steps (in order)
1. Score batch 8; re-fit target_height from its detection logs (raw/survivor_detector.jsonl.gz in each run bundle).
2. Finish + review the 3 staged patches (own diff review; Opus review only for F3), apply when no sim runs, tests, `VEHICLE=airmouse_mid360 python3 catkin_ws/src/nidar_config/scripts/apply_mission_config.py`, catkin build if C++ changed, `graphify update .`, save each patch to PLANNING_DOCS/patches/2026-11-29_<name>/.
3. Batch 9 (5 runs, combined) with a Haiku monitor + a plain background `until grep -q "batch end"` backstop. Batch launch: copy batch.sh/score.py/startn_nostop.sh from batch 8 dir, fix RUN= path, `VEHICLE=airmouse_mid360 D=$M PFX=x500B9 SEED=1 setsid nohup bash batch.sh > $M/batch.log 2>&1 < /dev/null &` (rm /tmp/px4-sock-0 first if no px4).
4. Score against BENCHMARK_hw_ready.md; fix; final 5-run check batch.
5. Hardware readiness: verify_competition_specs (maze15 + airmouse), apply_hardware_config check, sim==hw params, camera 25 deg in hw config.
6. TASK_STATUS.md, local commit (no push), update the artifact (step in Goal).
7. Pack batch 7-9 runs into SIMULATION_LOGS (packer: /tmp/claude-1000/-home-developer-NIDAR/19d05aae-c8cb-47ad-b936-bc4065a72f85/scratchpad/archive_runs3.sh; set CUTOFF; pauses while a sim runs) and copy batch dirs to SIMULATION_LOGS/batches.
Token tip: usage limit hit twice at ~21:55 / 20:45 with 3 parallel builders — run at most 2 agents at a time.

## Resumed 20:50 UTC in a new session (3ebc9765)
- Batch 8 still running (run 3). Background backstop waits for "batch end".
- Re-spawned 2 fresh Sonnet builders on the existing staging dirs (orig/ verified identical to repo): guard F3 (-> night_guard_f3/f3.patch), camera 25 deg + tracker (-> night_camera/camera.patch). BT Unsticker/sweep builder starts when one finishes (night_bt/new already has edits in behaviours/logic/motion/params/cache.py + fast_exploration_manager.*).
- Detector logs are packed per run at logs/runs/<id>/raw/survivor_detector.jsonl.gz (watchdog); runs 1-2 show 89/134 tracked boxes.
- ~21:20 all 3 patches staged: night_guard_f3/f3.patch (nidar_safety 282, config 70), night_camera/camera.patch (config 73, perception 55; chmod +x camera_coverage_tracker.py after apply; 3 SDFs in gitignored PX4 tree), night_bt/bt.patch (mission_bt 289; C++ -> catkin build exploration_manager; camera_search.enabled default false -> set true for batch 9). Patches compose (only shared file mission_config.yaml, verified sequential apply F3->camera->BT). Opus review of F3 running. Haiku monitor on batch 8.
- Agent model routing fixed (hook ~/.claude/hooks/agent_model_guard.py, skill agent-model-routing, model-router patched + switched off). Use haiku monitors, sonnet builders, opus review only.
- 21:30 Batch 8 scored: 0 contacts all 5; pad 0.16/0.22/0.32/0.11 OK, run5 20261128_210915 pad 2.44 MISS (drift max 0.69, end 0.51, return 300 s); survivors 4,3,2,4,3 /6; cov 89-96.
- F3 Opus review -> fixes (opposing walls, esc fade/decay 0.25x, armed+OFFBOARD gate, window clamp); safety 288.
- 21:31 APPLIED all 3 patches (rollback PLANNING_DOCS/patches/2026-11-29_{guard_f3,camera25_tracker,bt_unstick_sweep}); camera_search.enabled true; generator run; tests 288/73/289/55 OK; catkin build OK; graphify updated.
- Batch 9 RUNNING: /home/developer/nidar_analysis/maze15_batch9_combined_20261128/ (Haiku monitor + until-grep backstop). Sonnet agent refitting target_height + run5 drift RCA -> /home/developer/nidar_analysis/batch8_refit/.
- 21:35-21:41 Batch 9 INVALID: runs 1-3 (20261128_213249/213603/213850) all GT-contact at entry door jamb (-6.65,-7.14) ~40 s into OFFBOARD with "F3 SCAN-CLOSED PUSH" active just before (sideways push in doorway = two-jamb case). Batch 9 stopped; orphan run 4 killed.
- F3 DISABLED: mission_config guard.clearance.scan_closure: false (line ~1203), generator re-run. Camera 25 + tracker + BT sweep remain ON.
- 21:42 check batch 9b (2 runs, F3 off): /home/developer/nidar_analysis/maze15_batch9b_f3off_20261128/ - run 1 past entry, no contact at t~600 s. Haiku monitor + backstop.
- target_height refit (batch8_refit): 0.664 median -> recommend 0.65; NOT yet applied (apply when no sim runs). Run5 pad miss = RETURN plan_home stall (8571 plan_fail at (4.3,-3.3) for ~300 s), not drift.
- 22:37 Batch 9b scored: run1 20261128_214304 INVALID (two mission_bt instances at start after the kill race; hovered, cov 3); run2 20261128_221833 pad 0.13, 0 contacts, cov 96.6, survivors 5/6, geotag med 0.20 max 0.49, return 28 m/128 s.
- target_height 0.35 -> 0.65 APPLIED (detector.launch L80 + mission_config L1273; rollback PLANNING_DOCS/patches/2026-11-29_target_height). Tests OK.
- 22:38 FINAL batch 10 RUNNING: /home/developer/nidar_analysis/maze15_batch10_final_20261128/ (5 runs, F3 off, cam25+tracker+sweep, H 0.65). Haiku monitor (frozen = rosout mtime) + backstop. After: score, commit locally (no push), pack logs (batch 7-10 + 28 Nov bundles) into SIMULATION_LOGS, update artifact VoguZApYXB49Yzs7Ujqhss as level-wise hardware guide.
- 23:57 Batch 10 (final) scored: 5/5 PAD-OK (0.09/0.09/0.15/0.20/0.13), 0 contacts, min gap 0.063-0.096, drift max 0.46; cov 97.5/95.6/93.9/94.9/76.2 (run5 ended "touchdown confirmed"); survivors 4,4,1,1,3 /6; geotag med 0.57/0.40/0.29/0.57/0.38; return run4 227 s.
  Benchmark: A safety ALL PASS; B9 (return<=180) and B10 (run5 76%) fail; C11/C12 survivor gates FAIL. H=0.65 may be worse than effective 0.46 due to LIO z bias -> refit on batch 10; check whether CameraSweep actually ran.
- Batch dirs 9/9b/10 + batch8_refit copied to SIMULATION_LOGS/batches; 28 Nov bundles archiving (archive_runs4.sh in session scratchpad).
- NOT committed yet: final batch did not fully pass -> asked user.
