# Simulation

## Setup
- Stack: Gazebo Classic + PX4 SITL + MAVROS + FAST-LIO + FUEL + mission tree, started by `scripts/test_takeoff.sh true|false` (wrapper for `catkin_ws/src/nidar_bringup/scripts/test_takeoff.sh`). Stop: `nidar_bringup/scripts/stop_sim.sh`. Env: `source scripts/setup_env.sh`.
- PX4 version: `PX4_SIM_VERSION` default **1.16.2** (the FC's firmware, since 9 Nov); `1.14.3` still selectable. 1.16.2 tree is untracked/gitignored, recreated by `simulation/px4_1162_overlay/setup.sh` (about 1 GB download), then `catkin_ws/src/nidar_platform/scripts/build_px4.sh`.
- Arena: `arena.active: arina_v3_tough_8m` in mission_config.yaml (8 m walls; STL `arina.version3_tough.stl`). Switch by editing that line and running `python3 catkin_ws/src/nidar_config/scripts/apply_mission_config.py`. Other arenas: `arina_v3_tough`, `arina_nidar`.
- Run bundles: `logs/runs/<YYYYMMDD_HHMMSS>/` (summary.json, events.jsonl, groundtruth.npz, lio_diag.npz, streams.npz, planner.npz, map.npz, raw/). Guard diag CSVs: `logs/flight_envelope_guard_<epoch>.csv`.
- Guard diag CSV columns: see safety_layers.md (fuel_*, world_*, sent_*, pose_world_*, sent_a*, clr_dmin, clr_nx, clr_ny, clr_scan_age_s, clr_npts).
- Unit tests (cheap, run these instead of flying): `cd catkin_ws/src/nidar_safety/test && python3 test_flight_envelope_guard.py && python3 test_clearance.py`; BT tests in `nidar_mission_bt/test/`; hardware, config, mission, perception tests in their `test/` dirs. Last recorded counts (12 Nov): guard 58, clearance 32, BT 107+12, config OK.

## Batches and fault injection (scripts are NOT in the repo)
The batch runner, evaluator (`bench_eval2.sh`, `evalp6.py`), fault-case drivers, analysis tools and watchers live in the session scratchpad (`/tmp/claude-1000/-home-developer-NIDAR/<session>/scratchpad/`: `gcsrun/`, `p4/`, `p6/`, `cb/`) and disappear with the session. Describe generically; rebuild if needed:
- Batch runner: loops N times: start `test_takeoff.sh false`, wait for mission end (normal landing, safety landing or crash), pack the bundle, write one CSV row per run (coverage, survivors, mission time, distance from pad, localisation error, outcome), stop the sim. Stop rule: 3 failed runs in a row.
- Fault injection: at a fixed time after takeoff (90 s in Phase 4) inject one fault per run and compare against a pass bar. Case labels (12 Nov set, injected mid-flight): A = PX4 forced to AUTO.LAND; A2 = vision cut + AUTO.LAND; B = vision cut + mission abort; E = height fault + abort; S1 = FAST-LIO frozen 0.9 s (must ride through); S2 = FAST-LIO frozen 2.0 s (must land); M = kill -9 of the mission node (must stop + land); P = PX4 switched to POSCTL (pilot emulation, no RC in sim); P2 = abort near touchdown. R (rangefinder dropout) and J (pose jump) cannot be injected in sim. 22 cases in the 12 Nov set.
- Evaluation bars (Phase 6, `PLANNING_DOCS/px4_1162_migration_benchmark_2026-11-06.md`, 15 runs): 0 crash/termination; at least 13 normal landings; coverage (normal) median at least 89%, min at least 86%; survivors median at least 6, min at least 4; mission time max at most 754 s; distance from pad median at most 0.16 m, max at most 0.34 m; localisation error median at most 0.084 m. A trial fails on crash, termination, safety landing, coverage < 86%, pad > 0.34 m, or never finishing. Any change to node code restarts the 15.
- Rules while a batch runs: do not edit the repo files it uses (stage edits outside the repo), no heavy analysis, no builds.

## Results history
- 29 Oct (PX4 1.14.3, 8 m arena): EDT inflation + planner fixes gave first full mission (93% coverage). `batch8m` 7/7 normal, cov 87-95%. `s15_8m` 13/15 normal, 2 safety, 0 crash, cov median 88%. Every run dipped under the 0.27 m airframe radius from walls (0.15-0.28 m min).
- 6-9 Nov (PX4 1.16.2 migration): Phase 6 attempt b 15/0/0 (normal/safety/crash) but misses: pad 0.24/0.47 m, loc 0.095, cov min 85, time max 809. 1.14.3 reference stopped at 10 of 15 (7 normal, 3 safety floor trips). Phase 7 done: default switched to 1.16.2.
- 11 Nov: batch d (15 runs, 0.40 inflation) 13 normal + 2 wall-strike safety stops; batch e (0.45) wall strike + 414 s stall, reverted to 0.40.
- 12 Nov, fault set on pre-fix code (22 cases): A/A2/B/E x3, S1/S2 x2, P2 pass; M x2 fail (mission node killed, drone kept flying 8-12 m drift), P x2 fail (POSCTL with no RC drifts 8 m; sim limitation).
- 12 Nov, after P1/P2/P4/M1: M 2/2 pass (guard stops, drift 0.73/0.81 m, disarmed; SITL went POSCTL not LAND), S1 2/2 pass, P 1/2.
- 12 Nov batch h: stopped at 4/10 (runs 1 and 4 wall-strike safety stops, door jamb).
- 12 Nov batch i (all fixes P1 FF, C2-C5 guard 0.40, P4, M1, PT1/PT2; 06:10-07:49): 10/10 normal, 0 safety, 0 terminated. Coverage median 92 (min 75, run 2), survivors median 5.5, time max 1205 s (run 2; others 324-619), pad median 0.37 m (max 6.33 m run 2), loc median 0.101 m. 32 light contacts in 1.48 h (median 1.5/run vs 4 baseline), 1 hard hit, 11 saturation events, no strike falls. Guard `clr_dmin` tracks truth (r 0.89). Bars NOT all met (pad, loc, time).
- Run 20261112_061927 (batch i run 2): airborne 1195 s, coverage 74.8%, localisation median 0.457 m / max 1.14 m, 177 no-path events, 2332 plan fails; LIO drifted and nothing detected it.

## What the sim cannot test
- RC / pilot behaviour (no RC in SITL: PT1/PT2 latch and PX4 RC-loss, stick override, kill switch are inert; POSCTL-with-no-RC drifts).
- Real FC failsafe actions beyond SITL defaults (sim airframes leave COM_OBL_RC_ACT default).
- R (rangefinder dropout) and J (pose jump) fault cases and anything depending on the real MTF-01P flow/range, Mid-360S noise, vibration, battery, real airframe self-returns in `/cloud_registered_body`.
- Real 8 m wall FAST-LIO behaviour with real optics; thermal/CPU on the Jetson (replay via `tools/lio_replay` instead).
- Simulation results do not replace tethered tests.
