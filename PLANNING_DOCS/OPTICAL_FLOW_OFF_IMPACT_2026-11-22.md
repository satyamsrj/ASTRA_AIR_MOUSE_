# Decision: turn OFF the optical flow sensor? (2026-11-22)

Read-only research. Nothing was changed, built, run or sent to the FC. Paths are relative to `/home/developer/NIDAR`; `cws` = `catkin_ws/src`. Anything not checked is marked UNVERIFIED.

## 1. Summary

**Recommendation: do not turn flow off. Keep it, and if the false-abort risk worries you, demote the abort to a log-only monitor (Option B) after an A/B batch. Do not remove the whole MTF-01P module (Option C).**

Key impacts of switching flow off:

1. **Mapping is not LiDAR-only.** FAST-LIO fuses flow velocity into its own x/y solve (`cws/FAST_LIO/src/laserMapping.cpp:449-558`, config `flow.enable`). The 2D map and FUEL's map are built at FAST-LIO's pose, so flow off changes them indirectly. The effect should be small (see 3), but it is not zero. The earlier expectation "mapping is LiDAR-only" is wrong at the FAST-LIO level.
2. **We lose the only independent drift detector.** The BT's "localisation diverged" abort, the 10 s slip check and the 30 s drift detector all compare FAST-LIO against flow (`cws/nidar_mission_bt/src/nidar_mission_bt/cache.py:321-354,506-508`). With flow off all three abstain silently (`cache.py:324,344`; `mission_bt_node.py:288-289`; `cws/nidar_config/config/mission_config.yaml` slip text "No flow sensor -> detector abstains", `PLANNING_DOCS/wall_strike_fix_changelog_2026-11-12.md:284`).
3. **The abort is mostly right.** All 3 divergence aborts in the 5 batch logs of 22 Nov (88 runs) coincided with real FAST-LIO error against Gazebo truth: max 4.59, 0.86, 2.32 m (table in 4). I found no confirmed false abort (UNVERIFIED for older runs).
4. **Flow is also PX4's fallback for x/y.** When the BT cuts vision (`EKF2_EV_CTRL` 11 -> 10, `cws/nidar_platform/scripts/relay_odometry.py:170-200`), PX4 gets x/y from flow only. With flow off, "land in place" runs with no horizontal source. This is the biggest safety cost.
5. **Height/landing is not affected if only flow is off and the range is kept.** Height comes from the rangefinder (FAST-LIO pin, Fix C), not flow. On the real drone flow and range are one unit (MTF-01P), so removing the module removes height too (unless a separate TFmini replaces it).

## 2. What optical flow does today (every consumer)

| # | Consumer | What it does | Where |
|---|---|---|---|
| 1 | Sensor, sim | PX4 px4flow sim (`nidar_flow` model) -> HIL_OPTICAL_FLOW -> mavros OPTICAL_FLOW_RAD. Range is a separate model (`mtf01p_range`, range channel only). | `cws/nidar_sim/models/nidar_flow/model.sdf:3-16`; `cws/nidar_sim/models/mtf01p_range/model.sdf:3-13` |
| 2 | Sensor, real | MicoAir MTF-01P on TELEM1, flow + range in one unit, `flow.type: mtf01p`, `rangefinder.source: mtf01p`. | `cws/nidar_config/config/hardware.yaml:50,108-139` |
| 3 | `flow_velocity.py` | Converts OPTICAL_FLOW_RAD to body velocity `/flow/velocity` (quality, range band, speed gates). Exits when `flow_sensor.enabled` is false. | `cws/nidar_slam/scripts/flow_velocity.py:66-68,87`; launched `cws/nidar_slam/launch/nidar_mapping.launch:77` |
| 4 | **FAST-LIO flow aid** | Per scan adds x/y velocity rows. `degen_only: true`: fused only along directions the matched LiDAR points barely constrain (`degen_info_min 10`). Switch: `flow.enable`, generated from `nidar.flow_sensor.enabled`. | `laserMapping.cpp:449-558`, `:1521`; `cws/nidar_slam/config/fast_lio/nidar_sim_mid360.yaml:57-85` (same in airy96/jt128/f450); generator `cws/nidar_config/scripts/apply_mission_config.py:650,903,932` |
| 5 | **BT divergence abort** | Smoothed `|v_LIO - R*v_flow|` > 0.40 m/s for 1.0 s while airborne -> SAFETY, land in place, `cut_vision()`. Message "localisation diverged (FAST-LIO vs optical flow ...)". | `behaviours.py:690-698`; `cache.py:321-339,506-508`; params `params.py:102-116,335-342`; live `mission_config.yaml:1236-1243`; tests `cws/nidar_mission_bt/test/test_flowgate.py` (69 lines), `test_active.py`, `test_wallfix.py` |
| 6 | Flow quality gate (fix B) | Drops samples with sigma > 0.05 and abstains below 7 good samples/s. | `cache.py:300-319`; `params.py:111-116` |
| 7 | Slip check + drift detector | LIO displacement vs integrated flow over 10 s / 30 s; reaction soft (back off) or hard (return with shifted pad) or land in place; "flow lost 10 s + hard drift" = land. | `cache.py:72-98,344-354,404-408`; `params.py:119-139`; `behaviours.py:700-710` |
| 8 | PX4 EKF2 | `EKF2_OF_CTRL 1`: flow fused beside vision (vision is HPOS|VPOS|YAW, not VEL), and the sole x/y source after the vision cut. | `fc_params/nidar_fc_load.params:32`; sim airframe `simulation/px4_1162_overlay/ROMFS/px4fmu_common/init.d-posix/airframes/1026_gazebo-classic_x500_mid360:197-206`; generator `apply_hardware_config.py:68,113-115` |
| 9 | Vision cut | `EKF2_EV_CTRL` 11 -> 10 on divergence; restored to 11 on the ground. | `relay_odometry.py:170-200,236-261` |
| 10 | Touchdown / floor logic | Flow stopping below `SENS_FLOW_MINHGT` is part of the on-floor logic and the pilot-mode check. | `cache.py:224`; `behaviours.py:909-911` |
| 11 | Status / logging only | Hardware preflight has no flow gate (PX4 sends no flow on the pad); flow age in status; livox_restamp matches flow to scans; bag topics. | `cws/nidar_hardware/scripts/mission_commander.py:115-118,199`; `livox_restamp.py:10`; `hw_bringup.sh:226` |

Verified NOT using flow: `cws/nidar_map2d` (no match; subscribes `/Fast_LIO/odometry` and `/cloud_registered`, `lidar_map_2d.py:167-168`), `cws/nidar_safety` scripts (no match; the guard watches `/tfmini/range`), FUEL launch/source (no match).

## 3. Impact on mapping

- **FAST-LIO:** flow rows exist only when the LiDAR is degenerate along an axis (`degen_only`). Evidence says this is rare in the arenas: in the tough maze run 10, scans with 0/1/2 flow directions were 4476/287/0, and flow was `dirs=0` at every logged onset (`/home/developer/nidar_analysis/v3tough_2026-11-22/NOTES.md:58-60`). Flow-everywhere was worse (correlated errors; 2-3 of 5 runs drifted > 1 m, `nidar_sim_mid360.yaml:70-76`; memory `bt-mission-manager-progress.md:17`).
- **Where it did matter:** the open far-pad case. With one flat wall in view FAST-LIO slid along it, 0.7-1.1 m without flow vs 0.10-0.16 m with flow (2026-10-09, memory `gate-discovery-and-lio-blocker.md:37,43`, doc `PLANNING_DOCS/optical_flow_integration_2026-10-08.md`, file not found in PLANNING_DOCS listing, UNVERIFIED). That was the 7 m pad outside the arena; whether today's competition layout still has such a stretch is an open question.
- **2D map and FUEL:** both just consume FAST-LIO's pose and cloud, so they inherit FAST-LIO's quality. Expected change: small in arena-like spaces, larger on a long featureless wall.
- **No A/B at the current config exists** (flow on vs `flow_sensor.enabled: false`, post Fix B/C). Treat "small" as an estimate, not a measurement.

## 4. Impact on safety and mission completion

**Evidence: flow-divergence aborts, 22 Nov batches** (`/home/developer/nidar_analysis/*/batch.log`, 5 files, 88 runs; flow aborts counted by "optical flow" in the log; truth from `logs/runs/<id>/summary.json` "localisation", measured to the end of the run, so it can include post-abort error, UNVERIFIED how much).

| Batch | Run id | Abort text | Truth LIO error max / p90 | Verdict |
|---|---|---|---|---|
| batch_arenas_20261122 run 4 | 20261122_103104 | 0.43 m/s for 1.0 s | 4.59 / 2.33 m | real drift |
| batch_arenas_20261122 run 5 | 20261122_103414 | 0.43 m/s for 1.0 s | 0.86 / 0.47 m | real but small |
| batch_x500_step2_20261122 run 1 | 20261122_113252 | 0.60 m/s for 1.0 s | 2.32 / 0.87 m | real drift |

Rates: 3 of 88 runs (about 3%); 0 in the F, S, S2 batches and the fixC batch. Other aborts in the same logs were different causes (height band 5, rangefinder 1, odometry stale 1). Earlier history: 18 Oct runs 5 and 13 (FAST-LIO slid at 1.2-2 m/s into a wall) were why the gate exists (`params.py` and `mission_config.yaml:1236-1243` comments). The 12 Nov replay of the drift detector: all 3 slip runs caught, 1 false alarm in 22 good runs (`params.py:126-132`, sim flow ideal, hardware unverified). I did not find run ids for any false flow-divergence abort; I did not scan older batches (UNVERIFIED).

**What flow off costs:**

| Risk | Detail |
|---|---|
| Undetected LIO divergence | The BT would keep exploring and returning on a wrong pose: wall strikes, return to a wrong place, landing off the pad. The 3 runs above would have continued instead of landing in place (outcome unknown, UNVERIFIED; they ended on a safe landing). The tough-maze drifts (3 of 3 had flow disagreeing "correctly" at 0.40-0.43 m error, `NOTES.md:58-66`) also lose their only detector. |
| No fallback for the vision cut | Flow is also PX4's x/y source after `EKF2_EV_CTRL` 10. Without it PX4 has no horizontal source; "land in place" would use dead reckoning (the Me_5 tip-over note, `behaviours.py:909-911`, shows what unaided x/y does). Not tested. |
| Fewer false aborts | Real but small. The abort abstains when flow is poor (fix B, `cache.py:300-319`). 0 confirmed false in the 3 above. |
| FAST-LIO along-wall slide | Returns in the open, single-wall case (3 above). |
| Low-texture corridors | Flow quality drops on plain floors (sim floors are untextured except the textured plane in the tough arena: `nidar_arena/model.sdf:43`, `NOTES.md:95-96`), so flow is weakest where LIO is weak. In those places the gate already abstains, so flow adds little; the cost of turning it off there is small. Real floors: UNVERIFIED. |
| Height and landing | See next table. |
| Real vs sim | Sim flow is ideal (0.01-0.02 m/s noise, `mission_config.yaml:466-470`); real sigma, thresholds (0.40 m/s, 0.30 m + 2% drift) and floor texture are not calibrated (`mission_config.yaml` comment "RE-MEASURE on the real sensor"). The real false-abort rate is unknown. |

**Height path (Fix C) and the MTF-01P**

Rangefinder -> `/tfmini/range` -> FAST-LIO pins published z (`laserMapping.cpp:183-200,343-434`), the guard watches the same topic (`range_timeout`), and PX4 gets height from FAST-LIO via vision (`EKF2_HGT_REF 3`, `EKF2_RNG_CTRL 0`, airframe `:153-154`). Flow is not in this path.

| Case | Sim | Real drone |
|---|---|---|
| A. Flow off, range kept | `flow_sensor.enabled: false`: `flow_velocity.py` exits, FAST-LIO runs without flow rows, BT abstains. Range model is separate and keeps working (`mtf01p_range/model.sdf:3-13`). Height and landing unchanged. | Module still powered and wired; flow stays ignored in software (`enabled: false`; generator then sets `EKF2_OF_CTRL 0`, `apply_hardware_config.py:113`). Range still arrives by DISTANCE_SENSOR -> `rangefinder_node.py:1-12`. Height unchanged. |
| B. Whole module off | Not a sim switch; it would mean removing the range model (height pin and guard watchdog lose their source: FAST-LIO falls back to its own z, `laserMapping.cpp:183-200`; guard trips on `range_timeout`). | Removes range too. The generator refuses `rangefinder.source: mtf01p` with another flow type (`apply_hardware_config.py:243-246`). A TFmini on `fcu` or `serial` would be needed first (`hardware.yaml:108-113`). Also the on-floor/landing logic depends on range (`behaviours.py:905-914`). Not recommended. |

## 5. Options

| Option | Behaviour | Changes (flags only; nothing applied) | Risk |
|---|---|---|---|
| **A. Keep (today)** | FAST-LIO aid + BT abort + PX4 fusion | None | False aborts on hardware unknown |
| **B. Monitor only (recommended if aborts hurt)** | Flow stays in FAST-LIO and PX4 (fallback kept); BT logs divergence but does not land | BT config in `mission_config.yaml` `bt:` section (`apply_mission_config.py` generates `params.py` keys): `lio_flow_check: false` (`params.py:342`, `cache.py:507`) removes the 1 s abort; `drift_action: log` (`params.py:138`) makes the drift detector log-only. Slip check: `slip_check` (`params.py:119`). The estimates and logging stay (`mission_bt_node.py:545`) | Wall strikes after real drift are no longer stopped |
| **C. Off** | No flow anywhere | `nidar.flow_sensor.enabled: false` in `mission_config.yaml:459`, regenerate (-> `flow.enable false` in all FAST-LIO yaml, `flow_velocity.py` exits, `EKF2_OF_CTRL 0` in `nidar_hw.params`). FC side needs your approval: `fc_params/nidar_fc_load.params:32` stays 1 until you decide. If flow is off in software but EKF2 still gets flow, the vision cut still falls back to flow, which would be inconsistent. | Loses detector and PX4 fallback (section 4) |

Notes: there is no FC change in A or B. In C, the `EKF2_OF_CTRL` change is yours to approve; I did not touch it. Remember `flow_velocity.py` also uses ~4.6% CPU (memory `bt-mission-manager-progress.md:17`); that is a small argument for C.

**Test plan**

1. Sim A/B, same arenas and seeds, N >= 15 per arm, one change per batch, none while another batch runs: arm 1 flow on (today), arm 2 `flow_sensor.enabled: false`, arm 3 (optional) `lio_flow_check: false` only. Score by ground truth: LIO error max/p90 (`summary.json` "localisation"), touchdown vs pad and BT end path (not "touchdown confirmed"), wall contacts (`gt_contact_monitor.py`), coverage, mission time. Include the tough arenas and a long-wall layout with a far pad.
2. Replay: run the divergence rule over the logged `streams.npz`/`lio_diag.npz` of all 88 runs to count would-be aborts vs truth error; confirms the 3 of 88 and finds false aborts.
3. Hardware (needs the module): log `/flow/velocity` rate and quality over the real floor; fly slowly over the real arena floor, compare LIO and flow speed offline (healthy peak 0.33 m/s in sim); check range-only operation with flow ignored (height pin and `range_timeout` quiet); pad on-floor logic with the module on a 0.09 m clearance. Check that the vision-cut fallback still lands when flow is the x/y source (bench, props off, FC approval needed).

## 6. Open questions for you

1. Why turn it off: false aborts on hardware, CPU (flow_velocity.py ~4.6%), sensor trouble, or the competition rules? The answer picks between B and C.
2. Is the real floor textured enough for the MTF-01P (it is a ToF/optical module with a 0.06 m floor reading, `hardware.yaml:104-122`)? If not, flow is useless there and C costs little.
3. Does the competition layout still include a stretch with one flat wall and a pad far from the arena (the case where flow helped, 0.7-1.1 m vs 0.10-0.16 m)?
4. May I plan an A/B batch after the current one finishes (I will not start one while it runs)?
5. If flow goes off, do you also want `EKF2_OF_CTRL 0` on the FC? That changes the safe-landing fallback and needs your explicit go-ahead.
6. Is losing the real-drone flow-based drift alarm acceptable, or should the TFmini replacement for the range stay a separate hardware decision?

Unverified list: false-abort rate on hardware; older batches (pre 22 Nov) flow aborts; whether truth error in the 3 runs grew mostly before the abort; the fusion share of scans in good arenas; `optical_flow_integration_2026-10-08.md` content (not found).
