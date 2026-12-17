# PX4 1.16.2 migration: phase benchmark

6 Nov 2026. Companion to `px4_1162_simulation_migration_plan_2026-11-06.md`. A phase is complete only
when every line in its table passes, with the evidence recorded. All results are simulation only.

## The bar: best results up to this morning

Measured from the 29 Oct batches in the active arena `arina_v3_tough_8m` on PX4 1.14.3.

| Metric | `s15_8m` (15 runs) | `batch8m` (7 runs) |
|---|---|---|
| Normal / safety landing / crash | 13 / 2 / 0 | 7 / 0 / 0 |
| Coverage, normal runs, median / min | 89% / 86% | 91% / 87% |
| Survivors, normal runs, median / min | 6 / 4 | 5 / 4 |
| Mission time, normal runs, median / max | 585 s / 754 s | 550 s / 732 s |
| Distance from pad at landing, normal runs, median / max | 0.16 m / 0.34 m | 0.15 m / 0.30 m |
| Localisation error, median | 0.084 m | 0.094 m |

`s15_8m` is the direct comparison because it has the same number of runs.

## Phase gates

### Phase 1: source and build. **PASSED**
| Check | Bar | Result |
|---|---|---|
| Build `gazebo-classic_x500_vlp16` | Exit 0 | Pass |
| Binary, patched IMU plugin, airframes 1025-1028 | All present | Pass |
| 1.14.3 tree | 0 changed files | Pass |

### Phase 2: version switch. **PASSED**
| Check | Bar | Result |
|---|---|---|
| Default resolves to 1.14.3; `PX4_SIM_VERSION=1.16.2` leaves no 1.14.3 path | Both true | Pass |
| Unit tests: config, hardware, mission tree | 10, 25, 58 pass | Pass |
| One mission on 1.14.3 | Exploration done, no termination | Pass: 86.5% coverage |

### Phase 3: first flight on 1.16.2. **PASSED**, with findings carried to Phase 5
| Check | Bar | Result |
|---|---|---|
| Boot, arm, OFFBOARD, AUTO.LAND through MAVROS | All accepted | Pass |
| Mission | Exploration done, no termination | Pass: 90.5% coverage |
| EKF vision and flow flags | On through flight | Pass |

Findings: 0.63 m from the pad at landing; `heading estimate not stable` preflight warning; flow dropped
and restarted once in flight.

### Phase 4: safety behaviour, 3 of 3 runs per case
Fault at 90 s after takeoff. True position from Gazebo.

| Case | Bar, every run |
|---|---|
| All | Lands, disarms, no flight termination, tilt under 15° |
| A: AUTO.LAND, no global position | Under 0.30 m from where it started |
| A2: cut + AUTO.LAND | Under 0.75 m |
| B: cut + safety landing, `EKF2_RNG_CTRL 0` | Under 0.75 m |
| C: cut + safety landing, `EKF2_RNG_CTRL 1`, `EKF2_RNG_A_HMAX 1.0` | Under 0.75 m |
| D: full mission, C's settings | Exploration done; truth vs EKF height error under 0.3 m at cruise |
| E: height-fault landing | Under 0.75 m |
| Controlled landing | No unplanned fall back to `ALTCTL` or `POSCTL` |

0.75 m is the worst drift from earlier injected cuts on 1.14.3. Run both 1.14.3 controls on the same
method. **At least one of B or C must pass** to choose the setting, and the choice goes to the user
before any FC change.

Scoring correction (6 Nov, limit unchanged): drift is measured from the mission tree's `SAFETY` note, the
moment the landing starts. The first Phase 4 scoring started when the fault script began, several seconds
of normal flight earlier, so it overstated drift. A drop to `ALTCTL` or `POSCTL` after touchdown doesn't
count; flow stops on the ground and PX4 then changes mode.

Phase 4 result: **not passed**. Flights A2_2 and C_1 ended early with no fault injected, and D tilted
18.8°. Findings went to Phase 5:
- In-air disarm: disarm now needs the rangefinder to agree.
- Height-fault runaway: the fault path now uses range-based vision height and no EKF reference switch.
- `EKF2_RNG_CTRL 1`: not adopted. It didn't help and at least one run went wrong.
- Cruise 0.2 m high on 1.16.2: `EKF2_EVP_NOISE 0.05` and `EKF2_ACC_B_NOISE 0.02` in the simulation airframes.
- Pad accuracy: AUTO.LAND now waits until stopped within 0.15 m of the pad.

### Phase 5: fixes
| Check | Bar |
|---|---|
| Every Phase 4 miss | Root cause written down and fixed, or the user told why it can't be |
| Re-run of each changed Phase 4 case | 3 of 3 pass |
| Pad accuracy | 5 full missions, all within 0.34 m of the pad, median at most 0.16 m |
| Unit tests | All pass on both versions |
| 1.14.3 | One mission still works |

**Phase 5 result: complete with misses, not a clean pass.** 7 Nov.

Final 1.16.2 configuration:
- Airframes: `EKF2_EVP_NOISE 0.10`, `EKF2_EVP_GATE 10`, `EKF2_ACC_B_NOISE 0.02`, `MPC_LAND_SPEED 0.4`.
- Mission tree: disarm needs the rangefinder to agree; rangefinder at or under 0.30 m for 1.5 s disarms; descent command stays within 0.6 m of the pose; pad settle within 0.25 m.
- Relay: a height fault sends range-based height as vision height, with no EKF reference switch; envelope x max 18.5 m (16.5 m cut off the far wall and crashed Me_5).

| Case (final set) | Result | Bar |
|---|---|---|
| Height-fault landing | 0.24, 0.38, 0.41 m | Under 0.75 m. Ef_3 tilted 15.7° on survivor_2: **miss** on tilt |
| Cut safety landing | 0.24, 0.11, 0.10 m | Pass |
| AUTO.LAND | 0.06, 0.09, 0.24 m | Pass |
| Cut + AUTO.LAND | 0.49, 0.03, 0.39 m | Pass |
| Rise after touchdown | 0 of 6 AUTO.LAND runs, 0 of 6 safety landings | No bar; 3 of 6 before the slower land speed |

**Changed from the plan:** the 5-mission pad gate wasn't re-flown on the final configuration. Phase 6's bars cover it with 15 missions. The earlier 5-mission set (2 crashes, 1 safety) is why those fixes were made; none of its results count.

Known limit on both versions: a landing in place can come down on a survivor.

The 1.14.3 control on 7 Nov's code flew 861 s, above the 754 s bar, and its localisation was 0.098 m, above the 0.084 m bar. Those bars come from 29 Oct's code. They stay unchanged.

### Phase 6: 15-mission trial on 1.16.2
Arena `arina_v3_tough_8m`, same runner as `s15_8m` (`bench_eval2.sh`), node code frozen during the run.

| Metric | Bar for 15 runs |
|---|---|
| Crash or flight termination | 0 |
| Normal landings | At least 13 |
| Coverage, normal runs | Median at least 89%, min at least 86% |
| Survivors, normal runs | Median at least 6, min at least 4 |
| Mission time, normal runs | Max at most 754 s |
| Distance from pad, normal runs | Median at most 0.16 m, max at most 0.34 m |
| Localisation error | Median at most 0.084 m |

**A trial fails if any of these is true:** crash, flight termination, safety landing, coverage under
86%, landing over 0.34 m from the pad, or the run never finishes.

**Stop rule:** 3 failed trials in a row stops the batch. Find the cause, fix it, re-check it, then
restart the **whole 15 from run 1**. Runs from before a fix don't count.

A batch that finishes without tripping the stop rule but misses a bar is not a pass. Fix and re-run it,
or report the miss to the user with the numbers.

Limit: 15 runs can only show large differences. Zero crashes in 15 bounds the true crash rate at about
18% (95%).

### Phase 7: switch the default
| Check | Bar |
|---|---|
| Default | 1.16.2; `PX4_SIM_VERSION=1.14.3` still works |
| One mission on each version | Exploration done, no termination |
| Unit tests | All pass |
| README, Jetson guide line 347, first-flight pipeline, `TASK_STATUS.md` | Updated |
| Commit | Only when the user asks |

**Phase 7 result: complete.** 9 Nov. The user accepted Phase 6's misses (pad, localisation, coverage min,
time max) on the evidence of the 1.14.3 reference below, and asked for the switch.

| Check | Result |
|---|---|
| Default | 1.16.2 in `setup_env.sh`, `build_px4.sh`, the LiDAR plugin build and the scripts; `PX4_SIM_VERSION=1.14.3` still selects the old tree, and each choice leaves no path to the other tree |
| Mission on the default (1.16.2) | Pass: 87% coverage, 6 survivors, 510 s, 0.10 m from the pad, normal landing |
| Mission on 1.14.3 | Pass: 91% coverage, 6 survivors, 619 s, 0.22 m from the pad, normal landing |
| Unit tests | 64 mission tree, 25 hardware, 10 config: all pass |
| Docs | README, Jetson guide 7.1, first-flight pipeline 2.4 (sim-tuned values as suggestions), bringup and GCS READMEs |

The 1.16.2 tree is not committed: `simulation/px4_1162_overlay/setup.sh` recreates it.

1.14.3 reference on current code, stopped at 10 of 15 at the user's request: 7 normal / 3 safety / 0 crash.
All 3 safety landings were floor trips that followed wall contact. Its normal runs pass every bar
(coverage 91/87%, pad 0.13/0.24 m, time max 700 s, localisation 0.080 m). 1.16.2 had 0 safety landings
in 15 but lands less accurately and flies closer to walls (10.4 s per run within 0.27 m, against 6.3 s).

## Not changed by this work
FC and Jetson parameters and containers. Simulation results don't replace tethered tests.
