# Jerky motion: root cause and staged fix (21 Nov 2026)

Staged only. Nothing in `/home/developer/NIDAR` was edited, built or launched. Patch: `jerk_fix.patch`
(this folder). `git apply --check` from the repo root passes against the current dirty tree (HEAD 8460fa15).
Analysis scripts are in `analysis/`. Each one takes a single run, and every number below comes from them.

## 1. Root cause (single, dominant)

**The guard's clearance brake puts large, unfiltered deceleration pulses straight into PX4's
acceleration feed-forward. It fires 20-28 times a minute because the planned path sits on the guard's
hard line.**

- `clearance_brake()` (flight_envelope_guard.py ~L1014) adds the brake to `acceleration_or_force`
  after the FF cap. PX4 passes acceleration FF almost directly to attitude: the gain is ~0.6-1.1 and
  the lag is 0.12 s (table below).
- The law in `clr.brake_accel_smooth` (clearance.py ~L294) is `a_req = v_n^2 / (2 max(s - v_n t_lag, eps))`
  with `eps = 0.005 m`. This is singular at the hard line: a 0.15 m/s creep 1.5 cm outside hard_m asks
  2.25 m/s^2, capped at 2.0.
- In exactly that regime the brake is "urgent" (`s <= 0` or `s/v_n < 0.35 s`), and the urgent path
  does `sm.reset(raw)`. That bypasses the 0.08 s low-pass and the 5/3 m/s^3 limits, so the
  near-singular, 10 Hz-scan-stepped raw value is what PX4 receives.
- The arena's median clearance is 0.42 m (algorithm.xml comment at `obstacles_inflation`). FUEL plans
  with inflation 0.40, which equals the guard's `hard_m` of 0.40. The vehicle is inside hard_m on
  10-14 % of guard rows, so the urgent path, which was meant to be rare, is the normal case.

### Why the previous fixes did not remove it
| Fix | Landed in HEAD? | Works as intended? | Why j_rms stayed ~1.40 |
|---|---|---|---|
| A: hand-over bridge, replan_time, blend, yaw cap (c44b5599) | yes | **yes**. Logs show `replan_time 0.200 s (from /exploration_node/fsm/replan_time)`. Average FUEL command speed across 575 switches goes 0.49 -> 0.45 m/s (no dip). Only 17 bridges, and 1 in 171125 | The velocity command never reached the airframe as jerk. Its unique R^2 for ground-truth jerk is 0.000-0.007 |
| B / F guard smoothing (754dffd9 + config) | yes | non-urgent brake: **yes** (raw rate p99 3.0 m/s^3) | It exempts the urgent path, and that path carries 94-97 % of the brake's jerk energy |
| WS-2 (in_stop_s, dead band 0 inside hard_m) | yes | as designed | It makes inside-hard braking more frequent. 47-57 % of urgent rows are inside hard_m |

History agrees. Batch i (12 Nov, guard plus accel FF, **no brake**: brake_rms 0.000 in 20261112_064107)
had j_rms 1.10. Batch k (brake added, 20261112_095201 brake_rms 0.236) had 1.43, and every batch since
is 1.39-1.75 (runs_table.md, audit report).

## 2. Evidence (4 runs; sources `analysis/*.py`, guard CSV picked by `smooth_metrics.find_guard`)

All jerk figures use the smooth_metrics window and pipeline (50 Hz, 0.2 s MA, horizontal).

| metric | 20261121_111449 | 20261121_165501 | 20261121_171125 | 20261120_153024 (s6) | script |
|---|---|---|---|---|---|
| gt j_rms (m/s^3) | 1.369 | 1.420 | 1.397 | 1.379 | accff.py |
| jerk carried by the accel FF (rms) | 1.292 | 1.370 | 1.542 | 1.095 | accff.py |
| of which brake term (rms / energy share) | 1.203 / 87 % | 1.285 / 88 % | 1.494 / 94 % | 0.927 / 72 % | accff.py |
| velocity-command jerk (rms) | 2.102 | 1.982 | 1.881 | 1.882 | accff.py |
| R^2 of gt jerk on accel-FF jerk (lag, gain) | 0.48 (0.12 s, 0.73) | 0.51 (0.12, 0.74) | 0.51 (0.14, 0.65) | 0.52 (0.12, 0.91) | accff.py |
| unique R^2: brake / rest of accel FF / velocity cmd | 0.383 / 0.103 / 0.000 | 0.420 / 0.132 / 0.002 | 0.445 / 0.086 / 0.001 | 0.338 / 0.155 / 0.007 | accff.py |
| % guard rows urgent; urgent episodes/min | 5.9 %; 23.8 | 7.0 %; 27.6 | 7.1 %; 24.7 | 4.3 %; 20.2 | brake2.py |
| % of brake jerk energy within 0.25 s of urgent rows | 96.2 | 97.1 | 97.6 | 94.3 | brake2.py (inside + outside-only) |
| raw brake rate p99: urgent vs non-urgent (m/s^3) | 138 vs 3.0 | 136 vs 3.0 | 154 vs 3.0 | 131 vs 3.0 | brake2.py |
| % rows with clr_dmin <= hard_m (0.40) | 10.7 | 13.4 | 14.0 | 10.4 | brake2.py |
| est. gt j_rms with no brake at all (bound) | 1.083 | 1.121 | 1.065 | 1.107 | nobrake.py |
| **est. gt j_rms with this fix (t_min 0.1)** | **1.268** | **1.318** | **1.250** | **1.310** | tmincf.py |

Other sources checked (111449 unless noted):
- **Near wall vs open.** clr_dmin < 0.85 m on 93.7 % of the time, holding 96.3 % of gt jerk energy
  (decomp.py). There is almost no open space, so this split cannot discriminate.
- **Turns.** |yaw rate| > 0.5 rad/s covers 25 % of the time and 31 % of the energy (decomp.py). That is a
  weak effect. The yaw cap of 0.8 rad/s is active.
- **Hand-over reseeds (secondary).** There are 33 command position jumps > 0.2 m (median 0.65 m, max 1.86),
  all at trajectory switches. They come from `[FSM] Trajectory tracking diverged ... replanning from real
  odometry` (26 times, and 37 in 171125) followed by `not blended` (36, and 32 in 171125). Windows of
  [-0.2, +1.5] s around them hold 12.4 % of gt jerk energy in 9.6 % of the time, so they are a minor
  contributor (probe2.py).
- **Guard modification.** pct_mod is 44 %, and the guard's velocity delta jerk is 1.95. However, the
  velocity channel does not explain gt jerk (unique R^2 about 0). PX4's velocity loop absorbs it.
- **Spectrum.** gt jerk energy is 93 % below 2 Hz (68 % in 0.5-2 Hz). The brake's jerk is 64 % in 1-2 Hz (brake.py). These
  are the pulse envelopes (episode p50 0.26 s, p90 0.77 s), not 10 Hz noise.
- **Note:** the bundle `ekf` vx_c/vy_c columns are body-frame (mavros odom twist). Their correlation with
  d(x_c)/dt is -0.27. The scripts differentiate position instead.

Caveat: the "est." rows are a linear counterfactual. The model regresses gt jerk on the brake,
rest-of-FF and velocity-command jerk at a 0.12 s lag, then swaps in the modified brake. It is open
loop, so it does not capture fewer re-approaches or bounces. Treat it as an order of magnitude, not a
prediction.

## 3. What changed (`jerk_fix.patch`, 7 files)

- `nidar_safety/scripts/clearance.py`: `brake_accel_smooth(..., t_min=0.0)`. The stopping-distance floor
  becomes `max(s - v_n t_lag, eps, v_n * t_min)` in the main law and in both fit-margin terms. As a
  result `a_req <= v_n / (2 t_min)` near the hard line. **t_min = 0 gives exactly the old law** (tested
  on a grid).
- `nidar_safety/scripts/flight_envelope_guard.py`: new param `clearance_brake_t_min_s` (class default 0.0,
  loaded via `_JERK_PARAMS`) passed to the brake.
- `nidar_config/config/mission_config.yaml`: `nidar.guard.clearance.brake_t_min_s: 0.1`.
- `nidar_config/config/flight_envelope_guard.yaml`: `clearance_brake_t_min_s: 0.1`. The generated line
  matches what `apply_mission_config.py` writes.
- `nidar_config/scripts/apply_mission_config.py`: key added to the optional clearance key list.
- Tests: `test_clearance.py` gets `BrakeTminTest` (7 tests) and `test_flight_envelope_guard.py` gets
  `test_jerk_fix_brake_t_min_caps_the_creep_brake`, which runs the shipped config with WS-2 through
  `fuel_cb`.

Unchanged: hard_m 0.40, slow_m 0.85, brake_acc_max 2.0, urgent detection and its filter bypass,
in_stop_s 0.2, velocity cap, CLAMP/PUSH, position protection, FUEL, PX4 and FC params.

## 4. Safety

- A fast approach keeps full authority. For `v_n >= 2 a_max t_min = 0.4 m/s` the brake is identical
  (tested).
- The brake is never larger than before (tested, `brake(t_min) <= brake(0)` on a grid).
- A creep is stopped over `v_n * t_min` instead of `v_n^2 / (2 a_max)`. The worst open-loop extra
  travel is **1.0 cm**, at v_n = 0.2 m/s (tested). The F450 margin hard_m - prop reach is
  0.40 - 0.345 = 5.5 cm. PX4's own velocity loop (MPC_XY_VEL_P_ACC) also decelerates and is not
  credited here.
- Inside hard_m the in_stop_s floor (`v_n / 0.2 = 5 v_n`) is unchanged and equals the new cap (5 v_n at
  t_min 0.1). Behaviour inside the hard zone is therefore the same scale as WS-2 intended.
- This **is** a bounded softening of the brake in the creep regime (at most 1 cm). It is not a change to
  any hard limit. If the reviewer rejects that, set `brake_t_min_s: 0` and behaviour is bit-identical to
  today.
- Observation for the reviewer: in 111449 the vehicle reached clr_dmin 0.350 m with the current law
  (episode at sim t ~113.3 s, `analysis/episodes.py 20261121_111449 20`). The brake output there was 0
  because the PUSH accel already exceeded a_req. The brake is not what keeps the vehicle off walls in
  those cases.

## 5. Expected effect

Linear estimate: j_rms falls by 0.07-0.15, to roughly 1.25-1.32, from 1.37-1.42 (table). The ceiling
for any brake-only change is about 1.07-1.12 (no-brake bound, same as batch i at 1.10). Closed-loop
effects (smaller pulses, so less bounce off the wall) may add more. **Not verified in sim.**

## 6. How to verify (after the current batch)

1. `git apply jerk_fix.patch` from the repo root. Python only, so no build is needed. Run the tests:
   `python3 -B catkin_ws/src/nidar_safety/test/test_clearance.py` (109 OK) and
   `python3 -B catkin_ws/src/nidar_safety/test/test_flight_envelope_guard.py` (121 OK).
   Note: `pytest` is not installed, so these run directly with `python3`.
2. Run a batch of N >= 10 on the same arena and vehicle as the baseline (F450, arina_v3_tough).
3. Per run:
   - `smooth_metrics.metrics(run)` gives j_rms, mean_v, pct_stop, sent_j_rms and pct_mod.
   - `analysis/brake2.py run` gives urgent %, episodes/min and raw rate.
   - `analysis/accff.py run` gives brake jerk rms and unique R^2.
4. Pass criteria:
   - median j_rms <= 1.30 against today's 1.37-1.42
   - median brake jerk rms <= 0.9 against 1.20-1.49
   - **no increase in wall contacts or SAFETY aborts**: ground-truth wall distance (audit truewall.py),
     clr_dmin p1, landing by ground truth versus the pad (per the run-monitoring rule)
   - mean_v within ±10 %
5. If j_rms does not move, the next candidates, in order:
   - (a) credit PX4's velocity-loop deceleration in the brake's `have` term. The estimate is a further
     -0.05 to -0.08 (credit.py, k = 0.9), but it depends on MPC_XY_VEL_P_ACC on the real FC.
   - (b) the FSM odometry reseeds (`kMaxTrackingError` 1.0 m, 26-37 per run, about 12 % of jerk energy).
   - (c) the planning-path vs hard_m geometry. Inflation cannot rise: per the algorithm.xml notes, 0.45
     quantises to 0.50 and severs the arena.

## 7. Rollback

`cd /home/developer/NIDAR && git apply -R /home/developer/nidar_analysis/fix_2026-11-21/jerk/jerk_fix.patch`
(round trip verified on a scratch copy). Alternatively, config only: set `brake_t_min_s: 0` (or
`clearance_brake_t_min_s: 0`). With t_min 0 the code reproduces the old law exactly.

## Files

- `jerk_fix.patch`: the patch.
- `catkin_ws/...`: patched copies.
- `orig/catkin_ws/...`: pre-patch copies of the working-tree files (21 Nov ~17:40).
- `analysis/`:
  - `decomp.py`: masks and spectra
  - `probe1.py`: hand-over continuity
  - `probe2.py`: lag and reseed windows
  - `accff.py`: accel-FF and brake regression
  - `brake.py`, `brake2.py`: urgent split
  - `replay.py`: urgent rate-limit variants. These gave little. The edge rate is not where the energy
    is, and the deficit grows.
  - `credit.py`, `clipcf.py`, `tmincf.py`, `nobrake.py`: counterfactuals
  - `urgent_ctx.py`, `episodes.py`
  - `r_111449.json`
