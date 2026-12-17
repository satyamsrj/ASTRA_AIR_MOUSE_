# WS-2: guard mechanism change and MAJOR-5 (20 Nov 2026)

Spec: `PLANNING_DOCS/autonomy_fix_plan_2026-11-20.md`, section WS-2. Only the guard's mechanism
changed. `hard_m` 0.40, `slow_m` 0.85, `gain` 1.2 and all FUEL margins are unchanged. The rear cap
and memory are unchanged. Nothing has been flown: there was no simulation, roslaunch, Gazebo or
PX4 run. The unit tests and the closed-loop model below are the only evidence. Whether jerk is
lower needs the WS-4 sim batch.

## Step 1: measurement (existing CSVs)

Script: `ws2_analysis/rank3.py` (and `ws2_analysis/push.py` for the PUSH detail), copied next to these notes. It resamples at 50 Hz and
applies a 0.2 s moving average after each derivative, the same smoothing as
`nidar_analysis/jerk_2026-11-17/history/smooth_metrics.py`. Inputs:
- s3: 4 CSVs from 18 Nov (`flight_envelope_guard_1795014857`, `1795015614`, `1795016342`, `1795017091`).
- s1: 10 CSVs from 17 Nov (`1794910949` to `1794916487`).

**Jerk of each guard modification signal (m/s³, rms near walls, d < 0.85 m):**

| Signal | What it is | s3 | s1 |
|---|---|---|---|
| FUEL command | FUEL's own jerk, for reference | 1.43 | 1.22 |
| Sent command | total sent command (PX4 Kp 0.6 model) | 2.47 | 2.28 |
| dv | d²(sent_v − fuel_v): velocity cap, rear cap, FF velocity limiter | 1.72 | 1.40 |
| dp | 0.6 × d²(sent_p − fuel_p): PUSH, CLAMP, blend | 1.33 | 1.32 |
| brake | d(brake accel) | 1.06 | 1.08 |
| da | accel FF modification | 1.37 | 1.18 |

The "da" signal is no larger near walls than elsewhere. It is mostly the error of estimating
FUEL's accel as d(fuel_v), so it is not ranked.

**Share of the guard-modification jerk energy near walls:**

| Mechanism | s3 | s1 |
|---|---|---|
| Velocity cap (dv) | 38 % | 31 % |
| PUSH/CLAMP position: PUSH | 12.7 % | 18.1 % |
| PUSH/CLAMP position: CLAMP | 7.4 % | 5.1 % |
| PUSH/CLAMP position: blend tail and displacement cap | 2.7 % | 4.8 % |
| Brake | 15 % | 19 % |

**Share of the sent-command jerk energy by row type, s3 (s1 in brackets):**

| Row type | Share of time | Share of sent-jerk energy |
|---|---|---|
| PUSH | 13.7 % | 22.5 % (27.7 %) |
| CLAMP | 12.9 % | 16.3 % (10.9 %) |
| Brake (urgent 3.1 %) | — | 10.8 % (16.3 %) |
| Velocity cap | — | 11.0 % (12.0 %) |
| Rear cap | 4 % | 6.4 % (s3 only; highest dv rms, 3.10) |
| Unmodified | 48 % | 30.6 % |

**PUSH detail:**
- 4.2 episodes/min in s3 and 4.6/min in s1. Median duration 1.2-1.4 s.
- Per-command position steps inside PUSH have a heavy tail: p99 0.19-0.21 m.
- Sum of squared steps inside PUSH is 54 (s3) and 115 (s1). At PUSH entry it is 8 and 20.
- So the setpoint re-anchoring while a PUSH lasts matters more than the entry step.

**Ranking:**
1. Velocity cap.
2. PUSH/CLAMP position corrections.
3. Brake.
4. Blend tail and displacement cap.

Geometric cause: on a flat wall the oblique 30° sectors report the radial direction to the
sector-edge point, not the wall normal. The cap, brake and clamp then limit and deflect motion
along the wall.

## Changes

All changes are behind `clearance_ws2_enable`. The class default is false, which keeps the old
behaviour and the older tests. The shipped yaml sets it to true.

1. **Wall-normal sectors.**
   - `clearance.wall_normal_sectors`: per sector, fit a line to the points within 0.25 m. If the
     fit is a clean line and the foot of the perpendicular has a scan point, the entry becomes
     (perpendicular distance, wall normal). Otherwise (wall end, jamb, pillar, corner) the old
     radial entry is kept. Entries of the same wall are kept once.
   - Guard `_update_sectors` uses it. The scan-to-scan filter moves these entries as lines
     (`transform_sectors(as_lines=True)`).
   - Effect: motion along a wall is no longer capped, braked or deflected.
2. **C1 velocity cap, wall-normal component only.**
   - `cap_speed`: quadratic knee 0.05 m at `hard_m`, the old slope after that (0.03 m/s below the
     old cap), and a smooth rise to no limit over the last 0.20 m before `slow_m`.
   - `soft_limit`: C1 soft minimum with a 0.05 m/s half-width.
   - `cap_velocity_smooth` and `cap_velocity_sectors_smooth` apply them.
   - Below 0.65 m the new limit is never above the old one. Between 0.65 and 0.85 m it is less
     restrictive.
   - `cap_displacement_sectors(cap_shape=...)` follows the same limit. Its displacement allowance
     is now continuous; the old switch jumped by up to the whole lead distance.
3. **PUSH/CLAMP normal-only** (`apply_clearance(walls=...)`).
   - CLAMP removes only the toward-wall excess (`limit_normal`). PUSH adds the outward part and
     clamps the other walls along their normals (`push_normal`). FUEL's along-wall part is kept.
   - `clamp_segment` stays as the backstop. If it still cuts, the old result is used.
   - The rate limit is in step 4. Outward changes stay immediate, so protection is not delayed.
4. **MAJOR-5 position smoothing** (`_smooth_position_ws2`).
   - The PUSH now also goes through the blend.
   - `blend_protective`: the offset is low-passed (tau 0.25 s) and rate-limited (1.0 m/s). Along
     each wall normal, a target that lies further out is taken at once.
   - `restrict_deviation`: the setpoint's deviation from the clearance target never points toward
     a sector wall closer than `slow_m`, nor toward a 30° bin with fewer than 3 recent in-band
     points (live plus memories, which covers the rear blind spot). If the constraints cannot all
     be met, the deviation is dropped.
   - Backstops: a PUSH whose smoothed point fails the segment check sends the push point itself.
     A PUSH is not step-limited, as before.
5. **Brake.**
   - It runs on the wall-normal sectors and judges them at d − v_toward × scan age.
   - Inside `hard_m` it is at least v_n / 0.2 s, so a mm/s creep stops.
   - Why: with one entry per wall the old accidental double-counting of a flat wall is gone. In
     the accel-only worst case the vehicle otherwise crept to 0.387 m; it now stops at 0.398 m.
     The old guard reached 0.3994 m.

## New keys

The keys live in `mission_config.yaml` under `nidar.guard.clearance`, and appear with a
`clearance_` prefix in `flight_envelope_guard.yaml`.

| Key | Default | Off value |
|---|---|---|
| `ws2_enable` | true | false (master flag) |
| `wall_fit_m` | 0.25 | 0 |
| `cap_knee_m` | 0.05 | 0 |
| `cap_blend_m` | 0.20 | 0 |
| `cap_soft_mps` | 0.05 | 0 |
| `push_normal` | true | false |
| `pos_protect` | true | false |
| `pos_rate_mps` | 1.0 | 0 |
| `unseen_min_pts` | 3 | — |
| `brake_in_stop_s` | 0.2 | 0 |
| `fit_margin_m` | 0 since follow-up 2 (was 0.12) | 0 (cap only since follow-up 2) |

- `apply_mission_config.py` learned these keys in its optional-key loop. They were also added by
  hand to `flight_envelope_guard.yaml`.
- `apply_mission_config.py --check` reports 0 values would change. It was not run in write mode,
  because that would also rewrite FUEL's `algorithm.xml`, which another agent is editing; with 0
  drift a write run would have been a no-op anyway.
- No CSV columns were added.

## Tests

Run with `python3 -m unittest`:
- `test_clearance`: 102 OK (was 75; +22 in `Ws2MechanismTest`, +3 fit margin, +2 follow-up 2).
- `test_flight_envelope_guard`: 120 OK (was 108; +8 `test_ws2_*`, +4 fit margin; follow-up 2
  replaced 2 margin tests with 2 brake tests).
- Total: 222 OK.
- `nidar_config` tests: alt_lidar 10 OK, hw_safety 7 OK.

## Follow-up: fit margin (option B, user-approved after the Opus NO-GO)

Why: the Opus review found that contacts in batch i happened at a true centre-to-wall distance of
about 0.23 m, with an approach overshoot of about 0.19 m. A model minimum of 0.43 m is too little.

**What it does.** `fit_margin_m` (default 0.12, 0 = off) is added to `hard_m` for the brake and the
velocity cap only, and only for line-fitted wall entries.
- `wall_normal_sectors(..., with_fitted=True)` returns (d, n, fitted).
- Guard `_update_sectors` builds `clearance_sectors_brake`: fitted entries shifted by −margin,
  searched out to `slow_m` + margin so the cap stays continuous where a shifted wall enters. It
  also stores `clearance_brake_margins`.
- The velocity cap (and its scan filter) and the brake use that list.
- CLAMP, PUSH, the accel cap, MAJOR-5 and radial entries (jambs, posts, corners) keep the true
  distance and plain `hard_m`.

**Brake for margin entries** (`brake_accel_smooth(margins=...)`): max(a1, a2).
- a1 = v²/2·max(s′ − v·t_lag, 0.4·m) stops at `hard_m` + m. It uses a distance floor instead of
  eps, so it is the same continuous formula on both sides of the shifted target.
- a2 is the exact stop at the true `hard_m`.
- The dead band uses the true distance.
- Inside the true `hard_m` the old law applies.
- Why not the plain shift: it turned the margin band into the "inside hard_m" emergency law, which
  bang-banged between both walls of a 1.0 m corridor (model: 486 brake flips, accel jerk 20.8).

**Results (harness approach test):** stop distance ≥ 0.518 m head-on and at 30/60° for 0.6, 1.0
and 1.1 m/s, against the required 0.51. In the accel-only worst case the brake alone still stops
at the true `hard_m` (0.3987 m; the margin is not guaranteed without PX4's velocity loop).

**Door:** a 0.95 m door with 0.15 m reveals passes 0, 3 and 6 cm off centre. Its jambs are not
fitted, so the result is identical with and without the margin.

**fit_margin_m 0** gives the same closed-loop numbers as WS-2 before the follow-up (tested to
1e-4).

**Closed-loop model** (`ws2_analysis/cl.py`; closest wall / flown jerk rms):

| Scenario | Old guard | WS-2, margin 0 | WS-2, margin 0.12 |
|---|---|---|---|
| Head-on | 0.481 / 1.97 | 0.430 / 2.26 | 0.538 / 2.54 |
| 30° | 0.441 / 1.89 | 0.427 / 1.94 | 0.534 / 2.37 |
| 60° | 0.631 / 2.07 | 0.426 / 0.96 | 0.526 / 1.12 |
| Weave | 0.586 / 1.04 | 0.431 / 0.68 | 0.576 / 0.67 |
| 1.0 m corridor | 0.465 / 0.56 | 0.454 / 0.41 | 0.496 / 0.26 |
| 1.1 m corridor | 0.497 / 0.37 | 0.468 / 0.52 | 0.541 / 0.26 |
| 1.2 m corridor | 0.557 / 0.37 | 0.482 / 0.63 | 0.566 / 0.36 |
| Along wall at 0.5 m | 0.500 / 0.42 | 0.457 / 0.39 | 0.500 / 0.38 |

- The reviewer's similar run: 60° 0.550, weave 0.576, head-on 0.548, 30° 0.549, 1.0 m corridor
  0.494.
- Ours are 1-2 cm lower on the approaches because of the continuous (non-emergency) margin brake.
- Approach jerk rises with the margin: head-on 2.54 against 1.97 for the old guard.

**Not done:** the cap shape (it reaches about 0.99 m/s at 0.80 m) was left as it is.

## Follow-up 2: round-B brake restored (after batch s4)

Batch s4 (5 runs, WS-2 on, fit_margin_m 0.12) had 0 safety aborts but worse jerk:
- j_rms median 1.75 against 1.45 in s1.
- Stops 5.7 %. Guard modified 44.5 % of rows.
- The brake was on far from walls (`nidar_analysis/guard_s4/where.py`):

| clr_dmin band | Brake on, s4 | Brake on, s1 |
|---|---|---|
| 0.56-0.70 m | 28 % | 5 % |
| 0.70-0.85 m | 24 % | 2 % |
| beyond 0.85 m | 15 % | 1 % |

- The 0.12 margin gave no measurable extra distance.

**Changes:**
- **Brake:** back to the round-B (17 Nov) smoothed brake, with its dead band, ramp and filter. Its
  input is the wall-normal sectors at their true distances.
  - Removed from the active path: the fit-margin brake law (max(a1, a2)) and the scan-age
    prediction.
  - The guard never passes `margins` any more. The function argument stays in `clearance.py`
    but is unused.
  - Kept: the minimum decel inside `hard_m` (`brake_in_stop_s` 0.2). A test shows it gives
    bit-identical output for every d > `hard_m`.
- **`fit_margin_m`:** default 0 in `mission_config.yaml` and `flight_envelope_guard.yaml`. If it
  is set again it affects only the velocity cap (fitted walls), never the brake.
- **Unchanged:** wall-normal sectors, the C1 wall-normal-only velocity cap, normal-only
  PUSH/CLAMP, MAJOR-5, the rear cap and memory, and `clearance_brake_pair` (now used for the cap
  list only).

**Verification (unit tests):**
- `test_round_b_brake_off_far_from_walls`, head-on (worst direction), shipped parameters: no brake
  at d ≥ 0.70 m for v_n ≤ 0.50, at d ≥ 0.71 m for v_n ≤ 0.55, and at d ≥ 0.76 m for v_n ≤ 0.60.
  - This is the round-B reach itself: its ramp starts at a stopping decel of 0.6 m/s², so
    0.6 m/s first brakes at 0.76 m, and 0.55 m/s brakes slightly (0.018 m/s²) at exactly 0.70 m.
  - So "0 at d ≥ 0.70 for v_n ≤ 0.6" is not true of the round-B brake either.
- `test_in_stop_floor_never_acts_outside_hard`: identical output with and without the floor for
  d > `hard_m`.
- `test_ws2_followup2_brake_is_round_b_outside_hard`: the guard's raw brake equals the round-B
  law (no in-stop floor, no margins) for d 0.42-0.80 m and speeds 0.3-1.0 m/s, and is 0 at
  d ≥ 0.70 m for ≤ 0.5 m/s.
- `test_ws2_followup2_fit_margin_default_off_and_never_in_brake`: shipped margin 0, and the brake
  context holds the true-distance sectors even with margin 0.12 and a 0.05 s old scan.

**Stop guarantees (harness approach test):**
- Head-on: 0.412 m.
- 30°: 0.4043 / 0.4000 / 0.4000 m (0.6 / 1.0 / 1.1 m/s).
- 60°: 0.4001 / 0.3999 / 0.4000 m (0.6 / 1.0 / 1.1 m/s).
- Accel-only worst case: 0.397 m.
- With the rear layers: 0.412 m.

**Closed-loop model** (`ws2_analysis/cl.py`; closest wall / flown jerk rms):

| Scenario | Old guard | WS-2 after follow-up 2 |
|---|---|---|
| 1.2 m corridor | 0.557 / 0.37 | 0.482 / 0.63 |
| 1.1 m corridor | 0.497 / 0.37 | 0.468 / 0.52 |
| 1.0 m corridor | 0.465 / 0.56 | 0.454 / 0.41 |
| Along wall at 0.5 m | 0.500 / 0.42 | 0.457 / 0.39 |
| Weave | 0.586 / 1.04 | 0.431 / 0.68 |
| Head-on | 0.481 / 1.97 | 0.428 / 2.18 |
| 30° | 0.441 / 1.89 | 0.428 / 1.90 |
| 60° | 0.631 / 2.07 | 0.426 / 0.95 |

**Risk:** the closest-wall reduction of WS-2 is back, since there is no margin. In the model the
vehicle gets to about 0.43 m. In s4 the true closest LiDAR distance per run was 0.15-0.23 m, and
0.17-0.28 m in s1. Wall contacts must be checked in the next batch.

## Closed-loop model

These come from the guard test harness model, not the sim. Script: `ws2_analysis/cl.py`.
Values are the closest wall distance and flown jerk rms.

| Scenario | Old | New |
|---|---|---|
| 1.0 m corridor | 0.465 m / 0.56 | 0.454 m / 0.41 |
| Weave near a wall | 0.586 m / 1.04 | 0.431 m / 0.68 |
| 60° approach | 0.631 m / 2.07 | 0.426 m / 0.96 |
| Head-on approach | 0.481 m / 1.97 | 0.430 m / 2.26 |
| 1.2 m corridor | 0.557 m / 0.37 | 0.482 m / 0.63 |

In the 1.2 m corridor the old guard suppressed FUEL's ±0.12 m weave. The new one follows it, and
that weave alone has about 0.57 rms jerk.

## Risks

- **The vehicle gets closer to walls than before.**
  - The old radial sectors over-limited (extra margin by accident). With WS-2 the guard holds
    exactly `hard_m` and lets FUEL slide along walls.
  - Under LIO drift or scan error this is less margin. Check wall contacts and the closest wall in
    the batch. Any strike regression is a fail.
- **MAJOR-5 limits smoothing.**
  - In corridors (both walls < `slow_m`, open ends unseen beyond 2 m) the deviation is nearly
    always dropped, so the setpoint equals the clearance target and its jitter passes unsmoothed
    (model: up to about 5 cm steps).
  - In open space every bin is "unseen", which is conservative.
- **Wall-line fit.**
  - A gap in a wall next to the vehicle (a door) is still a supported foot only if a point lies
    within 8 cm of the foot. Jambs are kept radial.
  - Curved surfaces fall back to radial entries.
  - Cost: about 1.2 ms per scan (3000 points, dev PC).
- **The inside-`hard_m` brake floor** acts only for v_n > 0 inside `hard_m`. It changes nothing
  outside.
- **Hold paths** (`_clearance_hold_xy`) still use the old PUSH/CLAMP.

## How to revert

- **Config only:** set `ws2_enable: false` in `mission_config.yaml` under `nidar.guard.clearance`
  and `clearance_ws2_enable: false` in `flight_envelope_guard.yaml`. This gives the exact pre-WS-2
  behaviour; `test_ws2_flag_off_reproduces_previous_behaviour` checks that.
- **Code, WS-2 only:** `patch -R -p1 < PLANNING_DOCS/patches/2026-11-20_autonomy/ws2_only.patch`.
  Check first with `--dry-run`.
- **Full diff of these files against HEAD** (it also contains the earlier uncommitted rear and
  smooth work): `ws2_guard.patch`. Its state before WS-2 is `ws2_before.diff` /
  `ws2_before_snapshot.tar.gz`. The tarball also restores the whole `mission_config.yaml`.
