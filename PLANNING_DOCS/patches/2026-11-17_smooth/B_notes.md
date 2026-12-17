# Fix phase B: smoothing the safety guard (17 Nov 2026)

Approved by the user. Diagnosis: `PLANNING_DOCS/jerky_motion_diagnosis_2026-11-17.md`, causes 2 and 3.
Code comments carry the tag `2026-11-17 smooth B`. Not yet flown in a sim batch. The unit tests and the
closed-loop models below are evidence, not a substitute for a batch.

Unchanged: `hard_m` 0.40, `slow_m` 0.85, `gain` 1.2, the push (immediate, latched with `release_m`
0.05), the clamp radius, the 0.5 m step limiter, MISSION_LOST, NON_FINITE, the stale-scan
fallback, and the hold paths. No new failsafe behaviour.

## Files
- `catkin_ws/src/nidar_safety/scripts/clearance.py`: new functions `brake_accel_smooth`,
  `VectorSmoother`, `limit_toward`, `cap_displacement_sectors`, `filter_sectors`,
  `transform_sectors`; `cap_accel` and `cap_accel_sectors` gain an optional `r_hard` argument.
- `catkin_ws/src/nidar_safety/scripts/flight_envelope_guard.py`: 19 parameters (class defaults keep the
  12 Nov behaviour). Also `_update_sectors`, `_pose_consistent`, `_smooth_position`, `_limit_ff`
  and `_world_sectors`. `clearance_brake` is rewritten, and `fuel_cb`, `_diag_row` and `timer_cb`
  are hooked up to the new code.
- `catkin_ws/src/nidar_config/config/mission_config.yaml` (`nidar.guard.clearance` block only, 19 new keys)
  -> `apply_mission_config.py` (generic loop for the new keys) -> `flight_envelope_guard.yaml`.
- Tests: `test_clearance.py` +19, `test_flight_envelope_guard.py` +12. Four existing assertions changed
  from 32 to 37 columns; `rows[24:]` became `rows[24:32]`.

## Changes: old -> new and why

| # | What | Old | New (yaml key) | Why |
|---|------|-----|----------------|-----|
| 1 | Brake law | `v^2/2(d-hard)` above `v_dead` 0.05: on/off, jumps to the cap near hard | `a_req = v^2/2*max(d-hard-v*t_lag, 0.005)`, ramped in between `a_on` 0.6 and `a_full` 1.2 (`brake_a_on`, `brake_a_full`, `brake_t_lag_s` 0.10). Last `brake_dead_s_m` 0.15 m: thresholds shrink to 0 and the brake equals a_req exactly. Capped at `brake_acc_max` 2.0 | Continuous in v and d, no on/off at the dead band. A creep cannot coast into the hard zone |
| 1 | Dead band | 0.05 m/s | 0.15 m/s (`brake_v_dead`), shrinking to 0 over the last 0.15 m | Velocity noise |
| 1 | Direction weight | none | 0 at >= 80 deg, 1 at <= 60 deg between the motion and the wall (`brake_ahead_cos0/1` 0.17 / 0.5). Never applied when hard_m is less than `brake_urgent_ttc_s` 0.35 s away | Side walls in corridors |
| 1 | Brake filter | none | low-pass 0.08 s (`brake_tau_s`), onset 5 m/s^3, release 3 m/s^3 (`brake_jerk_on/off`). Bypassed (raw value at once) when urgent: inside hard_m, or hard_m less than 0.35 s away | Smoothness, without delaying a real stop |
| 2 | Accel FF toward a wall | zeroed below 0.85 | scaled by `(d-hard)/(slow-hard)`, clipped to 0..1 (`accel_ramp: true`) | No step at 0.85 m |
| 3 | Velocity-cap distances | raw per scan | filtered between scans: a closer reading at once; a farther one rises by 0.3 of the difference per scan, at most 0.5 m/s (`cap_alpha_up`, `cap_rise_mps`). Previous filtered sectors are moved with the pose; reset on a pose jump. Hysteresis: an engaged wall stays until slow + 0.05 (`cap_hyst_m`). Clamp, push, brake and yaw cap still use raw sectors | Cap flicker from 2 cm scan noise |
| 4 | Sent position | CLAMP/PUSH: vehicle + clamped/pushed point; otherwise FUEL's point (jumps between the two) | `p_fuel + offset`. The offset blends with 0.25 s (`pos_blend_tau_s`) toward the target: the clamp result, with its toward-wall component limited to the capped speed x 0.1 s (`pos_lead_s`) while the velocity cap binds. Backstops: same `clamp_segment` at hard_m, world bounds, 0.5 m step limiter. PUSH unchanged and immediate | Stop PX4's position term (MPC_XY_P 0.95) from surging against the cap |
| 5 | FF rate limit | none (PX4 offboard applies none) | velocity FF change <= 1.5 m/s^2, accel FF <= 3 m/s^3 (`ff_vel_rate`, `ff_jerk`). If the smoothed value is more toward any wall within slow_m than the command, the command is sent unchanged (slowing, cap engagement and brake onset are never delayed). Off on PUSH, while landing, and with no or a stale scan. World-boundary clamp re-applied afterwards | Guard output jerk |
| 6 | Diag CSV | 32 columns | +`fuel_yaw, sent_yaw, gap_hold, clr_brake_urgent, clr_pos_off_m`. timer_cb hold publishes are logged while armed: `HOLD` / `GAP_HOLD` or `FALLBACK_HOLD`, gap_hold=1 | Batch measurement |

## Evidence
Unit tests: `test_clearance` 46 -> 65 OK; `test_flight_envelope_guard` 84 -> 96 OK.
`nidar_config`: alt_lidar 10 OK; hw_safety 7 with 1 failure that predates this change
(`BAT1_CAPACITY` 10000 != 15000, from the dirty `hardware.yaml` / `nidar_hw.params`, not touched here).

Closed-loop model: the guard in the loop with a PX4-like vehicle (MPC_XY_P 0.95, VEL_P 1.8, 25 deg tilt,
0.05 s lag), 10 Hz scans. Scripts are in the session scratchpad `smoothB/` (not kept).
- Head-on and 30/60 deg approaches, 0.3-1.1 m/s, FUEL ignoring the wall, 72 runs. PX4 model: 0/72 below 0.40 (worst 0.404; 12 Nov
  worst 0.401). Brake alone, with no velocity loop: worst 0.399, 1/72 below 0.40. The 12 Nov brake: worst 0.303, 16/72 below 0.40.
- Pure law at 1.0-1.2 m/s from 0.85 m: speed on reaching hard_m < 0.02 m/s. Old law: 0.20 m/s.
- Corridors 1.1-1.4 m wide with noise: brake state changes per 15 s go from 97-725 to 0-88, accel-FF jerk rms from
  6.9-25 to 0.0-0.6 m/s^3. Closest wall within about 1 cm of the 12 Nov guard (sometimes up to 12 mm closer).
- Clamp switching, FUEL weaving toward a side wall: sent-position steps > 5 cm go from 12 to 0, largest step from
  0.105 m to 0.019 m.

## Risks
- The model is not the sim. A batch against batch k is needed: wall contacts, closest wall, and the smoothness
  metrics, using the new CSV columns. A wall-strike regression is a fail.
- The brake ramps in later for comfortable approaches: below `a_on`, an approach the old law braked
  lightly gets no brake. Protection then comes from the velocity cap, and from the exact brake in the last 0.15 m.
- Feed-forward smoothing changes FUEL's own commands while the scan is fresh: a FUEL stop with no wall
  within 0.85 m is spread out at 1.5 m/s^2.
- The sent position is pulled back along the wall normal while the cap binds. FUEL's command and the vehicle
  can drift further apart, which can trigger the BT "tracking diverged" check more often. Watch for it in the batch.

## Rollback (repo root; never git checkout/stash)
- Config only (keeps the code, restores the 12 Nov behaviour): in `mission_config.yaml` `nidar.guard.clearance`, set
  `brake_v_dead 0.05, brake_dead_s_m 0, brake_a_full 0, brake_tau_s 0, brake_jerk_on 0, brake_jerk_off 0,
  brake_ahead_cos1 0, accel_ramp false, cap_rise_mps 0, cap_hyst_m 0, pos_blend_tau_s 0, ff_vel_rate 0, ff_jerk 0`,
  then run `python3 catkin_ws/src/nidar_config/scripts/apply_mission_config.py`. Each item can be undone this way
  on its own. The only remaining differences are the five extra CSV columns and the HOLD rows.
- Code: `git apply -R PLANNING_DOCS/patches/2026-11-17_smooth/B_guard.patch` (checked with `--check`), then run
  `apply_mission_config.py`. Or `tar xzf PLANNING_DOCS/patches/2026-11-17_smooth/before_B_snapshot.tar.gz`, but only
  if nothing else has edited those seven files since. The snapshot includes the whole `mission_config.yaml`, so
  it would also undo other agents' edits to that file.
