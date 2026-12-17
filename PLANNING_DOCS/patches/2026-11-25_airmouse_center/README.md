# AirMouse: guard clearance measured from base_link (staged, NOT applied)

Date: 2026-11-25. Staged while a sim batch was running, so nothing inside /home/developer/NIDAR
was edited, built or launched. Everything below is in this folder.

- `center.patch`: unified diff against the CURRENT working tree (with the uncommitted AirMouse
  files), paths `a/catkin_ws/...`. Checked with
  `cd /home/developer/NIDAR && git apply --check -p1 /home/developer/nidar_analysis/airmouse_center/center.patch`, which passed. It has not been applied.
- `staging/`: the patched copies at repo-relative paths, plus the copied generator inputs (no
  meshes) so `apply_mission_config.py` and the nidar_config tests run there.
- `orig/`: pristine copies of nidar_safety and nidar_config, taken before any edit.

## Problem

The guard gets its points from `/cloud_registered_body`. Every clearance distance (sectors,
velocity cap, push, clamp, brake, rear cap, rear memory, pos_stop) was measured from that
frame's origin, the odometry body (the Mid-360 IMU). On the AirMouse that point sits
(0.08014, 0.02329) m from base_link, so at hard_m = 0.40 m:

| direction | base_link to wall | guard rim (r 0.245) to wall |
|---|---|---|
| rear (before) | 0.40 - 0.080 = 0.320 | 0.075 |
| front (before) | 0.40 + 0.080 = 0.480 | 0.235 |
| any direction (after, flag on) | 0.400 | 0.155 |

The x500 offset is (-0.00475, 0.02329) and the F450 offset is (0.02825, 0.02329). Both keep the
flag off and behave exactly as before.

## Frame reasoning (sign and rotation)

1. FAST-LIO's body frame has its origin at the Mid-360 IMU and the same axes as base_link: FLU,
   rolling and pitching with the vehicle. `imu_to_body_R` (generated as the mount-pitch rotation,
   see `nidar_sim_airmouse_mid360.yaml` and `apply_mission_config.py generate_profile`) undoes
   the 14.2 deg housing pitch. The setpoint conversion already assumes this: it subtracts
   R_z(yaw)·b, with no extra rotation.
2. `body_offset_in_base` = b is the body origin expressed in base_link. A point therefore maps as
   **p_base = p_body + b**, a pure translation with no rotation. In the 2D clearance plane the
   guard uses p + (bx, by).
   - Wall behind at body x = -0.40 maps to base x = -0.32.
   - Wall ahead at +0.40 maps to +0.48.
   - A side wall's line slides along itself and keeps its distance. Only by moves it: +0.023 m
     on the left, -0.023 m on the right.
3. Commands (`cmd_b` = setpoint - pose_w), velocities and accelerations are displacements and
   rates. A constant body-frame translation leaves them unchanged at fixed yaw, so the guard
   outputs keep their current frames. The setpoint shift via body_offset (fuel_cb, about L1776)
   is untouched.
4. Where per-scan results are carried between scans in the shifted frame (`_update_sectors`
   `transform_sectors` of the filtered cap sectors), the pose must be the base_link pose:
   **P_base = P_body - R(yaw)·b** (`_clr_pose_c`). A unit test checks that shift-then-transform
   with base poses equals transform-then-shift with body poses. With the body pose the error
   would be about |b|·Δyaw.

## What changes (flag `clearance_center_on_base`, class default False)

**flight_envelope_guard.py**
- New class default `clearance_center_on_base = False` and `_CENTER_PARAMS`, read in `__init__`
  like the other clearance keys.
- `_process_scan`: the crop (`body_half_m` box, `r_min`, z band, rear cone) and both point
  memories still run in the IMU frame, as before:
  - `_remember_and_merge_scan`: "live coverage per sector" is about the sensor.
  - `RearMemory`: its see-through clearing casts rays from the sensor.
  
  After them, with the flag on and a non-zero offset, `clearance_live_pts` and `clearance_pts`
  are replaced by new arrays shifted by +(bx, by). Nothing stored in the memories is shifted.
  `clearance_near`, all sectors, the cap, clamp, push, brake, rear cap, pos_stop,
  unseen_dirs, the GCS feed and the diag `clr_dmin` all use the shifted arrays, so they now
  measure from base_link.
- `_update_sectors` uses `_clr_pose_c()`, which returns `_body_pose_c()` when the flag is off.
- New helpers `_clr_center_xy()` and `_clr_pose_c()`. The flag is a no-op when b_xy = 0.

**Config**
- `mission_config.yaml`:
  - `guard.clearance.center_on_base: false` (default).
  - `vehicle_profiles.airmouse_mid360.guard.clearance.center_on_base: true`. This is the
    profile's only guard override; no margins change.
- `flight_envelope_guard.yaml`: `clearance_center_on_base: false`.
- `apply_mission_config.py`: `'center_on_base'` added to the optional clearance key tuple.
- `flight_envelope_guard_airmouse_mid360.yaml`: gains `clearance_center_on_base: true`.
  **I generated this by running the staged `apply_mission_config.py` inside `staging/`**; it was
  not edited by hand. That run changed only this file. A second `--check` reports
  `0 value(s) would change`.

hard_m, slow_m and every other margin are unchanged. The x500 and F450 generated files are
unchanged; their overlays do not get the key.

## Tests (all run from staging/, nice -n 19)

| suite | before | after |
|---|---|---|
| test_flight_envelope_guard | 128 OK | 137 OK (+9) |
| test_clearance | 118 OK | 122 OK (+4) |
| nidar_config/test (discover, includes test_vehicle_profiles) | 44 OK* | 45 OK |

\*In staging, the nidar_config suite needs the copied generator inputs and an empty stand-in
directory for the detector model path that `test_hw_safety_params` checks exists. The repo
itself was not run.

New tests:
- **(a) Flag off.**
  - The existing 128 and 118 tests pass unchanged.
  - Flag off with the AirMouse offset still sees a 0.40 wall at 0.40, with no push.
  - Flag on with a zero offset returns the identical array object.
  - Differential check (scratch, not in the patch): seven closed-loop scenarios were run on the
    ORIGINAL vs the STAGED guard with offset (0,0,0) and with (0.08014, 0.02329, 0.06073), flag
    off: corridor legacy/WS-2, front approach WS-2, 30 deg approach, rear memory, rear cap, and
    stop fix with live scans. Sent positions, accelerations, brake, dmin, final points, sectors,
    cap sectors and the GCS snapshot were all **bit-identical**. Positive control: flag on gives
    32 differences.
- **(b) Flag on, offset (0.08, 0).**
  - Rear wall at LiDAR distance 0.40 gives d = 0.32, the normal points forward, and the code is
    `CLEARANCE_PUSH` with the hold point moved forward. The same case with the flag off does
    not push.
  - Front wall at 0.40 gives 0.48.
  - Left and right walls at 0.40 give 0.400 (within the 2.5 cm point spacing).
  - With the AirMouse offset: left gives 0.423 and rear gives 0.3199.
  - Sectors and the GCS feed report the base_link distances.
  - The memories store unshifted points.
  - `_clr_pose_c` equals body - R(yaw)·b.
- **(c) Closed-loop backward approach** at a wall seen before a 180 deg turn, with the AirMouse
  offset and the shipped yaml (rear layers on). The model flies base_link to the sent setpoint.
  The test asserts base_link ≥ hard_m with the flag on and < hard_m with it off. Measured:

  | v0 | flag | base_link dmin | rim gap |
  |---|---|---|---|
  | 0.6 m/s | off | 0.347 | 0.102 |
  | 0.6 m/s | on | 0.429 | 0.184 |
  | 1.0 m/s | off | 0.362 | 0.117 |
  | 1.0 m/s | on | 0.440 | 0.195 |

  The zero-offset reference gives body dmin 0.427 and 0.442, so flag on reproduces the x500
  margin about base_link.
- **(d) Setpoint conversion.** A free-space command with yaw 0.7 sends the same target with the
  flag off and on, equal to FUEL's position - R(0.7)·b.
- **nidar_config.** The `test_margins_unchanged` assertion changed from "no guard key in the
  profile" to "the guard override is exactly `{clearance: {center_on_base: true}}`". A new
  `test_guard_overlay_centre_on_base` checks: AirMouse true, default false, F450 overlay has no
  key, no slow_m override.

## Expected effect (AirMouse)

- At hard_m, base_link stays 0.40 m from walls in every direction, which leaves 0.155 m to the
  guard rim.
  - Rear: was 0.075 m, now about 2x.
  - Front: was 0.235 m, now 0.155 m. The front is allowed 0.08 m closer than before.
- slow_m works the same way: the slow-down starts 0.08 m later in front and 0.08 m earlier
  behind.
- x500 and F450: no change. Flag off is bit-identical in the differential check above.

## Risks / not verified

- **No simulation run.** These are unit and closed-loop model results only, and simulation does
  not replace a hardware test. An AirMouse sim batch, with ground-truth landing and wall-contact
  checks, is needed before relying on it.
- **FUEL still plans around the odometry body** with inflation 0.40, isotropic about the IMU.
  The guard is now centred 0.08 m behind that point:
  - Behind the vehicle the guard wants the body ≥ 0.48 m from a wall (FUEL allows 0.40), which
    can mean more CLAMP/PUSH events when FUEL routes with a wall close behind.
  - In front the guard allows the body to come within 0.32 m.
  
  Watch clearance event counts and door/corridor progress in the batch.
- **The front margin is smaller than before** (0.235 to 0.155 m rim gap). This is the same as
  every other direction and the same as the x500, but it is a real reduction in front.
- **Small terms ignored:**
  - Yaw-change term (R(ψ_cmd) - R(ψ))·b in the commanded displacement: |b|·Δψ, a few mm at
    the 0.5 rad/s near-wall yaw cap.
  - ω×b in velocities: ≤ 0.04 m/s at 0.5 rad/s.
  - The flag-on pose-jump check for the cap-sector carry now uses base_link poses. That adds
    ≤ |b|·0.15 rad ≈ 0.012 m on its 0.3 m threshold.
- **Crop unchanged.** `r_min` 0.20 and the `body_half_m` box are still about the LiDAR, so a wall
  closer than 0.20 m to the LiDAR (0.12 m behind base_link) is not seen, as before. That is deep
  inside the vehicle anyway.
- **Meaning of `clr_dmin` / feed `d` changes for the AirMouse.** With the flag on they become
  base_link distances. Analysis scripts that compare them with LiDAR-relative numbers need to
  know this.
- **Frame assumption.** That `/cloud_registered_body` axes equal base_link axes rests on the
  generator code and the FAST-LIO yaml comments (`imu_to_body_R` = mount rotation). I did not
  re-read the FAST-LIO C++ source. The existing setpoint conversion makes the same assumption.

## Apply (when the user says so, after the batch)

```
cd /home/developer/NIDAR
git apply --check -p1 /home/developer/nidar_analysis/airmouse_center/center.patch
git apply -p1 /home/developer/nidar_analysis/airmouse_center/center.patch
python3 catkin_ws/src/nidar_config/scripts/apply_mission_config.py --check   # expect 0 changes
```

Rollback: `git apply -R -p1 center.patch`. Alternatively, set
`vehicle_profiles.airmouse_mid360.guard.clearance.center_on_base: false` and regenerate.
