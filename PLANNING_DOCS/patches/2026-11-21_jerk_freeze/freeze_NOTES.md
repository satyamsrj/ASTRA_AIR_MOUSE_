# Map freeze: root cause and staged fix (2026-11-21)

Staged only. Nothing in /home/developer/NIDAR was edited, built or launched. The analysis ran under
`nice -n 19`, one job at a time. Scripts are in `scripts/`. Every number below gives its source.

## 1. Root cause (proven on 13 runs)

**FAST-LIO publishes its odometry and its registered cloud with two different vertical datums.
When FAST-LIO's internal z diverges, the cloud reaches FUEL shifted by 13-37 m vertically. Every
point then lands outside FUEL's map, so the map stops changing although it still integrates
10 scans/s.**

How it happens:

1. `publish_odometry()` (FAST_LIO/src/laserMapping.cpp, around L1075-1095) overwrites
   `pose.position.z` with the rangefinder-pinned height `g_pinned_height_camera_init` whenever a
   fresh TFmini sample exists. So `/Fast_LIO/odometry`, the relay, `/mavros/vision_pose/pose` and
   FUEL's ray origin (`/map_ros/pose`) all carry the pinned z, which matches ground truth.
2. `publish_frame_world()` builds `/cloud_registered` with `RGBpointBodyToWorld()`, which uses the
   raw `state_point.pos(2)`. The pin is not applied there.
3. The state-z pin (ZPIN block, around L1737-1746) corrects the state only while
   `|dz| < zpin_max_correction` (1.0 m by default). If a vertical runaway pushes the residual past
   1 m in one step, the pin stops acting and nothing brings the state back. The divergence latches
   and the state sinks to between -13 and -37 m. One episode in 20261117_111428 also went to
   +6.4 m.
4. FUEL receives (pinned pose at the true height, cloud 13-37 m below it). Every point falls below
   the map floor (z 0.3), so `SDFMap::inputPointCloud` projects it onto the floor boundary as a
   free endpoint. The rays from the sensor (which flies at the bottom of the 0.5 m box slab) go
   steeply down and leave the slab within centimetres. Not one voxel in the box changes.
5. `/sdf_map/health` measures integration only (`last_update_time_` is set right after
   `inputPointCloud`), so it reported 10 Hz and "ok" throughout. The BT 45 s return reads
   `update_age_s`, so it never fired.

Nothing is wrong inside the FUEL map pipeline itself (map_ros/sdf_map raycast, bounds, sync,
caches). I read those code paths and found no latch. The defect is the vertical inconsistency
between FAST-LIO's two outputs, combined with the latching pin.

## 2. Evidence

### 2.1 Integration continued, content stopped (20261121_171125)
- FUEL log `logs/runs/20261121_171125/raw/fuel.log.gz`, `[map_health]` lines: `cloud 10.0 Hz pose
  10.0 Hz sync 10.0 Hz upd 10.0 Hz ... ret oom 178 empty 0 ... ok` throughout 335-590 s.
  `ret oom` stayed at 178, so the camera was always inside the map.
- `streams.npz` `/sdf_map/coverage`: free 503633 / occ 34234 / unk 271473, identical in every
  2 s sample from 334.6 s to 588.8 s, while the vehicle flew about 140 m across the arena (LIO and
  gt tracks). The first change was at 590.78 s (unk 271193).
- The same `/cloud_registered` still carried new information. `lidar_map_2d` (rosout.log in
  `~/.ros/log/8266e37c-e5ce-11f1-bfa5-e8653825591d/`) went from 79,997 free cells at 327.7 s to
  96,467 at 587.7 s. Its wall cells fell from 7,429 to 3,697, because the points left its z band.
- Without a freeze, the map is never static while the vehicle moves. The share of identical 2 s
  coverage steps while moving is 0.00 in 8460fa15 runs 20261120_162449 and 20261121_174948, and
  0.00-0.09 in the Oct runs (`scripts/flicker.py`). Even hovering at (7.7, 4.1) in 20261121_173710
  (593-641 s), free and occ flicker by ±40-280 cells per 6 s.

### 2.2 The cloud's z diverged exactly when the map froze
`raw/fast_lio.log.gz` `[ZPIN] range_z (published) / state_z (used for the cloud)`, 171125:

| t (s) | range_z | state_z | note |
|---|---|---|---|
| 327.97 | 1.274 | 0.630 | pin still inside its 1 m window |
| 330.08 | 1.025 | 0.365 | |
| 331.06 | | | LIODIAG `vel=2.914` m/s (true speed about 0.4 m/s): vertical runaway |
| 332.09 | 1.182 | -2.605 | dz 3.787 > zpin_max_correction 1.0, so the pin stops acting |
| 334.18 | 1.127 | -7.251 | coverage changes for the last time at 334.58 |
| 428 | 1.225 | -22.443 | minimum offset in the run: -23.7 m |

`scripts/zdiv_vs_freeze.py`: time in flight when the map was flat (identical coverage for 20 s or
more), split by whether |state_z - range_z| was above 0.8 m:

| run | divergence episode (start s, length s, worst offset m) | flat windows (start, length) | P(flat \| offset > 0.8) | P(flat \| offset <= 0.8) |
|---|---|---|---|---|
| 20261121_171125 | 332, 385, -23.7 | (335,254) | 0.84 | **0.00** |
| 20261121_165501 | 247, 259, -15.6 | (249,70) (321,74) (433,22) (457,42) | 0.79 | **0.00** |
| 20261121_173710 | 139, 323, -16.0 | (159,54) (229,90) (329,84) (427,24) | 0.78 | **0.00** |
| 20261120_153024 | 262, 610, -36.7 | (264,386) (652,234) | 0.99 | **0.00** |
| 20261120_144932 | 297, 213, -25.3 | (298,172) | 0.80 | **0.00** |
| 20261120_181012 | 330, 131, -20.1 | (333,34) (369,90) | 0.92 | **0.00** |
| 20261120_075644 | 328, 408, -32.9 | (330,46) (378,366) | 0.99 | **0.00** |
| 20261117_111428 | 98, 71, -13.8 | (117,46) | 0.54 | **0.00** |
| 20261112_072242 | 480, 168, +3.1 | (492,162) | 0.92 | **0.00** |
| 20261029_122230 | 313, 342, -13.5 | (318,107) (427,114) | 0.64 | **0.00** |
| 20261029_170021 | 116, 284, -16.0 | (159,52) (227,42) (273,102) | 0.69 | **0.00** |
| 20261109_092123 | 413, 55, +1.3 | (414,40) | 0.71 | **0.00** |
| 20261121_172417, 20261121_174948 (no freeze) | none | none | - | 0.00 |

- The first flat window starts after the offset leaves the ±0.8 m band: 1-5 s after in 8 of
  the 12 runs, and 12-43 s after in 072242, 111428, 173710 and 170021.
- No flat window ever occurs while the offset is within the band. Within an episode, P(flat) is
  below 1, because the content still changes briefly when the offset swings back through
  moderate values or when walls erode near the vehicle.
- Correction to the freeze history: freezes already happened on 29 Oct (122230, 170021) and on
  9 Nov.
- The 171125 "recovery" at 590 s happened while the offset was still about -5.9 m. occ fell
  (34234 -> 32878), meaning walls eroded near the vehicle. That was artefact, not exploration.
- The published odometry stayed correct during the divergence: LIO minus gt z was a constant
  0.35-0.37 m from 300 s to 630 s (streams.npz `lio` vs groundtruth.npz). So PX4 and the planner
  flew normally, and only the cloud consumers broke. `flight_envelope_guard` clearance uses
  `/cloud_registered_body` and is not affected.
- Healthy runs also carry a smaller version of the same inconsistency. |dz| has p90 0.42 / 0.50 m
  and max 0.72 / 0.68 m in 172417 / 174948. In a 0.5 m map slab this already shifts part of every
  scan out of the box.

### 2.3 Why freezes start around 250-340 s
This part is not proven. The onset is a vertical-velocity runaway: LIODIAG `vel` reached 2.9 m/s
at 331 s in 171125, with z as the weakest direction (`weak=(0,0,±1)`). The accelerometer-bias
estimate grows over the flight: LIODIAG `ba` median was 0.267 before the freeze and 0.344 during
it, and ZPIN showed `ba=0.4070` at onset. A slowly accumulating bias would explain the time
clustering. laserMapping.cpp L280-288 already documents this mechanism ("state sank 0.7 m below
the rangefinder ... velocity ran to 45 m/s") and the `mapping/zrow_enabled` EKF z-row that was
added for it. That row defaults to **false** and is not set in nidar_sim_f450_mid360.yaml.
To settle the trigger, log `state vz`, `ba_z` and `dz` at 10 Hz (LIODIAG) around onset.

## 3. Changes (freeze_fix.patch, 7 files)

| file | change |
|---|---|
| `catkin_ws/src/FAST_LIO/src/laserMapping.cpp` | **Root-cause fix.** `publish/cloud_z_align` (default true): `/cloud_registered` is shifted by (pinned z - state z) under the same condition `publish_odometry()` uses, so the cloud and the odometry share one datum. A throttled WARN fires when the shift exceeds `zpin_max_correction`. **Optional anti-latch** `mapping/zpin_reanchor_s` (default **0 = off**): if the residual stays beyond the window for this long, state z is re-anchored to the pin and vz is set to 0. |
| `catkin_ws/src/fuel/fuel_planner/plan_env/include/plan_env/map_ros.h`, `src/map_ros.cpp` | **Correct detection.** The content signature (free/occ/unk of the coverage sweep) and the path travelled since its last change go into `/sdf_map/health` as `content_age_s`, `content_moved_m`, `content_frozen` (true at 30 s or more and 3 m or more; params `map_ros/content_freeze_s`, `map_ros/content_moved_m`, 0 disables). `fault` becomes `"map_content_frozen"`, with one ERROR line on entry and a WARN on recovery. Diagnostic fields `scan_pts` and `scan_inmap_z_frac` give the share of the last cloud inside the map z range: about 0 when the cloud is shifted out. The `[map_health]` log line shows `content <s> s <m> m inz <frac>`. The existing `frozen`/`update_age_s` semantics and the FSM freeze guard are unchanged. |
| `catkin_ws/src/nidar_mission_bt/src/nidar_mission_bt/{cache,behaviours,params}.py` | The BT 45 s return (`map_frozen_return_s`) also fires when `content_age_s >= 45` and `content_moved_m >= map_frozen_min_moved_m` (new, default 3.0, 0 disables), with a note "content unchanged ...". The reason string stays 'FUEL map frozen'. If the content fields are missing (older FUEL), only `update_age_s` is used, as before. Invalid content fields read as unknown and are not counted as bad health. |
| `catkin_ws/src/nidar_mission_bt/test/test_mapfrozen.py` | 11 new tests (`TestMapContentFrozen`), including the 171125 signature. |

Both C++ files pass `g++ -fsyntax-only` against the Noetic, PCL 1.10 and Eigen headers. No
catkin build was run and nothing was written to the repo.

## 4. Test results
- BT, staged code copied to a scratchpad: test_mapfrozen 19/19 OK, test_tree 12/12, test_active
  105/105, test_wallfix 41/41. pytest is not installed, so the files ran under unittest; they are
  unittest-based.
- The new tests on the **unpatched** BT: 2 failures and 3 errors. The 171125 signature does not
  trigger a return, which confirms the old check was blind to this freeze.
- Offline replay of the new detector (`scripts/replay_detector.py`: coverage stream plus LIO
  path):
  - It fires in all 8 listed freeze runs. Examples: 171125 flag at 365 s, BT return at 381 s;
    165501 at 281 / 295 s; 153024 at 296 / 310 s.
  - In a stride-8 sweep of 64 bundles it flags 7 runs. All 7 have a confirmed z divergence:
    122230, 170021, 092123, 072242, 191056, 153911, 173710.
  - 12 other non-freeze runs, including 172417, 174948, 103750, 111449 and Oct runs, show 0 flags.
  - Every flagged run had a confirmed z divergence, so no false positive was found. The 57
    unflagged bundles of the sweep were not checked for divergence.

## 5. Expected effect
- With `cloud_z_align` on, FUEL's map keeps updating through a FAST-LIO z divergence, so these
  freezes should disappear. `lidar_map_2d` and `survivor_detector` get a consistent cloud as well.
- Healthy runs change slightly. The cloud moves vertically by |dz| (p90 about 0.45 m) toward the
  odometry datum, so more of each scan should land in the slab. Coverage per metre may rise. Map
  content near walls will differ from earlier runs.
- If a freeze has any other cause, the content detector reports it within 30 s, and the BT
  returns home after 45 s of no content change with at least 3 m of travel.
- The z divergence itself stays unless `zpin_reanchor_s` is set or `mapping/zrow_enabled` is
  enabled. x/y stayed usable during divergence in the logged runs: 171125 LIO-gt xy error was
  0.1-0.5 m.

## 6. Risks
- Pinned-height glitches now move the cloud. When the TFmini obstacle-step logic misjudges a
  box under the vehicle, the pinned z steps by about 0.2-0.6 m, and that step now appears in the
  cloud as well as the odometry, which already had it. Watch `[FAST-LIO] ... shifted` WARNs and
  wall doubling in map.npz.
- FAST-LIO's ikd-tree is unchanged and still built in the raw-state datum (internal consistency
  is kept). Only the published cloud is shifted.
- The re-anchor option (off by default) changes the estimator. After a re-anchor the scans no
  longer match the map points added during the divergence, which can cause temporary
  registration errors. Test it in a separate A/B before enabling.
- The content detector depends on the 2 s coverage timer. If that timer stalls, content_age
  grows. That is acceptable, since the BT also needs `content_moved_m >= 3` and EXPLORATION. A
  fully explored map flown over known space for 45 s or more: the replay shows that noise flicker
  normally prevents identical steps (no flag in any run without a divergence), but verify after
  the align change.
- Hardware: the same code path exists on the Jetson image. Sim results do not replace a hardware
  check.

## 7. Verification plan (run only after the current batch finishes)
1. `cd /home/developer/NIDAR && git apply --check /home/developer/nidar_analysis/fix_2026-11-21/freeze/freeze_fix.patch`,
   then `git apply ...`, then build `fast_lio`, `plan_env` (exploration_manager links it) and
   `nidar_mission_bt`.
2. BT unit tests: `python3 catkin_ws/src/nidar_mission_bt/test/test_mapfrozen.py` (and the
   other three test files).
3. A 10-run batch on the same F450 profile (8460fa15 plus the patch). For each run:
   - `scripts/zdiv_vs_freeze.py <run>`: count the divergence episodes. They can still happen, but
     the shift WARN must appear.
   - `audit.py`-style freeze metric (map.npz identical for 30 s or more over 3 m or more) and
     `scripts/flicker.py`: expect 0 freezes, and identical-while-moving below 0.05.
   - `/sdf_map/health` `scan_inmap_z_frac` should stay well above 0 during divergence episodes,
     and `content_frozen` should stay false.
   - Coverage and landing must be checked against ground truth (run-monitoring rule), not
     "touchdown confirmed".
4. Optional A/B, 5 runs each: `mapping/zpin_reanchor_s: 1.0` vs `mapping/zrow_enabled: true`, to
   remove the divergence itself. Compare divergence episodes, LIO-gt xy error, and crash or drift
   trips.
5. Detection-only check: apply with `publish/cloud_z_align: false`. In a run with a divergence,
   the health must turn `content_frozen` about 30 s after the freeze starts, and the BT must
   return at 45 s.

## 8. Rollback
`cd /home/developer/NIDAR && git apply -R /home/developer/nidar_analysis/fix_2026-11-21/freeze/freeze_fix.patch`,
then rebuild. Without a rebuild, run-time switches are available: `publish/cloud_z_align: false`
(FAST-LIO), `map_ros/content_freeze_s: 0` (FUEL), `map_frozen_min_moved_m: 0` (BT).

## Files in this folder
- `freeze_fix.patch`: unified diff, applies with `git apply` from the repo root (checked with
  `git apply --check`).
- `catkin_ws/...`: patched copies at repo-relative paths. `orig/catkin_ws/...`: the unpatched
  copies the diff was made from. They were byte-identical to the repo when the patch was made.
- `scripts/`:
  - `zdiv_vs_freeze.py`: offset vs flat windows.
  - `flicker.py`: identical-step timeline.
  - `replay_detector.py`: offline detector replay.
  - `census.py`, `unk_geom.py`, `path_unknown.py`, `frontier_geom.py`, `recover_cells.py`,
    `plot_freeze.py`, `yaw_vs_freeze.py`, `z_vs_freeze.py`, `fuelwin.sh`: exploratory, kept for
    traceability.
