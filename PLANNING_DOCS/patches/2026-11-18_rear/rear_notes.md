# 2026-11-18 rear: rear blind spot of the clearance guard

Owner files: `nidar_safety/scripts/clearance.py`, `nidar_safety/scripts/flight_envelope_guard.py`,
their tests, `nidar_config/config/flight_envelope_guard.yaml` (generated), the
`nidar.guard.clearance` block of `mission_config.yaml`, `apply_mission_config.py` (key pass-through).
Code comments are tagged `2026-11-18 rear`. Builds on round-1 smooth B (kept); nothing of round-2 F.

## Problem

The Mid-360 is pitched 20 deg nose-down. Behind the vehicle its lowest ray is about +13 deg, so a
wall directly behind gives points in the guard's z band (body z -0.30..+0.15 m; the LiDAR origin is
~0.045 m above the odometry body) only within about 0.45 m. Between 0.45 m and slow_m 0.85 m the
guard sees no rear wall at all. Run 20261117_184516 hit a wall at t~494 s while flying backwards.

## Step 1 measurements (simulated scans, batches k / s1 / s2)

Method: the bundles contain no point clouds, so each airborne scan was rebuilt at 10 Hz. The
script ray-casts the Mid-360 (az 1 deg, el -7..+52 deg in 1 deg steps, housing pitched 20 deg,
FAST-LIO body/LiDAR offsets from `apply_mission_config --check`) against the arina_v3_tough mesh.
Mesh walls run vertically from -0.1 to 2.1 m (open top). It uses the ground-truth position and
attitude, then applies the guard crop. The memories are transformed with the LIO pose from
`streams.npz`, so LIO error is included.
31 runs, 164,333 scans, 274 airborne minutes.
Scripts: scratchpad `rear/scansim.py`, `rear/measure.py`, `rear/analyse.py` (see the report).

| | rear sectors 0/11 | rear-side 1/10 | side | front |
|---|---|---|---|---|
| sector-scans with <3 in-band pts (all) | 97.5 % | 50.1 % | 22.0 % | 20.7 % |
| ... of those with a true wall < slow_m | **86.7 %** | 6.1 % | 0.0 % | 0.0 % |
| ... with the 1 s memory | 47.6 % | 2.8 % | 0 | 0 |
| ... with the rear band top 0.30 m | 1.5 % | 0.4 % | 0 | 0 |
| ... with all layers (band + 1 s + rear memory) | 0.1 % | 0.0 % | 0 | 0 |

P(>= 3 in-band points | true rear distance), all batches:

| true d (m) | live 0.15 | top 0.30 | + 1 s memory | all layers |
|---|---|---|---|---|
| 0.35-0.45 | 0.95 | 0.99 | 0.98 | 1.00 |
| 0.45-0.55 | **0.40** | 0.99 | 0.70 | 1.00 |
| 0.55-0.65 | **0.00** | 0.99 | 0.49 | 1.00 |
| 0.75-0.85 | 0.00 | 0.98 | 0.40 | 1.00 |
| 0.95-1.05 | 0.00 | 0.92 | 0.32 | 0.99 |
| 1.15-1.25 | 0.00 | 0.52 | 0.27 | 0.94 |

- The rear wall drops out of the band at **~0.45-0.50 m** (analytically 0.105 / tan 13 deg = 0.45 m).
- The 1 s memory fills about half of the blind rear cases (by turning, when the wall was seen
  ahead less than 1 s before). It hardly helps when flying **backwards**: with the vehicle moving
  >120 deg off the heading, a blind rear wall is present in 23.9 % of scans live and 21.5 % with
  the 1 s memory.
- Backward flight (>120 deg, >0.15 m/s) is 17.2 % of airborne scans. In 26 % of it a rear wall is
  within slow_m.
- FUEL commands (`/planning/pos_cmd`) >110 deg off the true heading: 15.6 % of moving commands,
  speed median 0.45 m/s, p90 0.66, 78 % faster than 0.25 m/s. For >120 deg: 12.7 %, median 0.44.
- The rear memory's distance error filling blind rear sectors is median +0.001 m, p95 |e| 0.022 m
  (1 s memory p95 0.068 m). Apparent "phantoms" (memory < slow_m where the true sector wall is
  > 1 m): 978 of 239,856 sector-scans, of which 955 are the same wall binned into the neighbouring
  sector (LIO vs true yaw). That leaves 23 unexplained.
- Memory size: median 309 cells, p99 566, max 1022 (limit 4000).

Replay of 20261117_184516, 488-494.2 s (rear sector nearest, simulated):
the live 0.15 band loses the rear wall from 0.63 m out. Layers on: the band top 0.30 and the memory
give the true distance within ~3 cm in 15 of 17 samples. At 491.9 s (accelerating backwards,
nose up) the band misses and the memory shows 1.17 m against 0.92 m true (part of the wall not in
memory). From 492.8 s the corner is seen at 0.64 -> 0.53 -> 0.40 m during the final backward run.
On the real run the guard read 0.72-0.79 m at that point.

Memory alone (band top left at 0.15; replay `Bnoup`):
- Blind rear sectors with a wall < slow_m: 8.2 % (live 86.7 %). While flying backwards: 5.2 %.
- P(seen) is 0.89-0.92 for 0.55-0.85 m.
- Error p95 7.5 cm; 0.6 % of fills are > 10 cm too close.
- Backward cap on in 49 % of backward-moving scans.
- In 184516 the memory alone held the corner over 492.2-493.4 s at 0.67-0.78 m against 0.54-0.68 m
  true, i.e. 0.03-0.13 m too far (it held the farther part of the wall). With the band top as well,
  the corner is within 1-2 cm.

So the band top does most of the work. The memory covers what the band misses, mainly nose-up
backward acceleration and walls 1.05-2 m behind. The cap is the last net.

## Design (all neutral-able)

1. **Rear band top** (`crop_scan_rear`): for points with |bearing| >= `rear_cone_deg` 110 the band
   top is `rear_z_max_m` 0.30 instead of 0.15. Justification: the walls are vertical, so the upper
   part of a wall implies the part at rotor height. These are live points with no pose dependence.
   They see a rear wall to ~1.05 m (92-99 % up to 1.05 m). The cost is only false positives from
   overhangs 0.15-0.30 m above the sensor behind the vehicle (beams, low ceilings). The arena is
   open-top with no lintels.
2. **Rear memory** (`RearMemory`): camera_init-frame 2D cells (5 cm). One measured point is kept
   per cell, stamped. It is fed with every scan's live in-band points (after the band change)
   within 2 m, at the LIO pose. Cells are dropped:
   - after `rear_mem_s` 20 s;
   - beyond 2 m;
   - when a live in-band return in the same 2 deg bearing bin lies more than 0.10 m beyond the
     cell ("seen through");
   - beyond 4000 cells (newest kept).
   The guard resets it on a pose jump (`_pose_consistent`, as the 1 s memory), on a scan gap > 1 s,
   and without a pose. Remembered points are merged only for |bearing| >= 110 deg AND 10 deg bins
   with no live point, so they never override a live view. They join `clearance_pts` like the 1 s
   memory: nearest, sectors, clamp, push, brake and velocity cap. Sort/unique on int64 keys, no
   KD-tree.
3. **Backward cap** (`rear_cap_sectors`): for a commanded velocity > `rear_cap_deg` 110 off the
   heading, faster than `rear_cap_mps` 0.25, the guard adds one virtual cap sector
   d = hard + v_cap / gain (0.608 m) along the command direction. This applies when the 30 deg
   sector it points into has < 3 live in-band points and no remembered point beyond slow_m. The
   virtual sector feeds only the velocity cap, the position lead (`cap_displacement_sectors`) and
   the FF limiter's protective check. It never feeds the clamp, push or brake. It is skipped while
   a push is due (d_min < hard, or < hard + release when latched).

Diag CSV: two new columns at the end, `clr_rear_mem_n` (remembered points merged into the last
scan) and `clr_rear_cap` (1 = backward cap on); 37 -> 39 columns.

## Config (mission_config.yaml nidar.guard.clearance -> flight_envelope_guard.yaml)

| key | old | new | neutral |
|---|---|---|---|
| rear_cone_deg | - | 110.0 | (any) |
| rear_z_max_m | (0.15 implied) | 0.30 | 0.15 |
| rear_mem_s | - | 20.0 | 0 |
| rear_mem_voxel_m | - | 0.05 | - |
| rear_mem_radius_m | - | 2.0 | - |
| rear_mem_max | - | 4000 | - |
| rear_mem_clear_m | - | 0.10 | - |
| rear_cap_mps | - | 0.25 | 0 |
| rear_cap_deg | - | 110.0 | - |

These are unchanged: hard_m 0.40, slow_m 0.85, gain, PUSH (latched, release 0.05), MISSION_LOST,
the stale-scan fallback (stale scan = guard inactive, no rear cap), the 1 s memory and all smooth-B
keys. `dist0` stays 0.5.

## Rollback

- Config only (keeps the code, restores 17 Nov behaviour): set `rear_z_max_m: 0.15`,
  `rear_mem_s: 0`, `rear_cap_mps: 0` in mission_config.yaml, then run
  `python3 catkin_ws/src/nidar_config/scripts/apply_mission_config.py` and `--check`. The class
  defaults in the guard are those neutral values too. Each layer can be turned off on its own.
- Code: `patch -R -p1 < PLANNING_DOCS/patches/2026-11-18_rear/rear_guard.patch` from the repo root.
- The `before_rear_snapshot.tar.gz` holds the seven files as they were before this change. It
  restores the whole of mission_config.yaml, so do not use it if others have edited that file since.

## Tests

`test_clearance` 65 -> 75 (10 new: `RearBlindSpotTest`). `test_flight_envelope_guard` 96 -> 103
(7 new `test_rear_*`). Four existing diag-column assertions went 37 -> 39. The closed-loop model
(PX4-like, 10 Hz scans, wall seen ahead, then a 180 deg turn, then FUEL flying backwards and
ignoring the wall; the 2D scan emulates the 0.15 band, so the band top is not credited):

| layers | v0 0.6 m/s | v0 1.0 m/s |
|---|---|---|
| none (17 Nov) | min 0.262 m | through the wall |
| rear memory | 0.427 | 0.442 |
| backward cap only (no memory) | 0.414 | 0.410 |
| memory + cap | 0.427 | 0.442 |

Forward approaches are bit-identical with the layers on and off (0.4605 / 0.479 m).

## CPU (desktop, numpy, 16.6k points per scan, excluding cloud_to_xyz)

- Per scan: old 2.5 ms, new 3.65 ms (+1.1 ms). The new time splits into crop 0.64 ms, 1 s memory
  1.4 ms (more points from the band), rear memory update+query 0.79 ms (p99 1.3-1.6 ms), and nearest
  plus sectors 0.39 ms.
- `rear_cap_sectors` per command: 0.06 ms.
- Jetson Orin estimate (3-4x slower single-thread numpy): +3-4.5 ms per 10 Hz scan, about 4 % of one
  core. **Not measured on the Jetson.**

## Risks

- The replay is a model: scans are ray-cast against the mesh with a regular ray grid, not the
  Gazebo plugin or the real sensor. A sim batch and hardware tests are still needed.
- Band top 0.30 behind: overhangs or low ceilings 0.15-0.30 m above the sensor read as walls
  behind (conservative: clamp, cap, push). The arena is open-top; check the hardware test site.
- The memory depends on LIO. Slow drift under the 0.3 m / 0.15 rad jump test shifts remembered
  walls (replay p95 2.2 cm). A wrongly remembered wall inside hard_m behind would push forward. The
  fixes for that are the 20 s retention and the seen-through clearing.
- Backward cap: in the replay, with the ground-truth velocity standing in for the command, it would
  be on in 7.5 % of airborne scans and 39 % of backward-moving scans (median speed then 0.41 m/s).
  It cannot tell open space behind from unseen space, so backward legs into open rooms slow to
  0.25 m/s. Expect a longer mission and more FUEL tracking-divergence replans. Tune `rear_cap_mps`
  (e.g. 0.35) or set it to 0 if a batch shows it. The memory and the band alone close 99.9 % of the
  measured blind cases.
