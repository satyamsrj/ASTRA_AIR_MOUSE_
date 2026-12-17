# maze15 — new sim arena from "Arena 15x15m New.STL" (26 Nov 2026)

Staged outside the repo while a sim batch was running. Nothing in /home/developer/NIDAR was
edited, built or started. Deliverable: `maze15.patch` (apply after the batch).

## TL;DR — read before activating

1. **The door is at a corner, not mid-wall.** The only opening is at the west end of the
   south wall. You can't keep the arena centred on the origin *and* put the door at (0, -7.5).
   So the patch registers **two keys for the same model**:
   - `maze15` (recommended): the footprint is centred on the origin (±7.5), like every other
     arena, so `guard.explore`/`guard.mission` (x ±7.25) and the FUEL box cover the whole
     maze. The door is at **(-6.975, -7.5)**, which is 6.975 m west of the pad at (0, -9.5).
     The pad stays where it is. The BT/EDM read the door from `entry.center`, but this
     pad-to-door offset has **never been flown in sim (UNTESTED)**.
   - `maze15_door_at_pad`: this is what you asked for. The door is at (0, -7.5) and the
     maze extends north to y = +7.5. It sits at **x -0.525 … 14.475**, so the guard/FUEL
     boxes (x ≤ 7.25, effective ≤ 7.05) **cut off the east half**. Nothing per-arena changes
     those boxes. Don't use this key unless `guard.explore` and `guard.mission` are changed
     first. I did not change them.
2. **It fails the rules on two counts** (`verify_competition_specs.py` FAIL):
   - the narrowest corridor is **0.90 m** clear (the rule is ≥ 1.0 m),
   - the walls stand **2.338 m above the floor slab** (the rule is ≥ 2.438 m / 8 ft). The 2.54 m
     figure is the height from the bottom of the mesh, and that includes a 0.20 m slab.
3. **For the AirMouse with 0.40 inflation on 0.05 m cells the fit is marginal.** With an ideal
   map there is 1 free cell across a 0.90 m lane and 2 across the door. If LiDAR hits land one
   cell in front of the wall face, there are 0 free cells and the maze splits into pockets
   (1–92 % reachable from the door, depending on grid alignment). **Flagged.**

## Source mesh (verified)

- Binary STL, 984 facets. sha256 `6e38330246d6dae281324fc6516d9b537bac279cc53103a3a0e785cf84320a23`.
- Units are mm and Y is up. Extents: x 0..15000, y 0..2538.4, z 0..15000. Every face is
  axis-aligned.
- Floor slab: y 0..200 mm (top at 200, 221.3 m² of top face). The interior walls run from
  y = 100 (sunk into the slab) to 2538.4. The outer walls run from 0 (or 200) to 2538.4.
- Walls are **50 mm thick** on a 1 m grid. Each wall sits on one side of its grid line or the
  other, so the clear widths are 0.90, 0.95 and 1.00 m. Wall-top footprint is 11.16 m², which
  leaves 213.84 m² of free floor.
- **Gaps in the outer boundary.** I rasterised the wall-top faces exactly (10 mm, cell centres)
  and checked all four sides:
  - x = 0 side: none
  - x = 15 side: none
  - z = 0 side: none
  - z = 15 side: **one gap, x 50 … 1000 mm = 0.95 m clear.** It runs from the inner face of the
    x = 0 outer wall to the end of the z = 15 wall.

## Conversion and placement

- `meshes/maze15.stl` is the source mesh converted once by `convert_stl.py`. The mapping is
  (x, y, z)mm → (x, −z, y)/1000, which is a +90° rotation about X. det = +1, so the facet
  winding is kept: all 984 recomputed normals agree with the source's rotated normals.
  Vertices are snapped to 0.1 mm to remove float32 noise. The new header starts "NIDAR", so the
  verifier won't misread it as ASCII. Converted extents: x 0..15, y −15..0, z 0..2.5384 m.
  The source side with the opening (mesh z = 15) becomes the **south** side.
- Link pose in `model.sdf` is `-7.5 7.5 -0.10 0 0 0`. It recentres the footprint on the origin
  and puts the **slab top at z = 0.10**, the same floor height as arina_nidar and arina_v3_tough.
- Collision is the mesh itself, with friction mu = mu2 = 1.0 (as on the other arenas). The
  visual is the same mesh plus the `NIDAR/VenueFloorArena` textured plane 1 mm above the slab
  (world z 0.101), so optical flow has features to track.
- **Verified in world coordinates through the verifier's own loader** (`tools/verify_placement.py`):

  | key | model_pose | world bbox | floor | wall top | door (clear) | door centre |
  |---|---|---|---|---|---|---|
  | `maze15` | (0, 0, 0) | x −7.5..7.5, y −7.5..7.5, z −0.1..2.4384 | z 0.10 (slab top) | 2.4384 | x −7.45..−6.50 at y = −7.5 | **(−6.975, −7.5)** |
  | `maze15_door_at_pad` | (6.975, 0, 0) | x −0.525..14.475, y −7.5..7.5 | 0.10 | 2.4384 | x −0.475..+0.475 at y = −7.5 | **(0.0, −7.5)** |

  In both cases the north, east and west outer walls are continuous, and the south wall is
  continuous apart from the door.

## Corridor and door widths (from the mesh, true face-to-face)

- Narrowest corridor: **0.90 m**. Every corridor is 0.90, 0.95 or 1.00 m wide; the free floor
  whose minimum axis width is each of these comes to about 31 m², 43 m² and 24 m². Some open
  areas are 1.9–2.0 m wide.
- Door: **0.95 m**. The lane behind it (x −7.45..−6.50 in `maze15`) is also 0.95 m.
- Connectivity: a disc of radius 0.45 m (0.90 m wide) reaches the whole maze from the door. At
  radius 0.46 m the maze splits into 9 components. So 0.90 m is the binding passage.

## Competition-spec verifier (`verify_competition_specs.py --arenas-only`, staged)

Output is in `verifier_maze15.txt`. The results are identical for `maze15` and
`maze15_door_at_pad`:

| check | result | measured |
|---|---|---|
| footprint ≤ 15 × 15 m | PASS | 15.00 × 15.00 m |
| wall height ≥ 8 ft (2.438 m) | **FAIL** | 2.338 m above the slab top (p10 = median = max) |
| corridor width ≥ 1.0 m | **FAIL** | "the entry itself is narrower than 1.0 m" (this returns early) |

The check returns early on the corridor FAIL, so the remaining checks never run. To get them I
ran `tools/verifier_probe.py`. It calls the same `check_arena` with the corridor rule lowered;
this is a probe only, and the rule file is not changed. Output is in `verifier_probe.txt`.

| check | result |
|---|---|
| walls axis-aligned (modular grid) | PASS (100 %) |
| entry = exit defined | PASS (south wall, (−6.97, −7.50), 0.95 m) |
| room size 2 × 2 m | MANUAL |
| net on top | INFO |
| corridor at probe rule 0.86 m | PASS (199.3 of 201.8 m² reachable). At 0.88–0.90 it FAILs because of the verifier's 2 cm seal and raster tolerance. This is consistent with the 0.90 m measured above. |

## Planner fit (AirMouse, `VEHICLE=airmouse_mid360`) — nothing changed

- Inputs: inflation 0.40 m, `map_resolution` 0.05 m. SDFMap uses `inf_step = ceil(0.40/0.05)` = 8
  cells with a spherical kernel (sdf_map.cpp:449). Guard rim radius is 0.2452 m;
  collision_radius is 0.322 m.
- Continuous: free width − 2 × 0.40 is **0.10 m** for a 0.90 m lane, **0.15 m** for the door and
  0.95 m lanes, and 0.20 m for 1.00 m lanes.
- Discrete, at 0.05 m (`tools/planner_fit.py`), free cells across a straight lane:

  | lane | ideal map, generic alignment | ideal, faces on cell edges | hits spill 1 cell into the lane |
  |---|---|---|---|
  | 0.90 m | **1** | 2 | **0** |
  | 0.95 m (door) | 2 | 3 | 0–1 |
  | 1.00 m | 3 | 4 | 1–2 |

- 2D flood from the door with the ideal map: 100 % connected at every alignment tested, with
  44–55 m² of free cells after inflation. With one spill cell: 22–32 m² free, 9–56 components,
  and 1–92 % reachable from the door. **FUEL does get a free centre line, but it is a single
  cell (5 cm) in every 0.90 m lane. LiDAR noise, LIO drift or map alignment can close it.**
  This is my 2D model, not a sim run (UNVERIFIED in sim).
- Other config that also binds in 0.90/0.95 m lanes. I did not change any of it; it is listed
  so you can decide:
  - guard `clearance.hard_m` 0.40: a centred vehicle is 0.45 m from each wall in a 0.90 m lane,
    so it is 0.05 m from the hard limit. `release_m` 0.05 means it never gets above
    hard + release. Because d is always below `slow_m` 0.85, the speed toward a wall is capped
    everywhere.
  - entry: `target_door_width` 1.90 (the door is 0.95). `corridor_half_width` 0.45 and
    `align_tolerance` 0.20 are both above half-door − collision_radius = 0.475 − 0.322 =
    **0.153 m**. `align_release` 0.25 is above the lane half-width margin.
    `door_min_width` 0.80 is OK.
- Physical gap for a centred vehicle (rim 0.2452): 0.205 m per side in a 0.90 m lane, 0.23 m
  in the door.

## ArenaField (`nidar_qa/scripts/arena_clearance.py`, staged; it works for both keys)

- `maze15`: field is (852, 851) at 2 cm, origin (−8.5, −8.5). Distances to the wall: door centre (−6.975, −7.5) **0.47 m**;
  (−6.975, −7.0) 0.47; door lane (−6.975, −5.0) 0.47; mid 0.90 m lane (−3.0, −6.2) **0.43 m**
  (true 0.45, the field subtracts half a cell); 1.00 m lane (6.0, −4.2) 0.49.
- `maze15_door_at_pad`: field (852, 851), origin (−1.525, −8.5). Door (0, −7.5) 0.47; mid lane (3.975, −6.2) 0.43.
- The pad (0, −9.5) is outside the field (field margin 1 m), so its value is clamped and
  means nothing.
- Survivors. `maze15` uses the global placements and `maze15_door_at_pad` carries the same
  spots shifted by +6.975 m. All six land on corridor centre lines, 0.43–0.49 m from the
  nearest wall, so none are in a wall. Their 0.3 × 0.3 × 0.5 m collision boxes sit below cruise
  height. Note that the maze has no "rooms" as such, so placement suitability was **not**
  otherwise judged.

## Generator, tests (staged, nice -n 19)

- `nidar_config/test/*.py` (unittest; pytest isn't installed): alt_lidar_geometry 10/10 OK,
  hw_safety_params 7/7 OK, vehicle_profiles 28/28 OK. To get these to run I copied two PX4 build
  airframes and the detector model dir into staging, matching the repo. They are not part of
  the patch.
- `apply_mission_config.py --check` with the staged config (active still `nidar_arena`):
  0 values would change.
- Temporary copy with `arena.active: maze15`, `--check`: 2 changes:
  `algorithm.xml map_ros/arena_area_m2 143.0 -> 213.8` and `nidar_competition.world`
  regenerated with `arena=maze15`. The world diff is only the include (`maze15`, pose 0 0 0).
- Temporary copy with `active: maze15_door_at_pad`: the same 2 changes. The world include has pose
  `6.975 0 0` and the six survivors are shifted by +6.975 in x. The temporary copies were deleted.
- No generator or test code changes were needed. The generator only reads `model_name`,
  `model_pose`, `measured.free_area_m2` and optional `survivor_placements`.

## What the patch contains

`maze15.patch` (git binary patch, a/ b/ against the current working tree; checked with
`git apply --check -p1`):

- M `catkin_ws/src/nidar_config/config/mission_config.yaml`: adds the `maze15` and
  `maze15_door_at_pad` entries after `nidar_arena`. `arena.active` is **not** changed.
- A `catkin_ws/src/nidar_sim/models/maze15/{model.config, model.sdf, meshes/maze15.stl}`
- A `PLANNING_DOCS/patches/2026-11-26_maze15/{README.md, convert_stl.py}` (this file and the
  converter)

## Activate (after the batch)

```bash
cd /home/developer/NIDAR
git apply --check -p1 /home/developer/nidar_analysis/arena_maze15/maze15.patch
git apply -p1 /home/developer/nidar_analysis/arena_maze15/maze15.patch
# per batch: set nidar.arena.active: maze15 in catkin_ws/src/nidar_config/config/mission_config.yaml
python3 catkin_ws/src/nidar_config/scripts/apply_mission_config.py   # world + arena_area_m2
python3 catkin_ws/src/nidar_config/scripts/verify_competition_specs.py --arenas-only --arena maze15
```

GAZEBO_MODEL_PATH already includes `catkin_ws/src/nidar_sim/models`, so no build is needed for
the model.

## Revert

```bash
cd /home/developer/NIDAR
# switch arena.active back first (e.g. nidar_arena) and re-run apply_mission_config.py, then
git apply -R -p1 /home/developer/nidar_analysis/arena_maze15/maze15.patch
```

Reverting removes the model dir, the PLANNING_DOCS folder and the two config entries. The
`~/.cache/nidar/clearance/maze15*.npz` ArenaField caches are outside the repo and safe to delete.

## Unverified

- No Gazebo, PX4 or FUEL run of either key. Not checked:
  - Gazebo loading or rendering of the mesh, including the visual of the slab under the ground
    plane,
  - the Mid-360 returns,
  - the entry with the door 6.975 m from the pad,
  - FUEL's real map in 0.90 m lanes.
- The planner-fit figures come from a 2D model of SDFMap inflation, not from the live map.
- Room size (2 × 2 m) and suitability of the survivor spots were not judged.
- Simulation does not replace hardware tests.

## Files here

- `maze15.patch`: the deliverable.
- `staging/`: a partial repo mirror holding the edited and new files plus what the tools need.
- `tools/`: `convert_stl.py`, `exact_occ.py`, `widths.py`, `verify_placement.py`,
  `planner_fit.py`, `verifier_probe.py`, `stl_stats.py`.
- `verifier_maze15.txt`, `verifier_probe.txt`, `maze15_topview.png`: placed top view, door
  in green.
