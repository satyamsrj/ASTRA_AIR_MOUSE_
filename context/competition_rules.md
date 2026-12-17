# Competition rules and spec verification

The competition rules below are the source of truth for the arena and drone. **Every arena or drone added to
the project must be verified against them before it is used for trials** (user rule, 22 Nov 2026).

- Machine-readable limits and the declared real drone: [competition_specs.yaml](competition_specs.yaml)
- Verifier: `catkin_ws/src/nidar_config/scripts/verify_competition_specs.py`
- Verification log: at the end of this file (append one entry per new or changed arena or drone)

## Key numbers

| Item | Limit | Source |
|---|---|---|
| All-up weight | <= 10 kg, everything included | 2 |
| Airframe | no commercial market-ready / ready-to-fly complete airframe | 2 |
| Propeller guards | required, fully covering the propeller operating area | 2 |
| Arena footprint | <= 15 m x 15 m | 3 |
| Corridor clear width | >= 1 m, uniform across the arena | 3 |
| Height clearance | 8 ft (2.438 m) in corridors and all rooms, at all times | 3 |
| Room size | 2 m x 2 m (l x b) | 3 |
| Layout | modular grid; uniform corridor widths and grid dimensions; layout may not be disclosed in advance | 3 |
| Entry / exit | the same designated point | 3 |
| Top | covered with a net (GPS-denied, indoor) | 3 |
| Setup time | <= 5 min (drone, GCS, comms) | 4 |

## How to verify a new arena or drone

1. **Arena:** add it under `arenas:` in `catkin_ws/src/nidar_config/config/mission_config.yaml` (model, pose,
   entry), then run, from the repo root:
   `python3 catkin_ws/src/nidar_config/scripts/verify_competition_specs.py --arena <key>`
   For a model that is not registered yet: `--model catkin_ws/src/nidar_sim/models/<name>/model.sdf`.
2. **Drone (sim):** add the vehicle profile, then run `... verify_competition_specs.py --vehicles-only`.
   **Drone (real):** update `real_drone:` in `competition_specs.yaml` (AUW, airframe, guards, guard outer radius),
   then run the same command.
3. Paste the result table into the verification log below with the date and the git commit.
4. An arena with any **FAIL** is not used for trials or results unless the user explicitly decides
   otherwise; record that decision in the log. **UNKNOWN** never counts as a pass.
   **MANUAL** items (room size) are checked by eye and the outcome written in the log.

What the verifier measures (from the Gazebo collision geometry, 2 cm raster): the wall bounding box;
wall height above the floor slab (10th percentile of wall cells); whether every place at least 0.6 m wide is
reachable from the entry through passages at least 1.0 m wide (calibrated on synthetic doors: 1.00 m always
passes, 0.98 m or less always fails, 0.99 m depends on alignment); wall alignment to x/y; the entry block. It warns
when walls are much taller than the netted venue (the sim LiDAR would see wall the real one will not), and that
the sim has no net or prop-guard geometry. Sim vehicle mass is summed from the SDF and its included models.

## Rules (verbatim, as provided by the user on 22 Nov 2026)

**2. Drone Configuration & Weight Constraints**
- Use of commercially available market-ready or ready-to-fly complete drone airframes shall not be permitted.
- The combined all-up weight of the deployed drone, including batteries, onboard systems, sensors, communication
  equipment, payload mechanisms, and any other component, must not exceed 10 kg.
- The drone must be equipped with propeller covers or guards that fully protect the propeller operating area.

**3. Arena, Grid & Mission Environment**
- The mission shall be conducted within a covered, maze-like indoor arena representing corridors, rooms, turns,
  junctions, and enclosed spaces within a damaged building.
- The total maze/arena size shall not exceed 15 m x 15 m.
- The arena shall be designed on a modular grid structure. The top of the indoor space will be covered with a net.
- Each corridor shall have a uniform clear width of at least 1 metre and a vertical clearance of at least 8 feet
  to allow safe drone navigation within the maze.
- The top of the arena shall be covered to simulate an indoor / GPS-denied environment.
- The arena shall include the same designated entry point and exit point.
- The standard room size shall be 2 m x 2 m (l x b).
- The height clearance in corridors and all rooms at all times shall be 8 feet.
- Corridor widths and grid dimensions shall remain uniform across the arena.
- The exact internal layout of the maze may not be disclosed to teams before the mission.

**4. Mission Planning, Execution & Autonomy**
- Teams shall be provided a maximum setup time of 5 minutes to position and prepare the drone, Ground Control
  Station, communication systems and associated equipment before the mission begins.
- The drone must begin the mission from the designated entry point.
- After the mission is initiated, the drone must autonomously:
  - enter the maze;
  - navigate through the indoor environment;
  - identify corridors, turns, junctions, rooms and obstacles;
  - detect survivors;
  - identify the grid coordinate or grid box in which each detected survivor is located;
  - simultaneously generate and continuously update a 2D map of the explored area during flight;
  - tag each detected survivor within the relevant grid coordinate or grid box on the generated map;
  - proceed toward the designated exit point;
  - exit the maze safely.

(Section 1 and anything after section 4 were not provided.)

## Current status (22 Nov 2026)

| Arena / drone | Status | Why |
|---|---|---|
| arina_nidar | **valid** (room size MANUAL) | 15 x 15 m, walls 2.44 m, all space reachable through >= 1 m passages |
| nidar_arena | **valid** since 22 Nov fix (room size MANUAL) | was a 0.88 m pinch; wall stub shortened 0.20 m, now 1.02 m corner to corner |
| arina_v3_tough | **INVALID** (user, 22 Nov) | walls 2.00 m < 8 ft; also passages < 1 m near (-2.18, 6.35) and (-6.92, -4.46) |
| arina_v3_tough_8m | **FAIL: corridor width** + WARN | same layout as arina_v3_tough; 8 m walls are unrealistic under a net at ~8 ft |
| sim x500_mid360 | pass (WARN no guards) | 3.25 kg; collision radius 0.270 m leaves 0.230 m each side in 1 m |
| sim f450_mid360 | pass (WARN no guards) | 2.80 kg; collision radius 0.345 m leaves 0.155 m each side in 1 m |
| sim airmouse_mid360 | pass (guards PASS) | 2.80 kg; collision radius 0.322 m leaves 0.178 m each side in 1 m; guard collision cylinders r 0.097 (25 Nov) |
| sim airmouse2_mid360 | pass (guards PASS) | 2.80 kg; collision radius 0.342 m leaves 0.158 m each side in 1 m; guard collision cylinders r 0.105 (3 Dec, Air_Mouse.STL) |
| real drone | **incomplete** | AUW 3.5 kg and custom airframe pass; prop guards deferred by the user (22 Nov: "add later") |

## Verification log

### 2026-11-22: first run, all registered arenas and vehicles (repo HEAD 8460fa15 + uncommitted)
Command: `python3 catkin_ws/src/nidar_config/scripts/verify_competition_specs.py` (39 checks: 4 FAIL, 2 UNKNOWN,
3 WARN, 4 MANUAL). The nidar_arena pinch was confirmed by hand from the mesh face positions (corner-to-corner
sqrt(0.668^2 + 0.574^2) = 0.88 m). The user declared arina_v3_tough invalid (height clearance 8 ft; mesh walls 2.00 m).

| item | check | result | measured |
|---|---|---|---|
| arena arina_nidar | footprint <= 15 x 15 m | PASS | 15.00 x 15.00 m |
| arena arina_nidar | wall height >= 8 ft | PASS | p10 2.440 m |
| arena arina_nidar | corridor width >= 1.0 m | PASS | 185.9 of 188.1 m2 through >= 1 m passages (rest: pockets < 0.6 m wide) |
| arena arina_v3_tough | wall height >= 8 ft | FAIL | 2.000 m |
| arena arina_v3_tough | corridor width >= 1.0 m | FAIL | 1.7 m2 near (-2.18, 6.35), 0.2 m2 near (-6.92, -4.46) |
| arena arina_v3_tough_8m | wall height | PASS + WARN | 8.00 m (unrealistic under the net) |
| arena arina_v3_tough_8m | corridor width >= 1.0 m | FAIL | as arina_v3_tough |
| arena nidar_arena | footprint / height | PASS | 14.99 x 15.00 m, 2.440 m |
| arena nidar_arena | corridor width >= 1.0 m | FAIL | 4.0 m2 near (-5.07, -1.23) behind a 0.88 m pinch |
| all arenas | axis-aligned, entry = exit | PASS | 100 % axis-aligned; entry on the south wall |
| all arenas | room size 2 x 2 m | MANUAL | not yet checked by eye |
| sim x500_mid360 | mass, 1 m fit | PASS | 3.25 kg, 0.230 m each side |
| sim f450_mid360 | mass, 1 m fit | PASS | 2.80 kg, 0.155 m each side |
| sim airmouse_mid360 | mass, 1 m fit, guards | PASS | 2.80 kg, 0.178 m each side, guards modelled (25 Nov) |
| sim airmouse2_mid360 | mass, 1 m fit, guards | PASS | 2.80 kg, 0.158 m each side, guards modelled (3 Dec) |
| real drone | AUW, airframe | PASS | 3.5 kg declared, custom build |
| real drone | prop guards, 1 m fit with guards | UNKNOWN | not declared |

### 2026-11-22: nidar_arena gap fixed (user request)
The hanging wall stub at x -1.677..-1.377 (from the north wall) was shortened by 0.20 m: its south end face moved from
y -0.886 to y -0.686 (18 vertices in `catkin_ws/src/nidar_sim/models/nidar_arena/meshes/mapdraw.stl`, normals unchanged,
54 bytes differ). Corner-to-corner gap to the stub end at (-2.345, -1.46): sqrt(0.668^2 + 0.774^2) = 1.02 m.
Original mesh: `PLANNING_DOCS/patches/2026-11-22_nidar_arena_gap/mapdraw.stl.orig` (copy it back to revert).
Re-run (`--arena nidar_arena --arena arina_nidar`): both arenas footprint / height / corridor width PASS
(nidar_arena 171.0 of 173.3 m2 through >= 1 m passages; the rest are pockets < 0.6 m wide). Prop guards deferred by the user.

### 2026-12-03: airmouse_hw (the real drone, hardware-only profile from the final CAD Air_Mouse.STL)
Command: `verify_competition_specs.py --vehicles-only` (16 checks: 0 FAIL, 3 UNKNOWN, 2 WARN). airmouse_hw:
1.0 m corridor PASS (reach from the LiDAR body 0.342 m -> 0.158 m each side; 0.253 m from the motor centre),
prop guards PASS (guard rims r 0.105 m about each hub, vertical rings floor to 36 mm), mass UNKNOWN (no
sim model; real drone declared 3.5 kg = PASS). Real-drone "prop guards fitted" stays UNKNOWN until declared
in competition_specs.yaml (the final CAD has them). Measurements: PLANNING_DOCS/patches/2026-12-03_hw_s4/airmouse_hw/.

### 2026-12-03: airmouse2_mid360 (sim twin of airmouse_hw)
Command: `verify_competition_specs.py --vehicles-only` (19 checks: 0 FAIL, 3 UNKNOWN, 2 WARN). airmouse2_mid360: mass PASS
(2.80 kg assumed split), 1.0 m corridor PASS (reach 0.342 m from the LiDAR body, 0.158 m each side), prop guards PASS
(collision cylinders r 0.105 m). Notes: PLANNING_DOCS/patches/2026-12-03_airmouse2/README.md.
