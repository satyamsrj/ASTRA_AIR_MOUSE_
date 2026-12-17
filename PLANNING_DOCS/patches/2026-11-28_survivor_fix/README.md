# survivor_fix — staged, NOT applied (28 Nov 2026)

Staged against the repo at `1f7bf8e4` plus the current dirty tree (branch `feat/jetson-deployment`).
None of these changes are in `/home/developer/NIDAR`: a sim batch was running, so all work is here.
Background: `../survivor_rca/report.md` (fix 3 = sim survivors, fix 6 = detection logging).

```
orig/                 pristine copies of every repo file the patch changes (cmp-identical at staging time)
new/                  edited copies + new files, at their repo paths
survivor_fix.patch    unified diff orig -> new (all text files; NOT the .dae mesh)
expected/             the nidar_competition.world the generator writes after the patch (reference)
tools/                staging tools: mesh measurement, placement check, mirror builder, YOLO smoke test
placement_before.txt / placement_after.txt   per-survivor grid / wall numbers (vertex level)
mesh_render_scale0.9.png, yolo_smoke/         mesh renders and the YOLO smoke-test images + results.txt
```

## Fix 1: sim survivor mesh, placements, generator check

### 1a. New mesh: `catkin_ws/src/nidar_sim/models/survivor_seated/`

**Source and method.** No usable non-T-pose person model exists locally: `~/.gazebo/models` is
empty, `/usr/share/gazebo-11/models` has only `ground_plane` and `sun`, and nidar_sim has no
person model. The only people on disk are Gazebo 11's skeletal actor files in
`/usr/share/gazebo-11/media/models` (`sitting.dae`, `sit_down.dae`, `stand.dae`, ...). As a static
`<visual>` they all render in their **bind pose**, which is the T-pose. So I used option (2): I
baked a pose from the skeleton's own animation, with no download and no new artwork:

1. Linear-blend skinning of `sitting.dae` (31 joints, 7845 vertices) at animation frame 20 of its
   98-frame seated idle loop. Every frame is seated; frame 20 has the smallest horizontal radius.
   Formula: `v' = sum_i w_i * Jworld_i * InvBind_i * BindShape * v`. Normals use the matrix of a
   vertex that references them. Check: the bind pose computed this way gives the T-pose,
   x +-0.955 m.
2. Shift the mesh so the feet are at z = 0 and the horizontal bounding-box centre is the origin
   (the placement point).
3. Add a plain box seat (crate) under the buttocks, between the hanging hands, so the person does
   not float in the air. Seat top is 0.405 m (0.36 m at scale 0.9).
4. Write a static COLLADA file with no controller, animations or skeleton. It keeps the same
   materials (skin, green sweater, blue jeans, eyes) and adds `seat-crate`.

The rebuild script lives in the model folder:
`catkin_ws/src/nidar_sim/models/survivor_seated/tools/build_survivor_mesh.py OUT.dae`. A rebuild is
byte-identical (sha256 `d9dedd2f…3f9c`). `measure_mesh.py` re-reads the output independently and
checks that every index is valid.

**Extents** (measured by `measure_mesh.py` over all 7869 vertices; x = facing direction):

| scale | x | y | z (height) | max horizontal radius about origin | z mid |
|---|---|---|---|---|---|
| 1.0 (file) | 0.702 m | 0.558 m | 0.000..1.251 m | 0.383 m | 0.626 m |
| **0.9 (configured)** | **0.632 m** | **0.502 m** | **0.000..1.126 m** | **0.345 m** | 0.563 m |
| old visual (T-pose, 1,1,0.6) | 1.91 m (arms) | ~0.34 m | 0.005..1.034 m | 0.955 m | 0.52 m |

Why scale 0.9: a 1.13 m seated adult (seat 0.36 m) is realistic. At scale 1.0 the head would be
at 1.25 m, only 0.10 m below the planner's slab floor (cruise 1.5 m minus 0.15 m). At 0.9 the
head is 0.22 m below that floor. The collision box is unchanged (0.30 x 0.30 x 0.50 m).
`mesh_scale` is a config value, so you can change it. If you do, keep
`placement_check.footprint_radius_m` at or above `0.383 * scale`.

Competition rules: `context/competition_rules.md` does not specify survivor posture, size or
dummy type. Section 4 only requires detecting survivors and tagging their grid box. The seated
posture is the user's earlier "sitting survivors" request.

**YOLO smoke test (crude, not Gazebo).** `tools/yolo_smoke.py` makes flat-shaded pinhole renders
with the sim camera's f, size and 15 deg pitch, from 1.5 m height, and runs them through
`YOLO26S_DRONE_PERSON_V1/best.pt` at conf 0.55:

- New mesh: detected in 6 of 6 views (front 2/3/5 m, back, side, back-diagonal), conf 0.68-0.94.
- Old T-pose control: detected in 6 of 6 views, conf 0.71-0.93.

Results are in `yolo_smoke/results.txt`. This only shows that the figure reads as a person. Gazebo
lighting, texture and the walls are not modelled. **How the detector does on the new mesh in the
sim still needs a sim batch.**

### 1b. Placements (maze15 `survivor_placements`, file `mission_config.yaml` ~L195-206)

Grid: origin (-7, -7), 2 m cells (from `arena_grid.yaml` / `survivors.grid_*`). Walls: maze15
collision STL. Distances below are horizontal and exact to the wall faces. Vertex clearance is the
nearest wall to any mesh vertex at scale 0.9 and the configured yaw 0 (`tools/placement_check.py`,
which uses the nidar_qa ArenaField 2 cm field).

| id | old (x, y) | new (x, y) | cell | grid-line distance old -> new | centre to wall | min vertex to wall |
|---|---|---|---|---|---|---|
| S1 | (-4.808, -4.269) | **(-4.740, -4.269)** | (1,1) unchanged | 0.192 -> 0.260 m | 0.488 -> 0.458 m | 0.110 m |
| S2 | (0.600, -5.969) | unchanged | (3,0) | 0.400 m | 0.575 m | 0.250 m |
| S3 | (3.727, -4.985) | **(3.727, -4.740)** | (5,1) unchanged | **0.015** -> 0.260 m | 0.505 -> 0.458 m | 0.170 m |
| S4 | (-4.808, 2.008) | **(-4.740, 2.008)** | (1,4) unchanged | 0.192 -> 0.260 m | 0.488 -> 0.458 m | 0.110 m |
| S5 | (-0.408, 0.508) | unchanged | (3,3) | 0.492 m | 0.616 m | 0.310 m |
| S6 | (5.842, 2.100) | unchanged | (6,4) | 0.842 m | 0.496 m | 0.170 m |

- **S3** moved 0.245 m north, deeper into the same dead-end pocket. The pocket is 0.9 m wide at
  x 3.28-4.18 and closed at y -4.26, with its mouth to the south. S3 is now 0.48 m from the end
  wall, about 1.7 m from the mouth instead of 1.46 m. The view is still only from the south. It is
  slightly deeper, so if anything it is a little harder to frame, not easier.
- **S1 and S4** also failed the >= 0.25 m rule: they were 0.192 m from the x = -5 line. Each moved
  0.068 m east across its N-S corridor. They stay in the same corridor and the same cell.
- Every survivor meets the rule that all mesh vertices are >= 0.05 m from any wall face. The
  minimum is 0.110 m. The old T-pose arms reached into or through the walls at every corridor
  placement.
- Yaw stays 0 for all six, to keep the changes minimal. The figure faces +x, which is across the
  N-S corridors (a side view on approach). `placement_after.txt` lists the best yaw per survivor
  if you would rather have them face the corridor axis.

### 1c. Generator / verifier check

- New `catkin_ws/src/nidar_config/scripts/survivor_placement.py` holds pure helpers:
  - `grid_line_distance` and `grid_cell`.
  - `wall_triangles_2d` and `wall_distance`: exact horizontal distance to the arena's collision
    triangles in the 0.3-2.0 m band, which are vertical walls projected to segments. It reuses
    `verify_competition_specs.model_tris`. Cost is about 0.1 s for maze15, with no 40 M-point
    raster and no cv2.
  - `check_placements`, `arena_entry_dist_fn` and `format_rows`.
- `apply_mission_config.py`: a new `check_survivor_placements()` runs before the world is
  rendered, for the active arena, and also under `--check`. Any survivor < `min_grid_line_m` from a
  grid line, or with `centre-to-wall − footprint_radius_m < wall_margin_m`, prints the rows and
  exits non-zero. `placement_check.enforce: false` turns this into a warning. If the arena mesh
  cannot be loaded, the wall rule is skipped with a WARN and the grid rule still applies.
- `mission_config.yaml` `survivors:` changes:
  - `mesh_uri: model://survivor_seated/meshes/survivor_seated.dae`
  - `mesh_scale: [0.9, 0.9, 0.9]`
  - `mesh_z_offset: 0.0`
  - New block: `placement_check: {enforce: true, min_grid_line_m: 0.25, footprint_radius_m: 0.35, wall_margin_m: 0.05}`
  - Comments updated.
- `verify_competition_specs.py`: a new `check_survivors()` adds one row per arena. It is FAIL for
  an arena's own `survivor_placements` and WARN when the arena falls back to the legacy global
  `survivors.placements`. Current results:
  - maze15: **PASS**. Min grid distance 0.260 m, min footprint clearance 0.108 m.
  - arina_nidar: PASS.
  - arina_v3_tough and arina_v3_tough_8m: FAIL (3 survivors exactly on grid lines). Both arenas
    are already INVALID or FAIL for other reasons.
  - **nidar_arena: WARN.** It uses the global list, and survivor_1 (-4, -4) is 0.085 m from a wall
    while survivor_2 (-6, -2) is 0.285 m from one. Those survivors stand inside or against walls in
    nidar_arena. This is a pre-existing problem, reported but not fixed here.
  - The verifier already exited 1 overall because of the arina_v3_tough* FAILs, so its exit status
    does not change.

## Fix 2: per-tick detection log in the run bundle

- `survivor_detector.py`:
  - New params: `~detection_log` (default **true**), `~detection_log_path` (default
    `/tmp/survivor_detector.jsonl`, truncated at node start) and `~stats_period_s` (20).
  - New pure helpers: `ray_reject_reason`, `box_record`, `tick_record`, `DetectionLog` and
    `TickStats`.
  - `DetectionLog` uses a 1 MB write buffer and flushes when >= 1 s has passed. `_tick` calls
    `poll()` every tick, so lines reach disk within about 1 s even while no detections arrive. Any
    I/O error disables the log with one WARN and never raises. A 200 MB cap writes a `truncated`
    line and stops.
  - Line format:
    - One header line with the gate params.
    - One line per inference tick: `t_wall`, image `stamp`, `age` (ROS now − stamp), `lat_ms`
      (null if inference failed), `w`/`h`, `healthy`, `dup` (same image as the last tick), `n`.
    - Each box carries `xyxy` (raw-image pixels), `conf`, `usable`, `reject`, `range` (horizontal
      metres), `xy` (world, on the `target_height_m` plane) and `track` (tracker id it went to).
    - `reject` values: `border`, `small` (from `box_is_usable`); `no_cinfo`, `tf`, `ray`, `range`
      (from `_localise`); `arena`.
  - **There are no `conf` rejects.** Boxes below 0.55 are dropped inside the model call
    (`predict(conf=…)`). Lowering that threshold to log them would change the detector's work, so
    I did not. The header line records `conf_thresh`.
  - Periodic `[DET-STATS]` INFO line every 20 s, in sim and on hardware: tick rate, duplicate
    frames, frame age mean/max, latency mean/max, boxes/usable, unhealthy ticks. `[LOC-CHECK]` is
    unchanged.
  - **Detection behaviour is unchanged.** The same gates run in the same order, `_rejected`
    counters are identical (`ray` still counts tf/ray/range together), and the same tracker calls
    are made. `_update_tracker` now *returns* the track id; it returned None before and nothing
    used the value. The `range` vs `ray` split is computed only after `intersect_plane` has already
    returned None. The test `TickBehaviourUnchanged` runs `_tick` with the log on and off on the
    same boxes and checks that tracks, positions and reject counters are equal.
  - State attributes have class-level defaults, so the existing `object.__new__` test of `_tick`
    still works.
- `detector.launch`: new args `detection_log` (true) and `detection_log_path`, passed through.
  Hardware uses the same launch file.
- `tools/flightlog/pack.py`:
  - New `--det-log` argument (default `schema.DETECTION_LOG`). The packer gzips the file to
    `raw/survivor_detector.jsonl.gz` and prints a one-line summary: ticks, boxes, usable, tracked,
    rejects by reason, median frame age and latency.
  - The log is copied only if it was written after the run started (mtime ≥ run-id time), so a
    previous run's log is never mis-attributed.
  - Both existing callers (watchdog, test_takeoff.sh) pick it up with the default path, so they
    need no change.
- `tools/flightlog/schema.py`: adds `DETECTION_LOG` and `DETECTION_REJECTS` and documents the
  format. `tools/flightlog/README.md` mentions the new raw file.

## Tests (run on staged copies; mirror trees under the scratchpad; `python3 -m unittest discover`)

The mirror is a real copy of the touched packages with the rest symlinked read-only
(`tools/make_mirror.sh`, which refuses to write through any symlink). The ROS env was sourced
(`/opt/ros/noetic` and `catkin_ws/devel`, which test_localisation needs for `nidar_msgs`). After
each run, all repo files were checked with `cmp` against `orig/`: identical.

| package / dir | before (orig) | after (new) |
|---|---|---|
| catkin_ws/src/nidar_config/test | 52 tests OK | **70 tests OK** (+18 `test_survivor_placement.py`, which includes the real maze15 walls and the generator hook) |
| catkin_ws/src/nidar_perception/test | 24 tests OK | **34 tests OK** (+10 `test_detection_log.py`) |
| tools/flightlog (no tests before) | 0 | **4 tests OK** (`test_pack_detlog.py`) |

Other checks:

- The staged generator `apply_mission_config.py --check` in the mirror, with
  `expected/nidar_competition.world.expected` in place, reports **0 values would change**. That
  file is exactly what the generator writes. On the real repo the only derived change is the
  world (`1 value(s) would change`); `test_vehicle_profiles` (generator `--check`) passes.
- With the **original** config, the new check fails on S1, S3 and S4 (exit non-zero), as intended.
- `patch -p1 --dry-run` from `/home/developer/NIDAR`: all 17 files check out cleanly (no fuzz, no
  rejects). Applying the patch to a copy of `orig/` reproduces `new/` exactly, apart from the
  `.dae`, which is not in the patch.

## Apply (when no sim batch is running)

```bash
cd /home/developer/NIDAR
patch -p1 --dry-run < /home/developer/nidar_analysis/survivor_fix/survivor_fix.patch   # must be clean
patch -p1 < /home/developer/nidar_analysis/survivor_fix/survivor_fix.patch
# the mesh is not in the patch (1.5 MB generated COLLADA): copy it
mkdir -p catkin_ws/src/nidar_sim/models/survivor_seated/meshes
cp /home/developer/nidar_analysis/survivor_fix/new/catkin_ws/src/nidar_sim/models/survivor_seated/meshes/survivor_seated.dae \
   catkin_ws/src/nidar_sim/models/survivor_seated/meshes/
sha256sum catkin_ws/src/nidar_sim/models/survivor_seated/meshes/survivor_seated.dae   # d9dedd2f046b5a01...a3f9c
# re-run the generator (writes catkin_ws/src/nidar_sim/worlds/nidar_competition.world; expect 1 change)
python3 catkin_ws/src/nidar_config/scripts/apply_mission_config.py --check
python3 catkin_ws/src/nidar_config/scripts/apply_mission_config.py
diff catkin_ws/src/nidar_sim/worlds/nidar_competition.world /home/developer/nidar_analysis/survivor_fix/expected/nidar_competition.world.expected  # no output
python3 catkin_ws/src/nidar_config/scripts/verify_competition_specs.py --arena maze15   # survivor row PASS
graphify update .
```

- Files to copy by hand: only `new/catkin_ws/src/nidar_sim/models/survivor_seated/meshes/survivor_seated.dae`.
- No `catkin build` is needed. The changes are Python scripts, a launch file, YAML and a Gazebo
  model directory, and the devel-space relays run the source files. Gazebo finds
  `model://survivor_seated` through `catkin_ws/src/nidar_sim/models` on `GAZEBO_MODEL_PATH`, which
  `setup_env.sh` sets and maze15 already relies on.
- A running detector keeps the old code until its next launch. The next sim launch picks
  everything up.
- Update `TASK_STATUS.md` and the `context/competition_rules.md` verification log (new survivor
  row) when you apply.

## Rollback

```bash
cd /home/developer/NIDAR
patch -p1 -R < /home/developer/nidar_analysis/survivor_fix/survivor_fix.patch
rm -rf catkin_ws/src/nidar_sim/models/survivor_seated      # the patch -R leaves the copied .dae
python3 catkin_ws/src/nidar_config/scripts/apply_mission_config.py   # regenerates the old world
```

Or copy the files back from `orig/` and delete the new files: `survivor_placement.py`,
`test_survivor_placement.py`, `test_detection_log.py`, `tools/flightlog/test_pack_detlog.py` and
`models/survivor_seated/`. You can also keep the logging and only revert the mesh: set
`survivors.mesh_uri/mesh_scale/mesh_z_offset` back to
`file:///usr/share/gazebo-11/media/models/sitting.dae`, `[1, 1, 0.6]`, `0.52` and re-run the
generator. Note that the 0.35 m footprint radius does not describe the old T-pose arms (0.955 m),
so the check would pass while the arms still go through walls.

## Not verified / open (needs a sim batch or a decision)

1. **Detector performance on the new mesh in Gazebo.** Only the crude offline YOLO render was
   tested. Run a maze15 batch and compare the detection and through-wall counts with batch 6. The
   new JSONL log gives per-tick evidence.
2. **`target_height_m` (0.35, `detector.launch` L73 and `mission_config.yaml` detection) was NOT
   changed.** It was fitted to the old T-pose visual, whose box centre was about 0.52 m (best fit
   0.35). The new figure's box centre is about 0.56 m at scale 0.9. A plane-height mismatch shifts
   geotags along the view ray by `d * ((1.5 − 0.35)/(1.5 − h) − 1)`. Moving from h = 0.52 to 0.56
   adds roughly 0.05 * range of overshoot (about 0.16 m at 3 m). Re-fit it from the new detection
   log (`xy` + `range` against Gazebo truth) after the first batch. A first guess is about 0.39.
   It is also used on hardware, so it was left to you.
3. Gazebo loading of the baked `.dae` was not run (no Gazebo while the batch runs). It is valid
   XML, the same Blender-exported COLLADA structure minus the skin, and a mix of `<polylist>` and
   `<triangles>`. Check at first launch that 6 seated survivors are visible (gzclient, or the
   detector's first detections).
4. nidar_arena's global survivor placements put survivor_1 0.085 m from a wall (WARN). This is
   pre-existing and not fixed here.
5. Survivor yaw: all are 0 (side-on in N-S corridors). Facing the approach direction is an
   option (see `placement_after.txt`) but would change what the camera sees, so I left it.
6. The full verifier arena check (the 40 M-point raster, about 1-2 GB RAM) was not run while the
   batch was running. Only the new survivor rows were run, with `check_arena` stubbed. Run the full
   verifier after applying.
