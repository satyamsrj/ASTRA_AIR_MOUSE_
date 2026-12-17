# Strike fix F1 + F2 (staged 27 Nov 2026, NOT applied)

Root cause: `/home/developer/nidar_analysis/strike_rca/report.md`. In maze15's outermost corridors
(interior wall face |x| 6.411, outer wall face |x| 7.45) the guard's world-boundary feed-forward clamp
(within 0.3 m of eff_x = 7.05) zeroed the guard's own outward clearance push and brake.
The user approved only F1 and F2. hard_m, slow_m, push gains, PX4/EKF parameters and fc_params are unchanged.

Patch: `strike_fix.patch` (`diff -ruN orig new`; apply with `patch -p1` from `/home/developer/NIDAR`).
Pristine copies are in `orig/`, staged copies in `new/` (repo-relative paths).

## F1: boundary clamp lets the clearance push and brake through (flight_envelope_guard.py)

Chosen design: clamp FUEL first, then let the guard's own output through when it is safe.
1. Before `_clearance_filter`, FUEL's own velocity and acceleration toward a boundary are clamped
   with the same 0.3 m band rule as before (`_boundary_ff_clamp`).
2. After the filter, the existing three clamp sites (velocity, after the brake, after `_limit_ff`)
   call `_boundary_ff_clamp` with `yield_sides = _boundary_yield_sides(code, brake)`. A side yields only when all of these hold:
   * the clearance check is live this cycle (fresh scan, not landing: `_clr_pos_ctx` is set);
   * the guard is protecting: a CLEARANCE_PUSH, or a brake with a component toward that side;
   * the scan (`clearance_pts`: live points plus rear memory) has no point within
     `clearance_hard_m + clearance_release_m` (0.45 m) inside a ±60° cone toward that side.
     In other words, the real wall on that side is not itself one the guard should push off.
3. The position fence (eff_*) is applied once more, as the last step after `_smooth_position`.
   It is never relaxed.
4. `clearance_boundary_yield` (class default True, ROS param of the same name) set to false gives
   exactly the old behaviour (no pre-clamp, no re-fence, no yield). Use it as the rollback switch;
   no yaml change is needed.

Why the gate distance is hard_m + release_m and not slow_m, as first suggested: the corridor is
1.039 m wide. While the guard pushes off the interior wall (d < 0.45 m), the outer wall is
0.59 to 0.81 m away, which is always inside slow_m (0.85). A slow_m gate would never open, so the fix would do nothing.
Toward an outer wall that is more than 0.45 m away, the existing layers still act unchanged:
the velocity cap, the accel cap, the brake, the position clamp (hard_m), stop-fix and the eff fence.
The push velocity is at most `clearance_push_vel_max` = 0.3 m/s, and the push point is the
hard_m line of the interior wall.

Why this is safe:
* FUEL can never drive toward a boundary inside the band. Its feed-forward is zeroed before the filter.
  So anything that still points at the boundary comes from the guard's push or brake, plus the FF limiter's bounded decay of it.
* The position fence is unchanged and is now enforced last on every path. This also closes a
  latent gap: on the non-WS-2 path a PUSH point skipped `_smooth_position`'s world clamp. A test showed 7.28 m sent with eff 7.0
  before the fix. With the shipped WS-2 config the old code already clamped there.
* There is no yield while landing, with a stale or missing scan, or when no push or brake is active. There is also none when
  a scanned obstacle lies toward that side within 0.45 m.
* An existing test, `test_brake_uses_post_cap_accel_and_respects_boundary`, asserted the old
  behaviour (a brake away from a scanned wall, toward a boundary, was removed). It now asserts that the brake is kept, that
  it is removed with the flag off, and that it is removed when a wall is scanned toward that side.

Changed lines (new file): helper `obstacle_toward` L77; flag L551-553 (param read L246-248);
`_boundary_ff_clamp` L1415; `_boundary_yield_sides` L1437; pre-clamp L1838-1844;
final fence L1855-1859; clamp sites L1879-1882, L1916-1920, L1923-1928.

## F2: guard world bounds from the active arena (apply_mission_config.py + mission_config.yaml)

* Measured from `maze15.stl` (world = mesh + (-7.5, 7.5, -0.10)) at z 1.2 and 1.5:
  outer walls run 7.45 to 7.50 on all four sides, so the inner faces are at x ±7.45 and y ±7.45
  (`tools/inner_faces.py`). Interior faces are at ±6.4107.
* New key `arenas.maze15.inner_bounds: {x_min: -7.45, x_max: 7.45, y_min: -7.45, y_max: 7.45}`.
* New `guard_world_bounds(cfg)`: inner_bounds replace the guard.mission hand values on every side
  except the entry wall's side (`entry.wall: south` → `y_min`). That side keeps the hand value
  -10.5 (it can only be widened), so the pad at (-6.93, -8.5) and the door approach stay inside.
  It raises ValueError if the pad centre falls outside the effective envelope. Arenas without inner_bounds keep the hand values.
* Effect (run in --check mode against copies, `tools/gen_dryrun.py`; writes blocked):
  only `flight_envelope_guard.yaml` changes (`f2_guard_yaml.diff`):
  `world_x_min -7.25 → -7.45`, `world_x_max 7.25 → 7.45`, `world_y_max 7.25 → 7.45`,
  `world_y_min -10.5` (unchanged). The vehicle overlays (airmouse, f450) do not carry world
  bounds and inherit the change. The FUEL box (guard.explore) is NOT changed.
  The new effective fence is x ±7.25 and y_max 7.25, so the 0.3 m band starts at |x| 6.95. The corridor centre (6.93) is now outside the band.
* Old arenas (arina_nidar, arina_v3_tough, arina_v3_tough_8m, nidar_arena) are unchanged at
  x ±7.25, y -10.5 to 7.25.
* Note: base-to-wall distance at the fence is still 0.2 m (boundary_margin, unchanged; the same
  convention as the 7.25 inner face on the old meshes). The clearance guard (hard_m 0.40) is what keeps the vehicle off the walls.
* The patch includes the generated `flight_envelope_guard.yaml`, so no generator run is needed.
  After applying, `apply_mission_config.py --check` should list flight_envelope_guard.yaml as "already matches".

## Tests (full suites, run in mirror trees `testroot_orig/`, `testroot_new/`, PYTHONDONTWRITEBYTECODE=1)

| suite | before | after |
|---|---|---|
| nidar_safety | 259 run, OK | 268 run, OK (+9 strike tests; 1 existing test updated) |
| nidar_config | 45 run, OK | 51 run, OK (+6 in new test_guard_world_bounds.py) |

Logs: `test_orig_*.log`, `test_new_*.log`. The 9 new nidar_safety tests are named `test_strike_fix_*`:
* push toward +x boundary not zeroed: vx 0.29 m/s, accel > 0, position ≤ eff;
* the same on the mirrored -x side;
* FUEL toward the boundary still zeroed, with the flag on and off;
* FUEL's 0.5 m/s is not carried along by a push (only the push 0.29 m/s goes out);
* outer wall inside 0.45 m keeps the clamp;
* position never beyond eff_x, with WS-2 and without it;
* no yield without scan, while landing, or with neither push nor brake;
* `obstacle_toward`;
* class default.

## Apply after the batch (nothing is running, from /home/developer/NIDAR)

    cd /home/developer/NIDAR
    patch -p1 --dry-run < /home/developer/nidar_analysis/strike_fix/strike_fix.patch
    patch -p1 < /home/developer/nidar_analysis/strike_fix/strike_fix.patch
    (cd catkin_ws/src/nidar_safety/test && python3 -m unittest discover -p 'test_*.py')
    (cd catkin_ws/src/nidar_config/test && python3 -m unittest discover -p 'test_*.py')
    python3 catkin_ws/src/nidar_config/scripts/apply_mission_config.py --check   # expect 0 value(s) would change
    graphify update .

Python scripts only, so no catkin build is needed. Rollback: `patch -p1 -R < .../strike_fix.patch`, or at runtime
`flight_envelope_guard/clearance_boundary_yield: false` (F1 only).
Simulation evidence is still needed: rerun the maze15 AirMouse batch and check the outermost corridors with
the ground-truth contact monitor. This is not a hardware test.
