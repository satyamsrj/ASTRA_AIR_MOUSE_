# F450 second simulated airframe `f450_mid360` (2026-11-20), SIM ONLY

Nothing here goes to the FC. `fc_params/`, `hardware.yaml` and the hardware scripts were not touched.
Gazebo, PX4 and roslaunch were not run (only `roslaunch --dump-params` and `gz sdf -k`/`-p` parsing).
The default vehicle stays `x500_mid360`, and its files are byte-identical to before (md5 of all 11
derived files checked; generator `--check` reports 0 changes).

## How to select the F450

```
VEHICLE=f450_mid360 ./scripts/test_takeoff.sh false        # headless; first arg = Gazebo GUI
```
GCS: start the backend with `VEHICLE=f450_mid360` in its environment. `sim_service.py` passes
`os.environ` to `test_takeoff.sh`. Setting `vehicle.model: f450_mid360` in `mission_config.yaml` also
works, because `test_takeoff.sh` reads it when `VEHICLE` is unset. No regeneration is needed to
switch: every profile's files are generated on every `apply_mission_config.py` run.

When the vehicle has a profile, `test_takeoff.sh` does the following:
1. `apply_mission_config.py --emit-profile-config f450_mid360 /tmp/nidar_mission_config_f450_mid360.yaml`
   writes mission_config.yaml with `nidar.vehicle_profiles.f450_mid360` deep-merged over it. Any
   exit code other than 0 / 2 stops the run with the error printed (review M1). Exit 2
   means no profile, and then nothing changes.
2. SPAWN_Z comes from that file: 0.03 + 0.155 = 0.185.
3. `nidar_mapping.launch vehicle:=f450_mid360 mission_config:=<merged> guard_overlay:=<overlay>`
   loads nidar_sim_f450_mid360.yaml, f450_mid360.urdf, the merged config and the guard overlay.
   flow_velocity.py reads the F450 flow/range mounts and body offset.
4. `rosparam load flight_envelope_guard.yaml`, then `flight_envelope_guard_f450_mid360.yaml`.
5. `roslaunch nidar_bringup nidar_fuel_upstream_f450_mid360.launch`.
6. `mission_only.launch config:=<merged>`, used by the mission manager, BT, detector and map2d.
   They read belly_clearance 0.155 from it.
7. The LiDAR topics are the same as the x500_mid360 (/livox/lidar, /livox/imu).

## Files

### Changed (diffs: before.diff was empty, f450.patch is after; snapshot in before_snapshot.tar.gz)
| file | change |
|---|---|
| catkin_ws/src/nidar_config/config/mission_config.yaml | new block `nidar.vehicle_profiles.f450_mid360`. No existing value changed. |
| catkin_ws/src/nidar_config/scripts/apply_mission_config.py | profiles: `VEHICLE_PROFILES`, `deep_merge`, `profile_cfg`, `clearance_band`, `mid360_prop_margin`, `profile_paths`, `DerivedEditor`, `generate_profile`, `--emit-profile-config`. validate(): profile prop-ray and parked-range checks; per-vehicle `min_inflation_margin` (default 0.10, unchanged); rangefinder (a)-(c) checks skipped for profiles; f450 SDFs in the XML check. |
| catkin_ws/src/nidar_bringup/scripts/test_takeoff.sh | profile switch, as described above. Default path unchanged (the extra args are empty). |
| catkin_ws/src/nidar_slam/launch/nidar_mapping.launch | lio_config eval maps non-`x500_` vehicles to `nidar_sim_<vehicle>.yaml`. New args `mission_config` (default = the old file) and `guard_overlay` (default empty). Checked: `--dump-params` is identical to the old launch for x500_mid360, x500_vlp16 and x500_airy96. |
| simulation/px4_1162_overlay/.../airframes/CMakeLists.txt | + `1029_gazebo-classic_f450_mid360` |
| simulation/PX4-Autopilot-v1.16.2/.../airframes/CMakeLists.txt (not in git) | same line; diff in px4_tree_CMakeLists.diff |

### New
| file | what |
|---|---|
| simulation/px4_1162_overlay/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/f450/{f450.sdf,model.config} | bare F450 frame (plugins copied from x500.sdf) |
| .../models/f450_mid360/{f450_mid360.sdf,model.config} | sensors: Mid-360 (+IMU plugin), MTF-01P flow (nidar_flow) + range (mtf01p_range), A8 mini camera. Poses are GENERATED. |
| simulation/px4_1162_overlay/ROMFS/.../airframes/1029_gazebo-classic_f450_mid360 | PX4 airframe. Id 1029 because 1027/1028 are taken by x500_airy96/x500_jt128. |
| copies in simulation/PX4-Autopilot-v1.16.2 (not in git): models/f450, models/f450_mid360, ROMFS airframe 1029, build/px4_sitl_default/etc/.../1029 | what SITL reads. setup.sh copies the overlay into a fresh tree, so it needs no change. |
| catkin_ws/src/nidar_sim/models/mtf01p_range/{model.sdf,model.config} | range channel with a 0.02-8 m window. Included as `tfmini_lidar` and publishes /tfmini/range. |
| catkin_ws/src/nidar_slam/config/fast_lio/nidar_sim_f450_mid360.yaml | GENERATED from nidar_sim_mid360.yaml |
| catkin_ws/src/nidar_slam/config/f450_mid360.urdf | GENERATED from x500_mid360.urdf |
| catkin_ws/src/nidar_config/config/flight_envelope_guard_f450_mid360.yaml | GENERATED guard overlay (only the keys that differ) |
| catkin_ws/src/nidar_bringup/launch/nidar_fuel_upstream_f450_mid360.launch | GENERATED from nidar_fuel_upstream.launch: box, world->map TF, z_cruise, the guard overlay load, and algorithm.xml overrides (z_cruise 1.315, candidate z 1.265/1.365, inflation 0.40, astar escape_min/max_clearance 0.40/0.40) |
| catkin_ws/src/nidar_config/test/test_vehicle_profiles.py | 20 tests |
| PLANNING_DOCS/patches/2026-11-20_f450/measure/*.py | STL measurement, inertia and file-builder scripts (reproducible) |

## Measurements from the STL
The STL is 14,758,396 triangles. It was read with a numpy memmap and never imported. Units are mm,
Y is up, nose is +X. Body FLU: x = X - 322.55, y = -(Z - 322.55), z = Y. The ground is the lowest
gear point, Y = 2.3 mm.

- **Mid-360**: the region with Y > 230 and r < 100 was sliced in a frame pitched 20 deg (u, v, h along the housing axis).
  - The square body is 64 x 64 mm (Mid-360 is 65 x 65). The dome above it (h 320-345) has its centre at u = -85.5 for every slice. A constant centre means the axis tilt is exactly 20 deg nose-down, which confirms the user's figure.
  - Bracket plate faces are at h 281.2 and 284.2. The housing bottom face is at h = 284.5 and the top at 344.3, giving a height of 59.8 mm (datasheet 60 mm).
  - The optical origin is placed 47 mm above the bottom face, following the project convention `origin_above_bottom`. This puts it at STL (x +33.0 mm, Y 340.8 mm), lateral -0.8 mm (taken as 0).
  - Bottom-face centre: x +17 mm, Y 296.6 mm. This is the user's "+20 mm".
  - In base_link: **mount_x 0.033, mount_y 0, mount_height 0.186, pitch 20 deg**.
- **MTF-01P**: a unit hangs under a 2 mm plate (Y 110-112).
  - Body: x 72.3-88.9, y -15.0..+13.5, Y 96-110.
  - The lowest faces (Y 96) are two apertures side by side: x 79-88, y about -6 and +5.
  - Lens face centre: x 83.4 mm, y ~0, Y 96. In base_link: **(0.083, ~0, -0.0586)**. The flow channel is put at y -0.006 and the range at +0.006. Which aperture is which is ASSUMED.
  - Parked, the face is 0.094 m above the ground.
- **Frame**:
  - Motor hubs at r = 219.3 mm, 45 deg (0.220 m).
  - Motor bells up to Y 192-194, so the prop plane is Y 193.
  - Gear feet at (+-125, +-125) mm, Y 2.3.
  - Battery box hangs under the frame: x -60..65, y -32..38, Y 62-110.
  - Plates/arms at Y 134-152; FC/ESC stack at Y 152-170; top plate at Y ~170-176.
  - A deck (companion computer?) at Y 200-240. The LiDAR bracket is at Y 240-285.
- **Camera**: the x500 has the A8 mini (forward, 15 deg down), used for survivor detection. The F450 CAD has no camera, so its placement is ASSUMED.
  - It is hung under the main plate at x 0.125 (link z -0.032), with the same rotation and optical axis as the x500.
  - Its collision box (x 0.099-0.151) clears the range ray at x 0.083. Its bottom is 0.047 m above the ground.

## Mass and inertia (inertia.py)
The all-up mass is 2.80 kg (from the user). The component estimate is:

| component | mass | height |
|---|---|---|
| battery 6S2P 50S (12 x 69 g + wrap) | 0.88 | Y 86 |
| Mid-360 | 0.265 | Y 325 |
| LiDAR bracket | 0.06 | |
| deck / companion | 0.30 | Y 215 |
| FC + ESC + wiring + receivers | 0.26 | Y 161 |
| frame + misc | 0.60 | Y 150 |
| battery plate / standoffs | 0.10 | |
| 4 motors, 50 g each | 0.20 | r 0.22, Y 170 |
| 4 props, 8 g each | 0.032 | Y 193 |
| landing gear | 0.10 | Y 70 |

- The CoM comes out at Y 154.6 mm, x +3 mm. **base_link = CoM**, which rests 0.152 m above the ground, so `belly_clearance` is 0.155 (+3 mm settle, as on the x500).
- Whole-vehicle inertia about the CoM: Ixx 0.0273, Iyy 0.0284, Izz 0.0263 kg m^2.
- SDF links: base_link 2.370 kg with inertial offset (-0.005, 0, -0.0166) and I = (0.0176, 0.0170, 0.0229). The remainder is in the other links:

| link | mass (kg) |
|---|---|
| 4 rotors | 0.010 each |
| imu_link | 0.015 |
| Mid-360 | 0.265 |
| camera | 0.095 |
| flow | 0.010 |
| range | 0.005 |

  The sum is 2.800 kg, checked by flattening the SDF with `gz sdf -p`.

## Rotor model (f450.sdf)
- **Assumption**: max static thrust is 2.1 kgf = 20.6 N per F90 KV1500 with a 7 in tri-blade (7040-class) on 6S. This is the midpoint of the 1.9-2.3 kgf range from the user / T-Motor data. It was NOT checked against a T-Motor test sheet here.
- The x500 convention is kept: omega = 100 + 1000 u, clamp maxRotVelocity 1000, rotorVelocitySlowdownSim 10.
- **motorConstant** = 20.6 / 1000^2 = **2.06e-05**.
  - Total thrust 82.4 N; weight 27.47 N; **T/W 3.0**; hover thrust fraction 0.333.
- **MPC_THR_HOVER 0.48**: hover needs omega = sqrt(6.867 / 2.06e-5) = 577.4, so u = 0.477. The command is not 0.333 because thrust grows with omega^2 and omega is linear in u. 1026 handles this the same way (0.65).
- **momentConstant 0.0125 m**: a 7 in prop has Cp/Ct ~ 0.45, so Cp/(2 pi Ct) x D(0.178).
  - CA_ROTOR_KM stays 0.05, the same convention as 1026.
- timeConstantUp/Down 0.0125/0.025, rotorDragCoefficient 8.06e-5, rollingMoment 1e-6: all as the x500.
- **Rotor link**: 0.010 kg, Izz 2.6e-5, Ixx = Iyy 1.3e-5.
- **Collision disc**: r 0.0889, 5 mm thick.
- **Vibration (FC and Mid-360 IMU)**: refRotorSpeed 578, freqScale 1.99. The datasheet hover is 10,978 rpm = 1150 rad/s (review m2; was 3.13). Amplitudes are the x500's estimates.
- **Rate / attitude (airframe 1029)**: authority per unit command is (T_max x lever / I) = 1.75x the x500's. The gains are therefore rc.mc_defaults x 0.57:

  | param | value |
  |---|---|
  | MC_ROLLRATE_P / MC_PITCHRATE_P | 0.09 |
  | MC_ROLLRATE_I / MC_PITCHRATE_I | 0.12 |
  | MC_ROLLRATE_D / MC_PITCHRATE_D | 0.0018 |
  | MC_YAWRATE_P | 0.2 (PX4 default, review m1) |
  | MC_YAWRATE_I | 0.1 (PX4 default, review m1) |
  | MC_ROLL_P / MC_PITCH_P | 5.5 |

  Everything else is 1026's, including EKF2_EV_DELAY 90 and MPC_XY_P 0.6.

## Clearance profile and offsets (all generated from the profile)
| item | x500_mid360 | f450_mid360 |
|---|---|---|
| prop reach / collision_radius | 0.2697 | 0.345, measured from the odometry body (Mid-360 IMU at 0.02825, 0.02329), which the guard and FUEL place; 0.309 from base_link (review M2) |
| guard hard_m | 0.40 | 0.40 (no override; = reach 0.345 + 0.055) |
| guard slow_m | 0.85 | 0.85 (unchanged) |
| FUEL obstacles_inflation | 0.40 | 0.40; `min_inflation_margin` 0.055 = 0.40 - 0.345, the real margin (the x500 rule is 0.10) |
| FUEL astar escape_min / max_clearance | 0.32 / 0.35 (algorithm.xml) | 0.40 / 0.40 (overrides in the f450 FUEL launch only) |
| body (Mid-360 IMU) in base_link | (-0.00475, 0.02329, 0.16478) | (0.02825, 0.02329, 0.14078) |
| EKF2_EV_POS X/Y/Z | -0.00475/-0.02329/-0.16478 | 0.02825/-0.02329/-0.14078 |
| clearance z band (body z) | -0.30 .. 0.15 | -0.276 .. 0.174 (same slab around base_link) |
| rear_z_max / rear_cone | 0.30 / 110 | unchanged (LiDAR-relative, same 20 deg pitch) |
| FAST-LIO extrinsic_T / R, imu_to_body_R | pitch 20 | identical (same sensor and pitch) |
| tfmini_mount_offset / camera_init_world_z | 0.22208 / 0.42478 | 0.19938 / 0.32578 |
| range min / max | 0.10 / 12 | 0.03 / 8 |
| EKF2_RNG_POS X/Y/Z | -/-/0.0573 | 0.083/-0.006/0.0586 |
| EKF2_OF_POS X/Y/Z | 0/-0.045/0.03 | 0.083/0.006/0.0586 |
| EKF2_MIN_RNG | 0.1 | 0.08 (face 0.094 m up when parked; review m3) |
| spawn z / world->map z | 0.26 / 0.42478 | 0.185 / 0.32578 |
| FUEL z_cruise (camera_init) | 1.24 | 1.315 |

The lowest LiDAR ray (-7 deg in the housing, so ~-27 deg forward) clears the prop discs by 59 mm. This
is an exact ray/disc test at the prop-top plane (z 0.0425), and the generator refuses any profile
where the test fails.

## To confirm (user)
1. Clearance (decided 2026-11-20 after the Opus review): reach 0.345 m from the odometry body, hard_m 0.40, inflation 0.40. That is a 55 mm margin, against the x500's 130 mm. 0.45 would give 105 mm but disconnected arina_nidar before. The A* escape band was raised to 0.40 because 0.32-0.35 lies inside the reach.
2. Thrust per motor: 2.1 kgf is assumed. If the real figure differs, change motorConstant in f450.sdf, MPC_THR_HOVER in 1029, and test_airframe_hover_matches_sdf.
3. Mid-360 optical origin: 47 mm above the bottom face (the project's convention, not re-checked against the Livox manual).
4. MTF-01P: which aperture is ToF and which is flow. The ToF minimum range of 0.02 m is assumed from the spec.
5. Camera placement: not in the CAD.
6. Mass distribution, especially the battery under the frame and a 0.30 kg deck. Inertia is ±20%.
7. Rate gains are scaled estimates. The hover test should check for oscillation.

## Revert
- Delete the new files listed above. That includes the copies in simulation/PX4-Autopilot-v1.16.2 (models/f450, models/f450_mid360, the ROMFS and build airframe 1029, and the CMakeLists line).
- Then restore the changed files. Either `tar xzf PLANNING_DOCS/patches/2026-11-20_f450/before_snapshot.tar.gz` from the repo root, or `git apply -R PLANNING_DOCS/patches/2026-11-20_f450/f450.patch`.
- To drop only the F450 from runs, leave everything in place and do not set VEHICLE. The default path does not touch any F450 file.

## T-Motor F90 KV1500 datasheet check (user-supplied, 20 Nov 2026)
Prop HQ 7040 tri-blade (70403), 6S (23.0-23.9 V under load); battery 6S2P.
| throttle | thrust g | rpm | A |
|---|---|---|---|
| 30 % | 447 | 8760 | 2.95 |
| 40 % | 733 | 11267 | 6.60 |
| 50 % | 1033 | 13538 | 11.85 |
| 60 % | 1362 | 15178 | 18.65 |
| 80 % | 1794 | 17025 | 34.52 |
| 100 % | 2103 | 18501 | 47.37 (99 degC at 27 degC ambient) |
- Max thrust 2.103 kgf = 20.62 N per motor -> the model's assumed 2.1 kgf (motorConstant 2.06e-05 at maxRotVelocity 1000) matches; total 82.5 N, T/W 3.00 at 2.8 kg.
- Physical thrust coefficient kT = T/omega^2 = 5.25e-06 N/(rad/s)^2 (median over the table, 5.04-5.53e-06).
- Hover (700 g/motor): ESC throttle ~39 %, 10 980 rpm = 0.593 of max rpm (model: omega 577/1000 = 0.577), 6.15 A/motor, ~24.6 A total -> ~19.5 min hover on 10 Ah at 80 % usable (estimate, no payload margin).
- Real-FC note: thrust vs ESC throttle is close to linear on this sheet, so the real MPC_THR_HOVER should start near 0.39-0.42 (the sim's 0.48 comes from the sim's linear-omega command mapping and must not be copied to the FC).

## Review follow-up (2026-11-20, Opus review GO with changes; applied 2026-11-21)
- M1: test_takeoff.sh records the exit code of `--emit-profile-config`. 0 = use the profile, 2 = default
  vehicle, anything else = print the error and exit 1. Caveat: argparse also exits 2 on a malformed
  call. The call is fixed in the script, so this cannot happen in practice.
- M2: collision_radius 0.345 (from the odometry body). The guard hard_m override is dropped, so it is 0.40.
  Inflation stays 0.40, min_inflation_margin is 0.055, and the f450 FUEL launch overrides A* escape to 0.40/0.40.
- m1: MC_YAWRATE_P/I 0.2/0.1. m2: freqScale 1.99. m3: EKF2_MIN_RNG 0.08.
- m4: the hover/T-W test reads mass (summed over f450.sdf, f450_mid360.sdf and the included sensor models),
  maxRotVelocity, input_scaling and zero_position_armed from the SDF. A new test checks the SDF
  tfmini_lidar / px4flow include poses against the profile.
