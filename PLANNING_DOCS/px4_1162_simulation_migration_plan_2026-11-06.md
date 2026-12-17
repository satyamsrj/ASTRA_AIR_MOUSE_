# Moving the simulation from PX4 1.14.3 to PX4 1.16.2

6 Nov 2026. Status: plan written, work starting at Phase 1.

## Goal and approach

The real FC (Agam v6X-RT) runs PX4 1.16.2, while the simulation runs 1.14.3. The two versions differ
in how the safety landing works, so simulation results on 1.14.3 don't prove much about the drone.

Add 1.16.2 as a **second copy** next to 1.14.3 and switch between them with one environment
variable. The default stays 1.14.3 until 1.16.2 passes the gates below. Rollback is unsetting the
variable.

Time figures below are judgement, not measurements.

## What we found

Sources: three read-only agent audits plus my own source comparison. Items marked *inferred* have
not been tested.

**Our changes inside PX4 are small.** Of 90 added or changed files since the baseline, about 30 are
real NIDAR work. There are **no edits to PX4 flight code** under `src/`; the only file touched there
is a CMake model list.

| Item | Path | Porting |
|---|---|---|
| Model targets | `src/modules/simulation/simulator_mavlink/sitl_targets_gazebo-classic.cmake` | Add `iris_vlp16`, `x500_vlp16` |
| IMU vibration patch | `sitl_gazebo-classic/src/gazebo_imu_plugin.cpp`, `include/gazebo_imu_plugin.h`, `include/rotor_vibration.h` | `patch --dry-run` applies cleanly |
| Airframes 1025-1028 | `ROMFS/px4fmu_common/init.d-posix/airframes/` | IDs are free. Copy, drop the removed parameters, add to `CMakeLists.txt` |
| Models | `sitl_gazebo-classic/models/` x500, x500_vlp16, x500_mid360, x500_airy96, x500_jt128, iris_vlp16, iris_vlp16_cam, velodyne_vlp16 | Copy |
| MAVROS launch | `launch/mavros_posix_sitl.launch` | Same `fcu_url`, timeout, heartbeat and plugin blacklist edits |
| Warehouse world | `worlds/warehouse.world` | Only needed if a run still uses it |

LiDAR, flow and range plugins and the `tfmini_lidar` and `nidar_flow` models are in `catkin_ws/`, not
the PX4 tree. `nidar_livox_sim` does include headers from the PX4 tree, so it must be rebuilt for each
version.

**Airframe parameters:** `COM_ARM_EKF_YAW` and `BAT_V_EMPTY` no longer exist. `BAT1_V_EMPTY` stays.

**Build on Ubuntu 20.04: probably works.** CMake configure of `px4_sitl_default` passed here with
GCC 9.4, CMake 3.16, Gazebo 11.15 and MAVROS 1.20.1. A full build has not been run. `ninja` isn't
installed, so `make` is used.

**Main unknowns:**
1. Whether the full build completes on GCC 9 and protobuf 3.6.
2. MAVROS 1.20.1 against 1.16.2. PX4 still uses the same custom modes, but no one reports this pair
   (*inferred* to work).
3. How the safety landing behaves on the new EKF. Only testing can settle this.

## Phases and gates

### Phase 1: source and build (about half a day)
- Clone v1.16.2 with submodules to `simulation/PX4-Autopilot-v1.16.2`. It stays untracked for now.
- Add the folder to `.graphifyignore` first, so the graph hook doesn't index it.
- Port the items in the table above.
- Build `gazebo-classic_x500_vlp16` with `make`.

**Gate 1:** the build finishes, and the binary and plugins exist. 1.14.3 is untouched.

### Phase 2: version switch (about half a day)
- Resolve one variable, `PX4_SIM_DIR`, in `scripts/setup_env.sh`, defaulting to 1.14.3.
- Read it in:
  - `build_px4.sh` (including the tag)
  - `apply_mission_config.py` (one constant replacing about 8 joined paths)
  - `nidar_livox_sim/CMakeLists.txt`
  - `docker/jetson/make_context.sh`
  - `lidar_calib_check.py`, `verify_components.py`, `verify_flight.py`, `check_mount_geometry.py`,
    `spawn_vehicle_only.sh`, `pose_rig.sh`
- `$(find px4)` in `nidar_sim.launch` follows `ROS_PACKAGE_PATH`, so it needs no edit.

**Gate 2:** unset, everything resolves to 1.14.3 and one takeoff still works as before. Unit tests pass.

### Phase 3: first flight in simulation (about half a day)
Run `scripts/test_takeoff.sh false` on 1.16.2. Check boot, EKF vision fusion, the relay, arming,
`set_mode` to OFFBOARD and AUTO.LAND, setpoints, and landing.

**Gate 3:** it takes off, holds height and position, and lands, with MAVROS mode changes accepted.
If not, stop here and work out why.

### Phase 4: safety behaviour tests (about 1 day)
Each case runs 3 times on 1.16.2, logging ULog and `flight_envelope_guard` CSV. Cuts are injected
with `/mission/vision_cut` and `/localization/height_fault`.

| Test | Question | Pass |
|---|---|---|
| A. AUTO.LAND with no global position | Does it land in place, as the code says? | Under 0.3 m x/y from where it started |
| B. Cut, `EKF2_RNG_CTRL 0` (today's FC setting) | Does flow still hold position? | Compare drift against 1.14: 0.08-0.75 m |
| C. Cut, `EKF2_RNG_CTRL 1`, `EKF2_RNG_A_HMAX 1.0` | Does range give flow a usable scale? | Drift no worse than 1.14 |
| D. C, flying over survivors at cruise | Does height stay clean? | No height jump over 0.1 m |
| E. Height-fault path (`RNG_CTRL 1`, `HGT_REF 2`) | Does the switch still work at runtime? | Lands in control |
| F. x=y=0 fix on and off | Is the fix still needed with the filtered angle? | Record the height error both ways |
| G. Takeoff and landing with range-as-height active below 1 m | Any jump at the switch? | No lunge or bounce |

**Gate 4:** tests A, E and one of B or C pass. The result picks the `EKF2_RNG_CTRL` setting. **The FC
keeps its current parameters until you approve a change.**

### Phase 5: code and parameter updates (1-2 days, depends on Phase 4)
Expected only where the tests show a need:
- `relay_odometry.py:98-125, 139-141, 211-212`: cut and height-fault parameters.
- `apply_hardware_config.py:90-101`: real-drone `EKF2_RNG_CTRL`, `EKF2_RNG_A_HMAX`.
- `tools/flightlog/schema.py:97-98` and `pack.py:77`: ULog field names.
- Comments that state 1.14 behaviour: `behaviours.py:368-371, 428-433`, `flight_envelope_guard.py:205-211`.

Any behaviour that must differ between versions goes behind a parameter, not a version check in the
mission code. Re-run the affected Phase 4 tests.

### Phase 6: mission trials (overnight, each)
- Run 15 missions on 1.16.2 and 15 on 1.14.3, both on today's code. The last batch (29 Oct: 13 normal,
  2 safety, 0 crash) predates the 2 Nov changes, so it isn't a fair comparison.
- Include 1-2 injected cuts in each set.

**Gate 5:** no new crash type, and crash and safety-landing counts no worse than 1.14.3. With 15 runs
this can only catch large differences.

### Phase 7: switch the default (about half a day)
- Default `PX4_SIM_DIR` to 1.16.2 and keep 1.14.3 until the first real flights are done.
- Trim the 1.16.2 tree and decide how to store it.
- Update README, the Jetson guide (line 347 wrongly says the simulation runs 1.16.2), and
  `first_flight_test_pipeline_2026-11-04.md`.
- Commit only when you ask.

## Stop conditions and fallbacks
- **Build fails on GCC 9 or protobuf:** fix it in our copy if small. Otherwise build PX4 alone in a
  22.04 environment outside this dev container, which can't run Docker or QEMU, or try v1.15.x as a
  partial step.
- **MAVROS incompatible:** check for a parameter or plugin fix first; report before patching MAVROS.
- **Safety landing fails on 1.16.2 and not 1.14.3:** treat that as a real-drone finding and report it
  at once, because the FC runs this firmware.
- **Anything else:** unset `PX4_SIM_DIR` and the current simulation works as it does today.

## What this will not prove
- Real sensors: MTF-01P flow quality on the arena floor, LiDAR vibration, corridor drift.
- Whether the MTF-01P sends real gyro values. PX4 uses zeros if it does; that needs a capture from the
  FC (`EKF2_OF_GYR_SRC 1` is the fix).
- Differences in Agam's build. Run `ver all` and compare with standard v1.16.2.
- The serial link fault: the Jetson still reads nothing from TELEM3.

Tethered and carry tests remain required.

## Out of scope
- Newer Gazebo (not installable on 20.04).
- Any change to the FC or Jetson.
- The safety fixes from the risk review (guard landing exemption, `range_min`, heartbeat, mode
  confirmation). These are a separate decision and should be tested on 1.16.2 once it works.
