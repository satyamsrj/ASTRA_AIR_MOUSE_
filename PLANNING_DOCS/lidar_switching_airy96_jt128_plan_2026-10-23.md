# Alternate LiDARs on NIDAR: RoboSense Airy (96-beam) and Hesai JT128, switchable from the GCS and on the drone

**Date:** 23 Oct 2026.

**Status:** the simulation profiles (6.9, gates S0 and S1) are built and were trialled on 23–24 Oct; the results
are in section 13. That work is not committed yet. Everything else (drivers, the onboard manager, GCS switching,
hardware) is still a plan.

**Branch it describes:** `refactor/package-cleanup`, the stack that flew the two 15-run trials of 23 Oct.

**Builds on:**
- `jetson_orin_hardware_implementation_guide_2026-10-23.md` (the "Jetson guide"): the hardware, network, FC
  parameters and the Mid-360 calibration (its section 8). This document only adds what changes when the LiDAR
  changes.
- `run5_run10_root_cause_and_fix_plan_2026-10-22.md` and `trial_failures_and_fixes_2026-10-18.md`: the Mid-360
  baseline every alternate must be compared against.

**Goal.** One airframe that can fly with any of three LiDARs:

| Id | Sensor | Role |
|---|---|---|
| `mid360` | Livox Mid-360 | Current sensor. Verified in simulation; the trials' baseline |
| `airy96` | RoboSense Airy, 96-beam | Alternate |
| `jt128` | Hesai JT128 | Alternate |

The operator picks the LiDAR from the GCS, or from a shell on the drone. Everything that depends on the LiDAR then
follows that choice: driver, FAST-LIO, lever arms, PX4 parameters, FUEL and the pre-flight checks.

**How to read this document.**
- Section 1 is the summary and the decisions it asks for.
- Sections 2–4 explain why switching a LiDAR is more than swapping a driver.
- Sections 5–7 are the design: the software and the hardware.
- Sections 8–11 are calibration, compute budget, the operator runbook and the verification gates.
- Values marked **VERIFY** come from incomplete or conflicting vendor documents, or from user reports. Confirm
  them on the real sensor before relying on them.

---

## Contents

1. [Summary](#1-summary)
2. [The three sensors side by side](#2-the-three-sensors-side-by-side)
3. [Where the alternates go on the drone](#3-where-the-alternates-go-on-the-drone)
4. [What a LiDAR switch has to change](#4-what-a-lidar-switch-has-to-change)
5. [Design: LiDAR profiles](#5-design-lidar-profiles)
6. [Software work](#6-software-work)
7. [Hardware work](#7-hardware-work)
8. [Calibration for each new profile](#8-calibration-for-each-new-profile)
9. [Compute and data budget on the Orin Nano](#9-compute-and-data-budget-on-the-orin-nano)
10. [Operator runbook: switching the LiDAR](#10-operator-runbook-switching-the-lidar)
11. [Verification plan and gates](#11-verification-plan-and-gates)
12. [Risks, open items and decisions](#12-risks-open-items-and-decisions)
13. [Simulation profiles: what was built and how they flew](#13-simulation-profiles-what-was-built-and-how-they-flew)
14. [Sources](#14-sources)

---

## 1. Summary

**What we build:**
1. **A LiDAR profile per sensor** in one file (`nidar_config/config/lidar_profiles.yaml`). A profile holds the
   driver, network, field of view, IMU, mount and FAST-LIO settings, and the calibration status.
2. **The existing generator, extended**, turns the selected profile into every file that depends on the LiDAR.
   Today it does that for the Mid-360 only.
3. **An onboard LiDAR manager** on the Jetson does the switch, while the drone is disarmed and on the ground. It:
   1. checks the interlocks;
   2. regenerates the configuration;
   3. writes and reads back the PX4 lever-arm parameters;
   4. restarts the sensing, mapping and planning layer;
   5. waits for a health gate;
   6. rolls back if the gate fails.
4. **Two front ends to the same manager:**
   - a `nidar-lidar` command on the Jetson;
   - a LiDAR card on the GCS Hardware page, through two new backend endpoints.

**Three findings shape the design:**
- **Switching the driver alone would fly the drone with the wrong lever arms.**
  - FAST-LIO's body is the LiDAR's own IMU.
  - The guard's setpoint shift, PX4's `EKF2_EV_POS_*` (stored on the FC), the altitude datum and FUEL's view model
    are all derived from where that IMU sits (section 4).
  - So a switch must regenerate all of them together, or refuse.
- **Neither alternate can sit where the Mid-360 sits.**
  - Both see a hemisphere above their base plate: Airy 0°…+90°, JT128 about −4.5°…+90.5°.
  - Mounted upright on the top mast, in the open-top arena, they would see almost no floor and no survivors.
  - They go **upside down under the belly** (section 3).
- **Both alternates publish the same point layout:** `sensor_msgs/PointCloud2` with x, y, z, intensity (float32),
  ring (uint16) and an absolute per-point timestamp (float64).
  - One new FAST-LIO input path serves both.
  - The verified Mid-360 path (`lidar_type 1`, Livox CustomMsg) is left untouched.

**Decisions needed from you** (detail in 12.3):

| # | Decision | Recommendation |
|---|---|---|
| D1 | Mount for the alternates | Upside down under the belly, tilt chosen in simulation |
| D2 | Simulation profiles before hardware integration | Yes: prove each profile in the simulator first, as was done for every Mid-360 fix |
| D3 | GCS frontend additions (LiDAR card on Hardware; vehicle selector on Simulation) | Needed for switching from the GCS. **Needs your approval** (no-UI-change rule) |
| D4 | Who may trigger a switch | The GCS may switch directly when the interlocks pass, after an explicit confirmation |

---

## 2. The three sensors side by side

| | Livox Mid-360 (current) | RoboSense Airy, 96-beam | Hesai JT128 |
|---|---|---|---|
| Channels | 4-line non-repetitive scan (FAST-LIO `scan_line 4`) | 96 (a 192-beam version also exists) | 128 |
| FOV (H × V) | 360° × 59° | 360° × 90°, "hemispherical" | 360° × 189° (product page); 187° in the Dec 2024 brochure |
| Elevation window, sensor upright | −7° … +52° (`mission_config.yaml`) | 0° … +90° **VERIFY** | ≈ −4.5° … +90.5° **VERIFY** (a 189° vertical FOV that passes through the zenith) |
| Range at 10% reflectivity | 40 m | 30 m | 40 m (product page), 30 m (brochure); 60 m max |
| Point rate | 200,000 pts/s | 1,720,000 pts/s is listed for "192/96 beams". A reseller lists 860,000 for the 96-beam unit, so 1.72 M is probably the 192-beam figure. **VERIFY** | 1,152,000 pts/s, single return |
| Frame rate | 10 Hz | 10 Hz assumed. **VERIFY**: users report drops to 5–8 Hz on a Jetson (rslidar_sdk issue #258) | 10 Hz assumed. **VERIFY** |
| Angular resolution | Non-repetitive pattern | **VERIFY** | 0.4° (H) × 0.74° (V) |
| Size | 65 × 65 × 60 mm | Ø60 × 63 mm | Ø62.5 × 73 mm (page); Ø60 × 68 mm (brochure) |
| Weight | 265 g | < 240 g | 265 g (page); 250 g (brochure) |
| Power | 6.5 W | < 8 W | 9.5 W reported. **VERIFY** |
| Supply | 9–27 V DC | **VERIFY** | 9–32 V reported. **VERIFY** |
| Ethernet | 100BASE-TX (M12 cable split to RJ45) | Aviation connector and a 1.5 m aviation cable (vendor drawings). Physical layer **VERIFY** | 100BASE-TX reported. **VERIFY** |
| Built-in IMU | Yes, ~200 Hz, acceleration in g | Yes ("IMU integrated"). Users report ~200 Hz, acceleration in g, and IMU axes that differ from the point axes. **VERIFY** | Not stated by Hesai. The ROS driver has an IMU path (`send_imu_ros`). **VERIFY in the user manual** |
| Time sync | PTP (IEEE 1588), gPTP, GPS PPS | **VERIFY** | **VERIFY** (the driver publishes a PTP status topic) |
| Ingress rating | IP67 | **VERIFY** | IPX7 (product page) |
| ROS 1 driver | `livox_ros_driver2` | `rslidar_sdk`, catkin, Noetic | `HesaiLidar_ROS_2.0`, catkin, Noetic |
| Message | `livox_ros_driver2/CustomMsg` | `sensor_msgs/PointCloud2` | `sensor_msgs/PointCloud2` |
| Point fields | x y z reflectivity tag line offset_time | x y z intensity(f32) ring(u16) timestamp(f64), with `POINT_TYPE XYZIRT` | x y z intensity(f32) ring(u16) timestamp(f64) |
| IMU topic | `/livox/imu` | `/rslidar_imu_data`. Needs the build option `ENABLE_IMU_DATA_PARSE ON` and `imu_port` set | `/lidar_imu` (config `ros_send_imu_topic`) with `send_imu_ros: true` |
| Default address | `192.168.1.1XX` (from the serial number) | RoboSense's usual defaults: 192.168.1.200 → host 192.168.1.102, MSOP 6699, DIFOP 7788. **VERIFY** on the Airy | Driver defaults: 192.168.1.201, UDP 2368, PTC 9347. **VERIFY** |

**What follows from the table:**
- **Same weight class** (240–265 g). The dampers and the frame do not change.
- **4–6× the points of the Mid-360.** This is the main compute and recording cost on the Orin Nano (section 9).
- **The same point layout** from both alternate drivers, so one FAST-LIO path serves both (6.2).
- **Both IMUs need a bench check** of units and axes before FAST-LIO may use them (8, C1). The JT128 may have no
  usable IMU at all; then the fallback is the FC's IMU (6.3).

---

## 3. Where the alternates go on the drone

**Why the Mid-360 sits on the top mast, pitched 20°.** Its window is −7°…+52°. Upright, the −7° ray meets the
floor about 13 m out, beyond the walls. Pitching it 20° nose-down puts about 9% of the rays on the floor ahead
(Jetson guide 8.1).

**The alternates see the other hemisphere.** Their window starts at (Airy) or just below (JT128) the plane of
their base. The candidate mounts:

| Mount | Body elevation seen | Floor and survivors | Walls at cruise height | Overhead | Props, legs | Verdict |
|---|---|---|---|---|---|---|
| Upright on the top mast | Airy 0…+90°; JT128 −4.5…+90.5° | Airy never. JT128 only beyond ~20 m (1.6 m ÷ tan 4.5°): nothing in the arena | Only the part above the sensor | Full | The JT128's −4.5° rays may graze the prop discs | **Not usable** for a floor-level search |
| **Upside down under the belly** | Airy −90…0°; JT128 −90.5…+4.5° | Full | From the floor up to sensor height (JT128: a little above, at distance) | None | Props are outside the window. Legs and belly sensors are inside it and must be cropped | **Recommended** |
| On its side (axis horizontal) | Half sphere to one side | Partial | One side | One side | The drone's own body blocks half the view | Not recommended |

**Consequences of the belly mount. Each one is handled by the generator or the checks:**
1. **Blind band above the sensor.**
   - FUEL explores a thin slab around cruise height (`box_min_z 1.095`…`box_max_z 1.595` in camera_init today).
   - Whatever part of that slab lies above the sensor's horizon:
     - an upside-down Airy never sees;
     - the JT128 sees only beyond h ÷ tan 4.5°, which is 3.8 m for h = 0.3 m.
   - Unseen cells stay unknown, so frontiers there never clear and coverage tops out lower.
   - Two fixes, to be chosen in simulation (S1, section 11):
     - **(a)** cap the slab top at the sensor horizon (the generator writes `box_max_z`);
     - **(b)** tilt the upside-down sensor nose-up by t, so its forward view rises t above horizontal (the Mid-360's
       20° idea, mirrored).
   - Starting points for t: **0° for the JT128, 10–15° for the Airy.** Pick t with the same ray-cast used for the
     Mid-360's 20° (14 Oct estimate) and confirm it in a trial.
2. **No overhead view.**
   - The arena is open-top, so nothing above the drone needs seeing there.
   - In a building with beams or ceilings, this mount cannot see what the drone climbs into. Keep the guard's
     altitude ceiling conservative.
3. **Self-returns.**
   - Landing legs, and the TFmini, PMW3901 and A8 mini if they hang below the sensor, show up as points.
   - They need a crop box in FAST-LIO's preprocessing (6.2), generated from the measured layout (C4).
4. **Ground clearance.**
   - The sensor and its adapter (63–73 mm plus ~15 mm) must sit above the ground plane of the landing gear with a
     margin: at least 30 mm on a flat pad. **VERIFY** with the real legs.
   - The sensor window is close to the ground, so dust and grit at landing reach it. The JT128 reports window
     contamination itself.
5. **Belly real estate.**
   - The TFmini, PMW3901 and camera all look down too.
   - Place them so the LiDAR does not block their view, and so each sits in one compact crop-box region rather
     than scattered around the window.
6. **Centre of gravity.**
   - Moving ~250 g from the top mast to the belly lowers the CG.
   - Re-check `MPC_THR_HOVER` and the attitude response on the first hover with each profile (Jetson guide 15.2).

---

## 4. What a LiDAR switch has to change

Today the generator (`apply_mission_config.py`) derives all of this from one block, `nidar.lidar_mid360`. Each row
must follow the selected LiDAR. A switch that misses any row flies the drone with that error.

| # | Item | Read by | Mid-360 today | For Airy / JT128 |
|---|---|---|---|---|
| 1 | Driver and its config | `hw_drivers.launch` | `livox_ros_driver2`, `MID360_config.json` | `rslidar_sdk` / `HesaiLidar_ROS_2.0` config (6.1) |
| 2 | Point and IMU topics, message type | FAST-LIO `common.lid_topic`, `imu_topic`, `preprocess.lidar_type` | `/livox/lidar` CustomMsg, type 1 | PointCloud2, new type 5 (6.2) |
| 3 | `scan_line`, `blind`, `det_range`, `point_filter_num`, `filter_size_surf` | FAST-LIO | 4, 0.2, 40, 4, 0.5 | 96/128, from the crop (C4), 30–40, higher (9) |
| 4 | IMU → LiDAR extrinsic (`extrinsic_T`, `extrinsic_R`) | FAST-LIO | Mid-360 factory values | Per sensor (C1, C2) |
| 5 | Mount rotation (`imu_to_body_R`) | FAST-LIO `imu_cbk` | R_y(20°) | Upside down: R_x(180°), combined with the tilt t |
| 6 | IMU units | FAST-LIO | g; rad/s | Acceleration is rescaled at initialisation (`IMU_Processing.hpp:266`). **Gyro must be rad/s** (6.3) |
| 7 | `tfmini_mount_offset`, `camera_init_world_z` | FAST-LIO altitude datum | 0.22208, 0.42478 | The body (sensor IMU) height changes |
| 8 | `body_offset_in_base` | Guard (`flight_envelope_guard.yaml`) | [−0.00475, 0.02329, 0.16478] | New lever arm |
| 9 | `EKF2_EV_POS_X/Y/Z` | PX4. **Stored on the FC** | From the Mid-360 IMU | Rewritten on the FC by every switch, then read back |
| 10 | `EKF2_EV_DELAY` | PX4 | Tuned for the Mid-360 path | Re-tuned per profile (Jetson guide 15.1) |
| 11 | URDF and TF (LiDAR frame) | robot_state_publisher, RViz, GCS map | `x500_mid360.urdf`, `livox_frame` | Per profile; one frame name, `lidar_frame` |
| 12 | FUEL view model: `perception_utils/lidar_pitch`, `lidar_el_min`, `lidar_el_max`, `top_angle` | FUEL (`perception_utils.cpp`) | 20°, −7°, +52° | The body-frame window of the upside-down sensor (6.4) |
| 13 | FUEL exploration slab top (`box_max_z`) | FUEL launch | 1.595 | Capped at the sensor horizon if fix (a) is chosen (3) |
| 14 | Self-return crop | FAST-LIO | `blind 0.2` | `blind` plus a body crop box (6.2) |
| 15 | Network address and ports | Driver, Jetson network | 192.168.1.1XX; 56100–56501 | 6699/7788/IMU port; 2368/9347 (7.4) |
| 16 | Slip and starvation thresholds (`flow.degen_info_min`, BT `starve_frac`) | FAST-LIO, mission tree | Tuned on Mid-360 point counts | Re-tuned by replay: more points means more matches (C7) |
| 17 | Raw-recording topics | `hw_bringup.sh` bag | `/livox/lidar /livox/imu` | Packet topics (6.5) |
| 18 | GCS liveness | `gcs_ros_bridge.py` | Subscribes to `/livox/lidar` | `/nidar/lidar/health` (6.7) |
| 19 | Power rail | BEC B | 6.5 W | Up to ~10 W (7.3) |
| 20 | Mount | Mechanics | Top mast, 20° | Belly, upside down (3) |

Rows 4–13 are the safety-relevant ones. A wrong lever arm or mount rotation turns every yaw into a position error,
and PX4 fuses it as truth. The switch therefore regenerates rows 1–17 as one set from one profile, and the
pre-flight check refuses TAKEOFF if the FC's values (row 9) differ from the profile.

---

## 5. Design: LiDAR profiles

### 5.1 The profile file

`nidar_config/config/lidar_profiles.yaml` is tracked in git. It holds the model defaults and, once measured, each
unit's calibration. Example (values marked VERIFY or TBD are filled from sections 7–8):

```yaml
lidar_profiles:
  mid360:
    model: livox_mid360
    driver: livox_ros_driver2
    input: livox_custom             # FAST-LIO lidar_type 1 (unchanged)
    topics: {points: /livox/lidar, imu: /livox/imu}
    network: {ip: 192.168.1.1XX, host_ip: 192.168.1.50}
    fov_upright_deg: {el_min: -7.0, el_max: 52.0}
    imu:
      source: internal              # internal | fc
      offset_in_lidar: [0.011, 0.02329, -0.04412]
      R_imu_to_lidar: identity
      gyro_scale: 1.0               # 1.0 = rad/s already; 0.0174533 = deg/s
    mount: {location: top_mast, xyz_in_base: [0.0, 0.0, 0.21], rpy_deg: [0.0, 20.0, 0.0]}
    fast_lio: {scan_line: 4, blind: 0.2, det_range: 40, point_filter_num: 4, degen_info_min: 10.0}
    px4: {ev_delay_ms: TBD}
    calib: {serial: TBD, status: none, date: null}   # none | bench | carried | flown

  airy96:
    model: robosense_airy_96
    driver: rslidar_sdk
    input: xyzirt_abs               # FAST-LIO lidar_type 5 (new, 6.2)
    topics: {points: /rslidar_points, imu: /rslidar_imu_data, packets: /rslidar_packets}
    network: {ip: 192.168.1.200, host_ip: 192.168.1.50, msop: 6699, difop: 7788, imu_port: VERIFY}
    fov_upright_deg: {el_min: 0.0, el_max: 90.0}          # VERIFY
    imu: {source: internal, offset_in_lidar: VERIFY, R_imu_to_lidar: from_C1, gyro_scale: from_C1}
    mount: {location: belly, xyz_in_base: TBD, rpy_deg: [180.0, TBD_tilt, 0.0]}
    crop_box_body: TBD                                      # legs, belly sensors (C4)
    fast_lio: {scan_line: 96, blind: 0.3, det_range: 30, point_filter_num: 13, degen_info_min: TBD}
    px4: {ev_delay_ms: TBD}
    calib: {serial: TBD, status: none, date: null}

  jt128:
    model: hesai_jt128
    driver: hesai_ros_driver
    input: xyzirt_abs
    topics: {points: /lidar_points, imu: /lidar_imu, packets: /lidar_packets}
    network: {ip: 192.168.1.201, host_ip: 192.168.1.50, udp_port: 2368, ptc_port: 9347}
    fov_upright_deg: {el_min: -4.5, el_max: 90.5}          # VERIFY
    imu: {source: internal, offset_in_lidar: VERIFY, R_imu_to_lidar: from_C1, gyro_scale: from_C1}  # or source: fc
    mount: {location: belly, xyz_in_base: TBD, rpy_deg: [180.0, TBD_tilt, 0.0]}
    crop_box_body: TBD
    fast_lio: {scan_line: 128, blind: 0.3, det_range: 40, point_filter_num: 17, degen_info_min: TBD}
    px4: {ev_delay_ms: TBD}
    calib: {serial: TBD, status: none, date: null}
```

`point_filter_num` is coprime with the channel count on purpose (section 9).

### 5.2 Generated files, one set per profile

The generator writes, per profile, to `generated/<id>/` (5.3):

| File | Contents | Today's equivalent |
|---|---|---|
| `fast_lio.yaml` | Topics, `lidar_type`, extrinsics, `imu_to_body_R`, `imu_gyr_scale`, crop box, datum offsets, flow block, back-face rejection | `nidar_sim_mid360.yaml` |
| `driver.yaml` / `driver.json` | The vendor driver's config with this profile's address, ports, frame and topics | `MID360_config.json` |
| `robot.urdf` | `base_link` → `lidar_frame` | `x500_mid360.urdf` |
| `guard.yaml` | `body_offset_in_base` | `flight_envelope_guard.yaml` |
| `fuel_view.yaml` | `perception_utils/*` window, `box_max_z` | Literal `<param>`s in `algorithm.xml` |
| `px4_lidar.params` | `EKF2_EV_POS_X/Y/Z`, `EKF2_EV_DELAY` | Airframe file / Jetson guide 7.4 |
| `profile.lock` | Profile id, profile file hash, generator version, time | – |

The FUEL values are literal `<param>` lines in `algorithm.xml` today. They move into a loaded `fuel_view.yaml`, so
a switch never edits a tracked file on the drone.

### 5.3 Where the selection lives

- **`/nidar_state/active_lidar`** holds the selected profile id. It is a host directory bind-mounted into the
  container, so the selection survives reboots and container rebuilds, and is never a git change.
- **`/nidar_state/generated/<id>/`** holds the generated sets, one per profile, so a switch back is instant and
  produces the same files.
- **Measured calibration goes into `lidar_profiles.yaml` and is committed**, so it is reviewed like any other
  change.

### 5.4 ROS interface

- **The Mid-360 path stays exactly as verified:** `/livox/lidar` CustomMsg and `lidar_type 1`. Nothing in it
  changes.
- **The alternates feed FAST-LIO straight from their drivers' topics.** There is no conversion node, because at
  ~30 MB/s a copy costs real CPU (section 9).
- **One small health topic for everything outside the drone:** `/nidar/lidar/health` at 1 Hz (6.6). The GCS
  watches only this topic.

### 5.5 The switch, end to end

```
 GCS Hardware page ── POST /api/hardware/lidar/select ──► GCS backend ── ROS service ──┐
                                                                                        ▼
 Jetson shell: nidar-lidar select jt128 ───────────────────────────────► lidar_manager (onboard)
                                                                          1  interlocks: disarmed, landed,
                                                                             mission idle, request confirmed
                                                                          2  profile calibrated? sensor detected?
                                                                          3  generate /nidar_state/generated/jt128/
                                                                          4  write + read back EKF2_EV_POS_*, EV_DELAY
                                                                          5  restart sensing/mapping/planning
                                                                          6  health gate (rates, clocks, FAST-LIO)
                                                                          7  commit active_lidar, or roll back
                                                                                        │
                                       /nidar/lidar/health (1 Hz) ◄─────────────────────┘
```

---

## 6. Software work

### 6.1 Drivers

**RoboSense `rslidar_sdk`** (RSAIRY and Airy IMU parsing since v1.5.17):
- Clone with submodules (`rs_driver`) into `catkin_ws/src` and pin the commit.
- Dependencies: `libpcap-dev`, `libyaml-cpp-dev`. The ROS 1 build is catkin; it detects `roscpp` itself.
- In its `CMakeLists.txt`: `set(POINT_TYPE XYZIRT)`. This is not a CMake option; the file must be edited.
- Build with `-DENABLE_IMU_DATA_PARSE=ON` (default OFF).

Config (`generated/airy96/driver.yaml`):

```yaml
common:
  msg_source: 1                 # online LiDAR
  send_packet_ros: true         # packets for the raw recording (6.5)
  send_point_cloud_ros: true
lidar:
  - driver:
      lidar_type: RSAIRY
      msop_port: 6699
      difop_port: 7788
      imu_port: VERIFY          # 0 = no IMU
      min_distance: 0.2         # coarse crop; FAST-LIO's blind/crop box do the fine one
      max_distance: 30
      use_lidar_clock: true     # with PTP (7.5); false = host receive time
      dense_points: true        # drop NaN points
      ts_first_point: true      # header stamp = first point
    ros:
      ros_frame_id: lidar_frame
      ros_send_point_cloud_topic: /rslidar_points
      ros_send_imu_data_topic: /rslidar_imu_data
      ros_send_packet_topic: /rslidar_packets
```

**Hesai `HesaiLidar_ROS_2.0`** (JT128 listed; ROS 1 Noetic via catkin):
- Clone with the `HesaiLidar_SDK_2.0` submodule and pin the commit.
- Dependencies: `libboost-all-dev`, `libyaml-cpp-dev`.
- The SDK decodes the JT128 with the same parser class as the OT128 and Pandar128 (`Udp1_4Parser`).

Config (`generated/jt128/driver.yaml`):

```yaml
lidar:
  - driver:
      source_type: 1            # 1 live, 2 pcap, 3 packet rosbag
      lidar_udp_type:
        device_ip_address: 192.168.1.201
        udp_port: 2368
        ptc_port: 9347
        host_ip_address: 192.168.1.50
      use_timestamp_type: 0     # 0 = the LiDAR's timestamps (with PTP); 1 = receive time
    ros:
      ros_frame_id: lidar_frame
      ros_send_point_cloud_topic: /lidar_points
      send_imu_ros: true
      ros_send_imu_topic: /lidar_imu
      send_packet_ros: true
      ros_send_packet_topic: /lidar_packets
```

Details of the Hesai driver that matter for FAST-LIO:
- `header.stamp` is the **frame start**.
- Each point carries its own `timestamp` (float64).
- The IMU message copies the SDK's values **without unit conversion**; the deg→rad and g→m/s² lines are commented
  out in the driver.

Both drivers build only in the hardware image, plus the simulation image for packet replay.

### 6.2 FAST-LIO input for the Airy and the JT128

FAST-LIO's PointCloud2 handlers expect a per-point time **offset** (Velodyne `time` float, Ouster `t`). Both
alternates send an **absolute** time, so a new input type is added. The Mid-360 path (`lidar_type 1`) is not
touched.

```cpp
// preprocess.h
enum LID_TYPE{AVIA = 1, VELO16, OUST64, MARSIM, XYZIRT_ABS};  // 5: rslidar_sdk XYZIRT, Hesai ROS 2.0

namespace xyzirt_abs_ros {
  struct EIGEN_ALIGN16 Point {
    PCL_ADD_POINT4D;
    float intensity;
    std::uint16_t ring;
    double timestamp;             // absolute seconds, one per point
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  };
}
POINT_CLOUD_REGISTER_POINT_STRUCT(xyzirt_abs_ros::Point,
    (float, x, x)(float, y, y)(float, z, z)(float, intensity, intensity)
    (std::uint16_t, ring, ring)(double, timestamp, timestamp))
```

**The handler** (`Preprocess::xyzirt_abs_handler`):
1. Convert with `pcl::fromROSMsg`. It matches fields by name and reads the offsets from the message, so both
   drivers' layouts work.
2. Skip NaN points.
3. Find **t0 = the earliest point timestamp** in the scan.
4. Set `curvature = (timestamp − t0) × 1000`, in ms (FAST-LIO's convention). FAST-LIO already sorts the points by
   this before de-skewing.
5. Keep every `point_filter_num`-th point.
6. Drop points inside `blind` and inside the **body crop box**. The crop box is new: legs and belly sensors, given
   in the LiDAR frame by the generator.
7. Expose t0 as the scan start.

**Scan start time in `laserMapping.cpp`.** In `standard_pcl_cbk`, for type 5, push **t0** into `time_buffer`
instead of `msg->header.stamp`.
- The two drivers mean different things by the header (frame start, first point, or last point, depending on
  `ts_first_point`).
- t0 means the same thing for both.

**Unit tests** (synthetic clouds):
- offsets in ms;
- t0 taken from the earliest point even when the points are unsorted;
- NaN points dropped;
- `blind` and the crop box applied;
- the decimation pattern.

### 6.3 IMU handling

- **Acceleration units need no change.** FAST-LIO rescales acceleration by g / |mean| at initialisation
  (`IMU_Processing.hpp:196, 266, 368`), so g and m/s² both work, as with the Mid-360.
- **Gyro units must be rad/s.**
  - The Hesai driver passes the SDK's numbers through unconverted. If they are deg/s, FAST-LIO sees every rotation
    57× too large and diverges at once.
  - Add `imu_gyr_scale` (default 1.0) to `imu_cbk`, next to the existing `imu_to_body_R` rotation
    (`laserMapping.cpp` ~767).
  - Bench test C1 decides between 1.0 and π/180.
- **IMU axes versus point axes.**
  - Users report that the Airy's IMU frame is rotated relative to its point frame (rslidar_sdk issues #197, #203).
    One user proposes `extrinsic_R [0,-1,0, -1,0,0, 0,0,-1]` for FAST-LIO; treat that only as a starting guess.
  - Measure the real rotation in C1. It goes into `extrinsic_R`, never into the driver.
- **Fallback when there is no usable internal IMU** (possible for the JT128): `imu.source: fc`.
  - FAST-LIO reads `/mavros/imu/data`. The body becomes `base_link`, so `body_offset_in_base` and `EKF2_EV_POS_*`
    are zero.
  - This is the path the simulated VLP-16 vehicle already uses (`nidar_sim.yaml`).
  - On hardware it needs ≥ 200 Hz IMU on TELEM2: add `HIGHRES_IMU` and `ATTITUDE_QUATERNION` to `extras.txt`
    (Jetson guide 7.5).
  - The IMU and LiDAR clocks also need aligning (`time_offset_lidar_to_imu`, measured in C5).
  - Expect it to be weaker than an internal IMU: the clocks differ, the serial link adds latency, and the FC IMU
    sits away from the LiDAR.

### 6.4 Generator

**`apply_hardware_config.py --lidar <id>`** (the hardware generator from Jetson guide 6.1, item 5) gets a `--lidar`
argument. `apply_mission_config.py` (simulation) reads the profile through `vehicle.model`
(`x500_airy96`, `x500_jt128`).

Changes:
1. **Full mount rotation.** Generalise `mid360_mount()` from pitch only to R = R_z(yaw)·R_y(pitch)·R_x(roll).
   - The upside-down sensor is roll 180° plus the tilt t.
   - `imu_to_body_R`, `extrinsic_T/R`, the guard's `body_offset_in_base`, `EKF2_EV_POS_*` and the URDF all come from
     the same R, as they do for the Mid-360 today.
2. **FOV window in body frame.**
   - FUEL's tilted model accepts any window: it is active whenever `lidar_el_max > lidar_el_min`
     (`perception_utils.cpp:16, 94–103`).
   - Upside down, the sensor's window [a, b] becomes [−b, −a] in the body frame, before the tilt.
3. **Checks before writing.** The generator refuses to write when:
   - a prop disc lies inside the window and is not cropped;
   - the crop box misses a measured leg or sensor;
   - the ground clearance (section 3, item 4) is too small;
   - the exploration slab cannot be observed (section 3, item 1);
   - a flight build is asked for a profile whose `calib.status` is `none`. `--bench` builds are allowed.

### 6.5 Launch files and recording

- **`hw_drivers.launch lidar:=<id>`** includes `lidar_mid360.launch`, `lidar_airy96.launch` or
  `lidar_jt128.launch`. Each holds its driver node, loading its config from `/nidar_state/generated/<id>/`.
- **`nidar_mapping.launch`** takes a `lidar_profile` argument and loads that profile's `fast_lio.yaml` and URDF.
  This replaces its `vehicle == 'x500_mid360'` switch.
- **FUEL** loads `generated/<id>/fuel_view.yaml`.
- **`hw_bringup.sh`** reads `/nidar_state/active_lidar`. `--lidar <id>` overrides it for bench work.
- **Raw recording.** Decoded clouds from the alternates are 22–37 MB/s, about 40–65 GB per 30 minutes (section 9).
  - Record the **packet** topics and the IMU instead: `/rslidar_packets /rslidar_imu_data` or
    `/lidar_packets /lidar_imu`, plus the usual `/flow/velocity /tfmini/range /mavros/imu/data`.
  - Replay decodes the packets again through the same driver: rslidar_sdk's packets-from-ROS mode, or Hesai
    `source_type: 3`.
  - `tools/lio_replay/replay_lio.sh` gets a `--lidar <id>` option for this.

### 6.6 Onboard LiDAR manager (switching on the drone)

New node `nidar_hardware/scripts/lidar_manager.py`.

**Where it runs.** It starts first and owns the rest of the onboard stack's roslaunch process group, the same way
the GCS backend's `sim_service.py` owns a simulation run. It therefore survives the restart it performs.
`hw_bringup.sh` starts the manager, and the manager starts the stack with the active profile.

**Interface:**

| Name | Type | Purpose |
|---|---|---|
| `/nidar/lidar/list` | service | Profiles, their calibration status, the active id, the detected sensors |
| `/nidar/lidar/select` | service `{id, dry_run}` → `{ok, detail}` | Runs the switch below. `dry_run` runs only the checks |
| `/nidar/lidar/health` | topic, 1 Hz | Active id, detected ids, points Hz, IMU Hz, clock offset (ms), packet loss, FAST-LIO Hz, calibration status, `ok`, `reason` |

**Detecting what is plugged in:**
- For 2 s, listen on each profile's data port (Livox point port, RoboSense MSOP 6699, Hesai 2368).
- Ping each profile's IP.
- Report every match.
- **A mismatch between the active and the detected sensor is reported, never fixed silently.** Health goes red and
  TAKEOFF is refused (6.8).

**The switch, step by step:**
1. **Interlocks.**
   - `/mavros/state` disarmed;
   - `/mavros/extended_state` ON_GROUND;
   - mission tree idle;
   - the request carries `confirm`.
   - If any fails, refuse with the reason.
2. **Profile checks.**
   - The target profile exists and its calibration status allows flight. Otherwise the switch is bench-only and is
     labelled so.
   - The target sensor is detected.
3. **Generate** `generated/<id>/` and compare with `profile.lock`.
4. **PX4 parameters.**
   - Write `EKF2_EV_POS_X/Y/Z` and `EKF2_EV_DELAY` with MAVROS `param set`, then read every one back. A mismatch
     aborts the switch.
   - **VERIFY:** that PX4 1.14's EKF2 applies these without a reboot. If not, the manager asks for an FC reboot
     and waits for it.
5. **Restart** the sensing, mapping and planning layer with the new profile. MAVROS may stay up.
6. **Health gate**, within 60 s:
   - points ≥ 9 Hz;
   - IMU ≥ 190 Hz;
   - point and IMU clocks agree to within 5 ms, and are within 0.15 s of ROS time;
   - FAST-LIO initialised and still: ≤ 2 cm drift over 10 s on the ground.
7. **Commit or roll back.**
   - Gate passed: write `active_lidar`.
   - Gate failed: restore the previous profile (files, PX4 parameters, restart) and report both the failure and
     the rollback.

**Command line** (`nidar-lidar`, a thin client of the same services; it works over SSH when the GCS is down):

```bash
nidar-lidar status            # active, detected, health, calibration status
nidar-lidar detect            # what is plugged in right now
nidar-lidar select jt128      # asks for confirmation; --dry-run runs only the checks
nidar-lidar list              # profiles and calibration status
```

### 6.7 GCS (switching from the GCS)

**Backend** (`nidar_gcs/backend/app/main.py`, with a ROS call through the existing `ros_link`/`gcs_ros_bridge`):

| Endpoint | Does |
|---|---|
| `GET /api/hardware/lidar` | Profiles, active, detected, health (from `/nidar/lidar/list` and `/nidar/lidar/health`) |
| `POST /api/hardware/lidar/select` `{id, confirm: true}` | Calls `/nidar/lidar/select` and streams progress to `/api/ws/events`: SWITCHING → GENERATED → PX4 PARAMS SET → STACK RESTARTED → HEALTH OK, or ROLLED BACK with the reason |
| `/api/ws/hardware` | Adds the LiDAR health block |

**Bridge change** (`gcs_ros_bridge.py`), needed even for the Mid-360:
- Today the bridge checks LiDAR liveness by subscribing to `/velodyne_points` and `/livox/lidar` with `AnyMsg`.
  `AnyMsg` skips deserialisation, but **every byte still crosses the network**.
- In the simulator that is local. On the drone the bridge runs on the GCS laptop and the topics come over Wi-Fi:
  - Mid-360: ~4 MB/s, about 30 Mbit/s;
  - JT128: ~30 MB/s, which would saturate the link.
- Switch liveness to `/nidar/lidar/health` in hardware mode.
- The same applies to the bridge's `/camera/image_raw` subscription. Video should come over RTSP or as compressed
  JPEG.

**Frontend. Needs your approval** (no-UI-change rule):
- **Hardware page: a LiDAR card.**
  - Shows: active sensor, detected sensor, health, calibration status.
  - A profile drop-down and a **SWITCH LIDAR** button. The button opens a confirmation listing what will happen
    (stack restart, PX4 parameters written) and the interlock state.
  - Disabled while armed or in the air.
- **Simulation page: a vehicle selector** (`x500_mid360`, `x500_airy96`, `x500_jt128`) before START. It sets
  `vehicle.model` and runs the generator.

**GCS prerequisites (from the 23 Oct UI check):**
- **Hard-coded backend address.** The Hardware page's calls to `localhost:8000` must follow the page's own address,
  as the Simulation page does. Today they reach whatever answers on port 8000.
- **Placeholder telemetry.** When "connected", `/api/hardware/status` returns fixed values: position
  (2.43, −1.21, 1.50), all subsystems ONLINE. It must be wired to the drone before any hardware control from the
  GCS can be trusted, the LiDAR switch included.

### 6.8 Pre-flight checks (`mission_commander.py`)

These are added to the Jetson guide 6.2 list. Each names what failed:
- active profile = detected sensor;
- profile calibration status is `carried` or `flown`; `bench` allows props-off tests only;
- the FC's `EKF2_EV_POS_*` and `EKF2_EV_DELAY` equal the profile's;
- FAST-LIO was started with this profile (the profile id is published as a parameter);
- points ≥ 9 Hz, IMU ≥ 190 Hz, clock offset < 0.15 s.

### 6.9 Simulation profiles (prove it before hardware)

**New vehicles `x500_airy96` and `x500_jt128`:**
- A Gazebo ray sensor, upside down on the belly, over the profile's window: 96 or 128 vertical samples.
- Horizontal samples reduced if Gazebo cannot keep real time. The GPU setting stays as it is.

**A small sim publisher emits exactly what the real driver sends:**
- the XYZIRT layout with absolute per-point timestamps;
- the IMU in the sensor's own axes and units: Airy acceleration in g, the measured gyro unit.

This exercises the new FAST-LIO type, the gyro scale, the upside-down generator and the switch before any
hardware exists.

**Verification ladder, the same one used for the Mid-360 fixes:**
1. Replays.
2. A 10-run trial per profile.
3. A comparison with the Mid-360 trial-2 baseline (23 Oct): 15/15 completed, 0 terminations, coverage median 93%,
   73/90 survivors found.

---

## 7. Hardware work

### 7.1 Quick-swap mounts

- **Two fixed mounting points:**
  - the top mast with the Mid-360's 20° adapter (existing);
  - a belly plate for the alternates.
- **One adapter per sensor**, keyed with two dowel pins (Ø3 mm into reamed holes) and held by four screws. The
  sensor returns to the same pose (≈ 0.2 mm, 0.1°) without re-measuring.
- **Label each adapter** with its profile id and the sensor serial. A profile's calibration belongs to that
  sensor-and-adapter pair; repeat C3 only when the adapter changes.
- **Dampers** rated for 240–265 g, as for the Mid-360. With the sensor's own IMU in use, vibration isolation
  matters as much as for the Mid-360 (Jetson guide L8).
- **Belly layout** per section 3, items 3–5: legs tall enough, belly sensors grouped into one crop region.

### 7.2 Harness

- **One keyed bulkhead connector** on the frame carries 12 V, GND and the Ethernet pairs.
- **A short pigtail per sensor:**
  - Mid-360: its M12 split cable;
  - Airy: aviation-connector cable (vendor 2D drawing);
  - JT128: per its manual (**VERIFY**).
- Strain relief at both ends, as the vibration rules in Jetson guide 8.1 require.

### 7.3 Power

| Sensor | Power | Supply window |
|---|---|---|
| Mid-360 | 6.5 W | 9–27 V |
| Airy 96 | < 8 W | **VERIFY** |
| JT128 | ~9.5 W reported | 9–32 V reported. **VERIFY** |

- BEC B (12 V, Jetson guide 3.3) should supply **≥ 2 A**: any LiDAR, plus the camera and the switch.
- **VERIFY** each LiDAR's start-up current before sharing the rail with the camera.

### 7.4 Ethernet and addresses

| Device | IP | Sends to | Ports |
|---|---|---|---|
| Jetson eth0 | 192.168.1.50/24 (unchanged) | – | – |
| Mid-360 | 192.168.1.1XX (unchanged) | 192.168.1.50 | 56100–56501 |
| Airy 96 | **192.168.1.200** | 192.168.1.50 | MSOP 6699, DIFOP 7788, IMU port **VERIFY** |
| JT128 | **192.168.1.201** | 192.168.1.50 | UDP 2368, PTC 9347 |

- Set each sensor's IP and destination **once**, in its web page or vendor tool.
- The addresses and ports do not collide. Two LiDARs can therefore be connected on the bench for side-by-side
  recordings, and detection (6.6) is never ambiguous.
- The Jetson's network configuration does not change.
- **Airy physical layer.** If the Airy is automotive Ethernet (100BASE-T1 or 1000BASE-T1) rather than
  100BASE-TX, it needs a T1-to-RJ45 media converter: tens of grams and 1–2 W. **VERIFY** in the Airy user guide
  before ordering parts.

### 7.5 Time synchronisation

The rule: **point times and IMU times must come from the same clock**, and that clock must be ROS time, for flow
fusion and `EKF2_EV_DELAY` (Jetson guide 8.4).

**Target: PTP.**
- On the Jetson host:
  - `ptp4l -i eth0` as master;
  - `phc2sys`, so the NIC clock follows the system clock.
- Each LiDAR is set to PTP slave in its web page.
- The drivers keep the LiDAR's timestamps: rslidar `use_lidar_clock: true`, Hesai `use_timestamp_type: 0`.
- One PTP master serves all three LiDARs, the Mid-360 included.
- **VERIFY:**
  - `ethtool -T eth0` on the Orin Nano shows hardware timestamping. If not, software timestamping is still
    sub-millisecond on a quiet link.
  - Each alternate supports PTP.

**Fallback before PTP works: receive-time stamping** (rslidar `use_lidar_clock: false`, Hesai
`use_timestamp_type: 1`).
- Use it only if C5 shows that the IMU stamps follow the same clock as the points.
- If the points are host-stamped while the IMU keeps the LiDAR clock, FAST-LIO mixes clocks and diverges.

---

## 8. Calibration for each new profile

These steps mirror the Jetson guide's L1–L8. The pass criteria are the same unless stated.

**C1: IMU units and axes** (bench, sensor alone, before mounting):
1. Leave the sensor static and upright for 30 s. The norm of the acceleration gives its unit: ≈ 1.0 means g,
   ≈ 9.81 means m/s². Note the direction of gravity in IMU axes.
2. Fit the table plane in the point cloud and take its normal in LiDAR axes. Steps 1 and 2 together fix the
   IMU→LiDAR rotation about the horizontal axes.
3. Turn the sensor 90° about its vertical axis on an edge jig, and integrate the gyro over the turn:
   - 90 means deg/s, 1.571 means rad/s, which sets `gyro_scale`;
   - the sign gives the axis direction;
   - the yaw between the first and last scans (ICP) fixes the IMU yaw relative to the points.
4. Repeat step 3 about both horizontal axes, with the sensor on its side on the jig, to confirm the full rotation.

Result: `R_imu_to_lidar` (→ `extrinsic_R`) and `gyro_scale`. For the Airy, compare the result with the
user-reported guess (6.3); it does not replace the measurement.

**C2: IMU position inside the sensor.**
- Take it from the vendor drawing: Airy 2D drawing, JT128 user manual.
- It is a few centimetres; LI-Init (Jetson guide L7) is the cross-check.

**C3: Mount pose relative to the FC IMU.**
- Measure position (±5 mm) and tilt (inclinometer, ±0.5°), as in L2.
- Confirm with the IMU on the levelled drone:
  - upside down, gravity reads **a_z ≈ −1 g** in the sensor's axes (upright reads +1 g);
  - the tilt is t = atan2 of the forward component against a_z, sign per C1's axes.
- If the IMU and the inclinometer differ by more than 0.5°, use the IMU value.

**C4: Self-returns and the crop box.**
- Record props off and props on (tethered, hover throttle).
- Every leg, sensor or prop return must fall inside `blind` or the crop box. The generator writes the box from the
  measured layout; this step checks it.
- Keep the box tight: too large a box costs real points near the floor.

**C5: Clocks.**
- Point stamps against IMU stamps: < 5 ms apart.
- Both against `rostime now`: < 0.15 s, and not growing over 10 minutes.
- Fallback IMU path only: measure `time_offset_lidar_to_imu`.

**C6: Static and carry tests.** L5 and L6 unchanged:
- 120 s static, ≤ 2 cm and ≤ 0.3°;
- 1 m moves with the right signs;
- 360° turn;
- arena loop closure < 0.10 m;
- the known weak band.

**C7: Tuning by replay.** Replay the profile's own recordings (6.5) to choose:
- `point_filter_num` and `filter_size_surf` (section 9);
- `degen_info_min`: today 10, set for the Mid-360's 65–90 matched points per scan in simulation; denser sensors
  match more, so it scales up;
- the back-face votes;
- the mission tree's `starve_frac`.

Use the rule the Mid-360 fixes used: **keep a setting only if it beats the current one on every recording.**

**C8: Record the result** in `lidar_profiles.yaml`: serial, date, `calib.status`. The status moves from `bench`
(C1–C5) to `carried` (C6) to `flown` (after F2, section 11).

---

## 9. Compute and data budget on the Orin Nano

| | Mid-360 | Airy 96 | JT128 |
|---|---|---|---|
| Points per second | 200 k | ~860 k (**VERIFY**) | 1,152 k |
| Points per 10 Hz scan | ~20 k | ~86 k | ~115 k |
| Decoded cloud | ~4 MB/s (CustomMsg, ~19 B/pt) | ~22–28 MB/s (26–32 B/pt) | ~30–37 MB/s |
| Decoded cloud, 30 min bag | ~7 GB | ~40–50 GB | ~55–65 GB |
| After `point_filter_num` | 4 → ~5 k/scan | 13 → ~6.6 k/scan | 17 → ~6.8 k/scan |

**Where the cost goes:**
1. Driver decoding.
2. ROS 1 serialisation and loopback copy of a 2–4 MB message, ten times a second.
3. FAST-LIO's preprocessing before its voxel filter.

After the 0.5 m voxel filter, the scan size depends on the room, not on the sensor, so the matching cost stays
close to the Mid-360's.

**Measures:**
- **Crop early in the driver.** rslidar has `min_distance`/`max_distance` and `start_angle`/`end_angle`. Use single
  return.
- **Choose `point_filter_num` so the post-filter count is close to the Mid-360's.**
  - Keep it **coprime with the channel count** (13 for 96 channels, 17 for 128).
  - A multiple of the channel count, such as 16 with 96 or 128 rings, keeps the same few rings every time and
    drops the rest: whole elevation bands vanish.
- **Record packets, not clouds** (6.5).
- **CPU layout** (Jetson guide 6.1, item 8): FAST-LIO {0,1}, control + MAVROS {2}, FUEL {3}, detector {4}; the
  LiDAR driver joins "rest" on {5}. Measure before moving anything.

**Bench gate B1** (section 11), with the whole stack running on the Jetson:
- FAST-LIO ≥ 9 Hz;
- driver < 1 core;
- no dropped frames, counted on the publisher side. `rostopic hz` under-reads on a Jetson (rslidar_sdk #258
  discussion).

If the alternates fail it, the next steps are:
- running driver and preprocessing in one process (nodelet);
- a lower sensor point rate, if its web page offers one (**VERIFY**).

---

## 10. Operator runbook: switching the LiDAR

**A. Physical swap.** Battery out, Jetson powered down.
1. Unplug the pigtail at the bulkhead and remove the sensor with its adapter.
2. Fit the other sensor's adapter on its mounting point (top mast or belly) and seat the dowels. Tighten the four
   screws to the marked torque.
3. Plug its pigtail in. The connector is keyed.
4. Look along the sensor: nothing in its window that was not there at calibration.

**B. Select from the GCS.**
1. Power up. The LiDAR card shows **Detected: JT128 (192.168.1.201), Active: mid360, MISMATCH, takeoff blocked**.
2. Choose `jt128` and press SWITCH LIDAR. Read the confirmation (stack restart, PX4 parameters written) and
   confirm.
3. Watch the events: GENERATED → PX4 PARAMS SET → STACK RESTARTED → HEALTH OK. On ROLLED BACK, read the reason and
   do not fly.

**C. Select on the drone** (SSH, same result):

```bash
nidar-lidar detect
nidar-lidar select jt128
nidar-lidar status
```

**D. After every switch, before flying:**
1. Health green on the GCS.
2. 30 s static on the pad: FAST-LIO drift < 2 cm.
3. Carry the drone 1 m forward: x grows in FAST-LIO and in `/mavros/local_position/pose`.
4. In QGroundControl, `EKF2_EV_POS_X/Y/Z` match the GCS card.
5. The first flight after a switch is a low hover with the safety pilot ready (Jetson guide 13.5 and 14).

**Rules:**
- Never switch in the air or armed. The manager refuses.
- Never fly a profile below `carried` status.
- Never edit a generated file by hand. Change the profile and regenerate.

---

## 11. Verification plan and gates

| Gate | What | Pass |
|---|---|---|
| **S0** Code | Unit tests: FAST-LIO type 5 (6.2); generator: upside-down mount gives the right `imu_to_body_R`, `EKF2_EV_POS_*`, FUEL window, and the refusals; manager: interlocks, mismatch, rollback | All pass; Mid-360 outputs byte-identical to today's |
| **S1** Simulation | `x500_airy96`, `x500_jt128` (6.9): replays, then a 10-run trial each; tilt t and slab fix chosen (section 3) | Each profile at least matches the Mid-360 trial-2 baseline, or the gap is understood and documented |
| **S2** Switch in sim | From the GCS: mid360 → jt128 → airy96 → mid360 | Every generated file and PX4 value identical after the round trip; each mismatch blocks START/TAKEOFF |
| **B1** Bench drivers | On the Jetson, full stack: rates, CPU, packet loss, clocks (section 9, C5) | Section 9 bench gate |
| **B2** Calibration | C1–C5 | `calib.status: bench` |
| **B3** Carried | C6 | `calib.status: carried` |
| **F1** Hover | Tethered or low hover, safety pilot (Jetson guide G4) | Hover noise < 2 cm; no drift on the pad |
| **F2** Mission | Jetson guide G4 sequence per profile | `calib.status: flown` |

**Switch acceptance tests** (in S2, repeated on the real drone at B1):
1. A round-trip switch restores every generated file and PX4 parameter exactly (empty diff).
2. Sensor ≠ profile blocks TAKEOFF with a reason that names both.
3. A switch request while armed, in the air or with a mission running is refused.
4. A power cycle keeps the selection.
5. A failed health gate rolls back within 90 s and reports both events.
6. The GCS and the `nidar-lidar` command give the same result for the same request.

---

## 12. Risks, open items and decisions

### 12.1 Risks

| Risk | Effect | Mitigation |
|---|---|---|
| Wrong lever arm or mount rotation after a switch | Position error PX4 fuses as truth | Single-profile regeneration (4), FC read-back (6.6), pre-flight check (6.8) |
| Gyro in deg/s passed through as rad/s (Hesai driver does no conversion) | FAST-LIO diverges at once | `imu_gyr_scale` from C1; S1 sim publisher uses the measured units |
| Points and IMU on different clocks | Divergence, or slow drift | PTP (7.5); C5 check; health gate |
| Upside-down sensor leaves the top of FUEL's slab unseen | Coverage plateaus; frontiers never clear | Tilt t or slab cap, chosen in S1 (section 3) |
| 4–6× point rate on the Orin Nano | FAST-LIO < 9 Hz; dropped frames | Section 9 measures; B1 gate |
| Airy frame drops / missing sector (user reports: #258 rates 5–9 Hz on a Jetson; #245 a ~30° gap in 1 of 10 frames) | Thin scans | B1 measurement with publisher-side counters; vendor firmware; the sector setting in the Airy web page if confirmed |
| JT128 IMU absent or unusable | Weaker FC-IMU path (6.3) | VERIFY early from the manual; S1 can simulate both paths |
| Bags 40–65 GB per 30 min | Disk full mid-flight | Record packets (6.5) |
| GCS pulling raw LiDAR over Wi-Fi (already true for the Mid-360) | Saturated link, lost telemetry | Health topic (6.7) |
| PX4 needs a reboot for `EKF2_EV_POS_*` | Switch left half-done | VERIFY on PX4 1.14; the manager waits for the reboot |

### 12.2 Open items (VERIFY list)

| # | Item | How |
|---|---|---|
| 1 | Airy: elevation window, 96-beam point rate, frame rate, Ethernet PHY and connector, supply voltage, default IP/ports, IMU port, IMU units and axes, PTP | Airy User Guide EN (RoboSense resources page), then the bench |
| 2 | JT128: IMU present?, its units; elevation window; Ethernet; power and voltage; PTP. Product page and Dec 2024 brochure disagree on range, FOV, size and weight | JT128 User Manual (Hesai downloads page), then the bench |
| 3 | Orin Nano eth0 hardware timestamping | `ethtool -T eth0` |
| 4 | PX4 1.14 applies `EKF2_EV_POS_*` without a reboot | Change it on the bench FC and watch `vehicle_visual_odometry` / EKF2 lever-arm output |
| 5 | Landing-gear height and the belly layout (TFmini, PMW3901, A8 mini, LiDAR) | Build team, with the measurement sheet (Jetson guide 12.2) |
| 6 | Which sensors the team actually has in hand, and their serials | Team |

### 12.3 Decisions for you

| # | Decision | Options | Recommendation |
|---|---|---|---|
| D1 | Mount for the alternates | Upside down under the belly / upright on the mast / on its side | **Belly, upside down.** Choose tilt t in S1 |
| D2 | Order of work | Simulation profiles first / hardware first | **Simulation first** (S0–S2). It proves the FAST-LIO path, the generator and the switch at no hardware risk, and gives a measured comparison with the Mid-360 before any flight |
| D3 | GCS frontend additions | LiDAR card on Hardware; vehicle selector on Simulation | Needed for switching from the GCS. **Your approval required** before any UI change |
| D4 | Who may trigger a switch | GCS directly (with interlocks and confirmation) / GCS requests and the drone confirms locally | **GCS directly.** The drone is disarmed and on the ground, and the interlocks, read-back and rollback guard the rest |

### 12.4 Work order once D1–D4 are decided

1. FAST-LIO type 5, `imu_gyr_scale`, crop box, and their unit tests (6.2, 6.3).
2. Profile file, generator changes, FUEL view parameters moved to a loaded yaml (5, 6.4).
3. Simulation vehicles and publishers (6.9), then S1 and S2.
4. Drivers into the workspace and the hardware image (6.1); launch and recording changes (6.5).
5. LiDAR manager and `nidar-lidar` (6.6); pre-flight checks (6.8).
6. GCS backend endpoints and bridge change (6.7). Frontend only after D3.
7. Mounts, harness, power (7), then B1–B3 and the flights.

---

## 13. Simulation profiles: what was built and how they flew

Work order steps 1–3 (12.4), done 23–24 Oct 2026 in simulation only. The Mid-360 path is unchanged: the generator
reports 0 changes for `x500_mid360` after switching to each alternate and back.

### 13.1 What was built

| Part | Where | What it does |
|---|---|---|
| FAST-LIO input type 5 `XYZIRT_ABS` | `FAST_LIO/src/preprocess.{h,cpp}`, `laserMapping.cpp` | Reads x y z intensity ring + absolute per-point time (26-byte points). The scan starts at its earliest point, not the header stamp |
| Gyro unit | `laserMapping.cpp` `mapping/imu_gyr_scale` | Scales the IMU gyro before use: 1 for rad/s, 0.0174533 for the JT128's deg/s |
| Spinning-LiDAR sim plugin | `nidar_livox_sim/src/spin_lidar_points_plugin.cpp` | Rings at their real elevations, cast in azimuth batches from the moving pose, so motion distortion is real. Publishes the driver's topic and layout |
| Sim IMU options | `nidar_livox_sim/src/mid360_imu_plugin.cpp` | `lidarToImuR` (IMU axes against the LiDAR's) and `gyroInDeg`. Defaults keep the Mid-360's output unchanged |
| Vehicles | `models/x500_airy96`, `models/x500_jt128`, airframes 1027, 1028 | x500 with the sensor upside down on the belly. Same belly sensors as `x500_mid360` |
| Profiles | `mission_config.yaml` `lidar_airy96`, `lidar_jt128` | Mount, tilt, IMU offset and axes, gyro unit, window, rings, blind, range |
| Generator | `apply_mission_config.py` | Upside-down extrinsics, `EKF2_EV_POS_*`, TFmini offset, FUEL view window, URDF, SDF, airframe. Refuses mounts that touch the ground, look into the props or use an unmodelled roll |
| FAST-LIO configs, URDFs | `nidar_slam/config/fast_lio/nidar_sim_{airy96,jt128}.yaml`, `config/x500_{airy96,jt128}.urdf` | Generated values |
| Launch | `nidar_mapping.launch`, `test_takeoff.sh`, `gcs_ros_bridge.py` | Picks the LiDAR config, topics and URDF from the vehicle |
| Scoring | `tools/lio_replay/score_lio.py` | Moves truth to FAST-LIO's body point using the flight's lever arm and true yaw. Needed now that the arm is 0.10 m, not 0.024 m |

**Chosen mounts** (section 3, consequence 1, fix **(b)**):

| Profile | Under the plate | Tilt t | Window seen in the body frame |
|---|---|---|---|
| Airy 96 | 0.14 m | 15° nose-up | down to −90°; forward up to +15°, backward up to −15° |
| JT128 | 0.12 m | 0° | down to −90.5°; up to +4.5° all round |

The slab top was not capped (fix (a)). Coverage in 13.4 shows the blind band did not limit it in this arena.

**Simulation simplifications:**
- **Ring density is halved.** `ring_stride 2` and 450 columns (0.8°) give about 216k (Airy) and 288k (JT128)
  rays/s, against about 0.86 M and 1.15 M on the real sensors. ODE ray casting cannot afford more in real time.
- **No crop box (6.2).** In simulation, `blind 0.3` removes the legs.
- **IMU axes and units are assumptions** (12.2, items 1–2): the Airy in g and rad/s with rotated axes, the JT128
  in g and deg/s.

### 13.2 Code checks (gate S0)

| Check | Result |
|---|---|
| `test_xyzirt_abs` (FAST-LIO type 5): field layout, scan start, per-point time, decimation, NaNs | 5/5 pass |
| `test_alt_lidar_geometry.py`: proper rotation, gravity reads up in the body, FUEL view matches the sensor over 20k directions, floor seen and sky not, extrinsic, mounts accepted, ground/props/roll refused | 10/10 pass |
| `apply_mission_config.py --check` for `x500_mid360` after mid360 → jt128 → airy96 → mid360 | 0 values would change |
| Smoke flight (JT128) | Points 9.9 Hz, IMU 250 Hz, FAST-LIO 9.9 Hz, real-time factor 1.0 |

The manager tests in S0 do not apply yet: the onboard manager (6.6) is not built.

### 13.3 How the trials were run

- **Setup:** the same world, mission, vibration and GPU setting as the Mid-360 trial 2 of 23 Oct, driven through
  the GCS backend API, one run after another.
- **Runs:** 15 valid runs per alternate (6.9 asked for 10).
  - JT128: 23 Oct, 18:16–20:05.
  - Airy: 23 Oct 20:07 to 24 Oct 07:49. One Airy attempt was cut short when the host shut down overnight; it is
    not counted.
- **Baseline:** Mid-360 trial 2, 23 Oct, 15 runs.
- **Scoring:** horizontal FAST-LIO error against Gazebo truth with `score_lio.py` (lever arm applied).
- **Definitions:**
  - **Jump:** the error grows more than 0.4 m within 5 s.
  - **Takeoff slip:** the difference between FAST-LIO's and truth's horizontal displacement, from 1 s before
    lift-off to 3 s after reaching +1.3 m.
- **Outcomes, from the mission tree's log and PX4:**
  - **Clean:** no safety landing and no termination.
  - **Safety landing:** the BT landed in place because FAST-LIO and optical flow disagreed.
  - **Terminated:** PX4 flight termination.

### 13.4 Results

| 15 runs each | Mid-360 (baseline) | JT128 | Airy 96 |
|---|---|---|---|
| Clean missions | **14** | 11 | 7 |
| BT safety landings | 1 | 3 | 6 |
| Terminations | **0** | 1 | 2 |
| Coverage, median (min) | 93% (87) | 92% (8) | 92% (46) |
| Survivors found | **73/90** | 60/90 | 58/90 |
| FAST-LIO error: median of run medians / median p90 / worst max | 0.10 / 0.22 / 2.15 m | 0.11 / 0.27 / 2.73 m | 0.09 / 0.24 / 34.8 m |
| Error jumps, all runs | 7 | 13 | 30 |
| Runs with a slip re-localisation spin | 1 | 3 | 8 |
| Takeoff slip, median / max (runs > 0.5 m) | 0.04 / 0.09 m (0) | **0.26 / 1.17 m (4)** | 0.04 / 0.07 m (0) |

**In clean runs the three sensors perform alike:**

| Clean runs only | Coverage median | Survivors found |
|---|---|---|
| Mid-360 | 93% | 80% |
| JT128 | 96% | 79% |
| Airy 96 | 95% | 74% |

The typical FAST-LIO error is also the same, 0.09–0.11 m. **The whole gap is in localisation reliability:** how
often FAST-LIO slips, and where.

![Where FAST-LIO error jumped](figures/alt_lidar_drift_map.png)

### 13.5 Findings

**1. The JT128 loses lateral motion during takeoff.**
- Slip above 0.5 m in 4 of 15 runs (runs 1, 2, 5 and 9). The Mid-360 and the Airy never exceed 0.09 m.
- Two of those runs ended the mission:
  - Run 9: BT safety landing at 20% coverage.
  - Run 5: safety landing in place beside the south wall, then wall contact and termination.
- Likely cause, not yet tested:
  - On the pad the upside-down JT128 is about 9 cm above the floor, and its highest ray is +4.5°.
  - With half the rings simulated (1.5° apart), only about four rings between −1° and +4.5° reach a wall before
    the floor. Everything else is floor.
  - The floor fixes height, roll and pitch, but not x, y or yaw.
  - The Airy's 15° tilt gives it forward rays up to +15°, and it shows no slip.

**2. The Airy slips on the east side of the arena.**
- 22 of its 30 jumps are at x ≥ 4: the corridor along the east wall (x 5.5–7.5) and the two rooms at its ends
  (around survivors 3 and 6). Another 5 are from one run (run 9) in the south-west.
- Five of the six Airy safety landings (runs 4, 7, 8, 11, 13) and the termination of run 10 followed jumps
  there. The sixth (run 9) followed its south-west jumps.
- The Mid-360 and the JT128 fly the same areas (coverage 92–99%) without slipping there.
- The cause is not established. Candidates:
  - the halved ring density (48 of 96 rings simulated);
  - nothing seen above +15° forward or above −15° behind, so little of the walls' height;
  - the extra decimation (`point_filter_num` 5 against the Mid-360's 4).

**3. Every termination was wall contact after a position error, not a control failure.**

| Run | Where it tipped (truth, world x, y) | What led there |
|---|---|---|
| JT128 run 5 | (1.75, −7.68), on the south wall beside the entrance | Takeoff slip, then landing in place |
| Airy run 10 | (6.83, −3.77), on the wall stub at y ≈ −3.7 on the east side | Repeated slips on the return leg |
| Airy run 12 | (−0.89, 5.49), against a wall stub | Two slips on the return leg, return timeout, landing 16 m from the pad |

**4. The safety layer worked as designed.**
- The alternates made 10 BT safety landings: JT128 runs 5, 9, 11, 13 and Airy runs 4, 7, 8, 9, 11, 13.
- 9 of them put the drone down intact. The exception, JT128 run 5, began its landing next to a wall.
- The two Airy terminations were not safety landings:
  - run 10 hit a wall in flight;
  - run 12 landed after a return timeout.

### 13.6 Gate status

| Gate | Status |
|---|---|
| **S0** Code | **Pass** for what exists (13.2). The manager tests wait for 6.6 |
| **S1** Simulation | **Not passed.** Neither alternate matches the Mid-360 baseline: 11 and 7 clean runs against 14. The gaps are located (JT128 at takeoff, Airy on the east side), but their causes are hypotheses until tested (13.7) |
| **S2** Switch in sim | **Not started.** The sim switch today is a config edit plus the generator, not the GCS. GCS switching needs D3 |

### 13.7 Proposed next steps (not started; your decision)

1. **JT128, tilt.**
   - Give it the Airy's treatment: 10–15° nose-up. The generator already supports `mount_pitch_deg` and checks
     the props.
   - First a 5-run takeoff check of the slip, then a 15-run trial.
2. **Airy, east-side slips.**
   - Record FAST-LIO inputs (`RECORD_LIO_INPUTS`) on a few runs and replay the east-side segments with:
     - full ring density (`ring_stride 1`, replay only, since it need not be real time);
     - `point_filter_num` 3;
     - tilts of 10° and 20°.
   - This separates a sim-density artefact from a real weakness of the mount, then a 15-run trial on the best
     setting.
3. **Both, before hardware.**
   - The crop box (6.2), generated from the measured belly layout (C4).
   - Until the real IMU axes and units are confirmed (12.2, items 1–2), treat these results as a check of the
     software path, not a prediction of how the hardware will fly.

---

## 14. Sources

**Vendor pages and documentation (read 23 Oct 2026):**
- RoboSense Airy product page (192/96 beams, 360°×90°, 30 m @10%, 1.72 M pts/s, Ø60×63 mm, < 240 g, < 8 W, IMU
  integrated): https://www.robosense.ai/en/rslidar/Airy
- RoboSense resources (Airy User Guide, brochure, 2D drawings, aviation connector and cable drawings):
  https://www.robosense.ai/en/resources-161
- Hesai JT128 product page (128 channels, 360°×189°, 40 m @10% / 60 m max, 1,152,000 pts/s, 0.4°×0.74°,
  Ø62.5×73 mm, 265 g, IPX7): https://www.hesaitech.com/product/JT128/
- Hesai JT128 brochure, Dec 2024 (360°×187°, 30 m @10% / 60 m, Ø60×68 mm, 250 g):
  https://robu.in/wp-content/uploads/2025/02/R208527-JT128_Brochure_20241231.pdf
- Hesai downloads (JT128 User Manual, angle correction file): https://www.hesaitech.com/downloads/

**Drivers:**
- `rslidar_sdk`: README, parameters, `config/config.yaml`, `CMakeLists.txt`, point types
  (`doc/howto/05_how_to_change_point_type.md`): https://github.com/RoboSense-LiDAR/rslidar_sdk
- `rslidar_sdk` user reports, not vendor statements:
  - Airy IMU units and axes: issues #197, #203;
  - Airy 96 sector gap: issue #245;
  - Airy frame rate on a Jetson: issue #258.
  https://github.com/RoboSense-LiDAR/rslidar_sdk/issues
- `HesaiLidar_ROS_2.0`: README, `config/config.yaml`, `src/manager/source_driver_ros1.hpp` (PointCloud2 fields,
  header = frame start, IMU publisher without unit conversion): https://github.com/HesaiTechnology/HesaiLidar_ROS_2.0
- `HesaiLidar_SDK_2.0` (JT128 decoded by `Udp1_4Parser`; parser features table):
  https://github.com/HesaiTechnology/HesaiLidar_SDK_2.0

**Repository facts used:**
- FAST-LIO:
  - `preprocess.h/.cpp` (input types 1–4; the Velodyne handler's relative `time`);
  - `laserMapping.cpp` (`standard_pcl_cbk` stamps the scan with `header.stamp`; `imu_cbk` applies
    `imu_to_body_R`);
  - `IMU_Processing.hpp` (acceleration rescaled by g / |mean|).
- Configuration:
  - `nidar_sim_mid360.yaml` and `mission_config.yaml` (`lidar_mid360` block);
  - `flight_envelope_guard.yaml` (`body_offset_in_base`);
  - `apply_mission_config.py` (`mid360_mount`, `EKF2_EV_POS_*`, FUEL view-model generation).
- FUEL:
  - `perception_utils.cpp` (tilted window active when `lidar_el_max > lidar_el_min`);
  - `algorithm.xml` (literal view-model parameters);
  - `nidar_fuel_upstream.launch` (exploration slab `box_min_z`/`box_max_z`).
- GCS:
  - `gcs_ros_bridge.py` (AnyMsg liveness on `/velodyne_points` and `/livox/lidar`; an `Image` subscription on
    `/camera/image_raw`);
  - `backend/app/main.py` (`/api/hardware/status` placeholder telemetry).
- Hardware branch: `origin/hardware_deployment_test` `nidar_hardware/launch/hw_drivers.launch` (Livox driver
  launch, re-stamp bridge).
