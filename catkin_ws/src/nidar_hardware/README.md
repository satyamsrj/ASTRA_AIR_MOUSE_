# nidar_hardware

The real drone's side of NIDAR: everything that replaces Gazebo and PX4 SITL when the stack runs on the
Jetson Orin Nano. The flight software itself (FAST-LIO, relay, guard, FUEL, mission tree, detector) is the
one the simulation runs, unchanged.

The full hardware guide (wiring, PX4, calibration, gates) is
`PLANNING_DOCS/jetson_orin_hardware_implementation_guide_2026-10-23.md`. This page covers the software
deployment only.

## What is in the package

| File | Role |
|---|---|
| `launch/hw_drivers.launch` | MAVROS on the FC UART, the Livox driver, the re-stamp node, rangefinder relay, camera, static TF |
| `launch/hw_mission.launch` | The simulation's mission layer (`mission_only.launch`) with the real camera's settings, plus the commander |
| `scripts/livox_restamp.py` | Mid-360 clock → ROS time for `/livox/lidar` and `/livox/imu`, header stamps only (guide 8.4) |
| `scripts/rangefinder_node.py` | PX4's `DISTANCE_SENSOR` (TFmini on the FC) → `/tfmini/range`, in-band readings only |
| `scripts/camera_publisher.py` | SIYI A8 mini RTSP → `/camera/image_raw`, `/camera/camera_info`, and a small JPEG stream for the GCS |
| `scripts/hw_static_tf.py` | `base_link → camera_link` and `tfmini_link` from `hardware.yaml` |
| `scripts/mission_commander.py` | The operator's TAKEOFF / ABORT / LAND (below) |
| `scripts/export_detector.sh` | `best.pt` → NCNN for the Jetson CPU |
| `systemd/` | Optional boot services: the stack (never arms) and `jetson_clocks` |
| `test/test_hw_nodes.py` | Unit tests for the nodes' logic and the hardware config generator |

Elsewhere:
- `nidar_bringup/scripts/hw_bringup.sh` and `hw_stop.sh` start and stop the stack;
- `nidar_config/config/hardware.yaml` holds the vehicle's links, ports and addresses;
- `nidar_config/scripts/apply_hardware_config.py` generates the PX4 parameter file, the SD-card `extras.txt`
  and the Livox config;
- `docker/Dockerfile.jetson` is the image;
- `scripts/jetson_onboard.sh` drives all of this on the Jetson.

## Deploying on the Jetson

**Once per Jetson.** JetPack 6, Docker, user groups, power mode and swap: guide 5.1 and 5.2. Then the
network: guide section 4.

**1. Get the code and build the image** (on the Jetson, 30–90 min):

```bash
git clone <repo> ~/NIDAR && cd ~/NIDAR && git checkout feat/jetson-deployment
scripts/jetson_onboard.sh check     # JetPack, Docker, UART, addresses, LiDAR and camera ping
scripts/jetson_onboard.sh image     # self-contained image nidar-onboard:<commit> and :latest
```

**2. Configure** (first time only). This seeds `~/nidar_onboard/config` from the image. That directory is
mounted into the container, so edits survive image updates.

```bash
scripts/jetson_onboard.sh init-config
nano ~/nidar_onboard/config/hardware.yaml      # addresses, ports, camera URL: every VERIFY
nano ~/nidar_onboard/config/mission_config.yaml # measured mounts (guide 12): lidar_mid360, rangefinder,
                                                # flow_sensor; the re-measured arena
```

**3. Start the container and the stack.**

```bash
scripts/jetson_onboard.sh start
scripts/jetson_onboard.sh bringup   # regenerates config, checks the FC's parameters, starts everything
```

The first `bringup` stops at the parameter check. This is expected: the FC does not have NIDAR's
parameters yet. To fix it:
1. Load `~/nidar_onboard/config/generated/nidar_hw.params` in QGroundControl (Parameters → Tools → Load
   from file).
2. Copy `generated/extras.txt` to the FC's SD card as `etc/extras.txt`.
3. Reboot the FC and run `bringup` again.

Repeat this whenever `bringup` reports that those files changed.

**4. Fly** (guide 13–14: gates, safety pilot, tether first).

```bash
scripts/jetson_onboard.sh status    # READY, or the first thing that is not
scripts/jetson_onboard.sh takeoff   # checks again, AUTO.TAKEOFF -> arm -> OFFBOARD; the mission flies
scripts/jetson_onboard.sh abort     # the mission tree lands where it is
scripts/jetson_onboard.sh land      # PX4 AUTO.LAND where it is
scripts/jetson_onboard.sh stop      # after landing; refuses while armed
```

**From the GCS** (the normal way): on the laptop, `catkin_ws/src/nidar_gcs/scripts/start_gcs.sh`, open
**HARDWARE → CONNECT DRONE** with the Jetson's Wi-Fi address (default `network.jetson_ip`). The page
shows every TAKEOFF check below (TELEMETRY → PRE-FLIGHT CHECKS) and has TAKEOFF, LAND NOW and EMERGENCY
ABORT, each pressed twice; they call the same `/nidar/cmd/*` services as the commands above. Details:
`nidar_gcs/README.md`, "Hardware". A telemetry radio on the FC's TELEM1 is the GCS's second link (CONNECT
DRONE → TELEMETRY RADIO): telemetry, phase, survivors and LAND without the Wi-Fi or the Jetson; TAKEOFF
and ABORT over it need `commander.mavlink_commands: true`.

A finished mission leaves the mission tree out of TAKEOFF. Restart the stack (`stop`, `bringup`) before the
next flight. The restart also re-arms the `EKF2_EV_CTRL` check below.

**Updating.** `git pull`, then `image`, then `stop`, `recreate` and `bringup`. Run `config-diff` to see
config keys the new image adds.

**Logs.** `~/nidar_onboard/logs/hw/<run>/` holds one log per process and two bags:
- `mission*.bag`: states, poses, map and survivors;
- `raw_sensors*.bag`: FAST-LIO's inputs, for `tools/lio_replay`.

## TAKEOFF checks (mission_commander.py)

TAKEOFF is refused, with the reason, unless all of these hold:
- MAVROS is connected and the drone is disarmed.
- The Mid-360 is streaming: at least 5 Hz scans and 100 Hz IMU.
- The TFmini is live. On the pad it must read above its 0.1 m minimum.
- The optical flow is reported in `status` but does not block. PX4 sends no flow while the sensor sits on
  the pad below its range, and the mission tree's flow cross-check abstains until flow arrives in the air.
- FAST-LIO is publishing.
- **`EKF2_EV_CTRL` = 11.** It is read back from PX4 once more at TAKEOFF.
- The vision relay is healthy, and PX4 has a local position.
- The guard is streaming setpoints.
- The mission tree is running and in TAKEOFF, and FUEL is up.
- The vehicle is on the pad origin, and the battery is at least `commander.min_battery_pct`.

**Why `EKF2_EV_CTRL`.**
- The safety landing's vision cut writes 10 into PX4.
- A real FC saves that value, so the next flight would take off with FAST-LIO's x/y switched off.
- `relay_odometry.py` restores 11 while the drone is on the ground and reports the value on
  `/localization/ev_ctrl`.
- SITL reloads its parameters every run, so the simulation never showed this.

## Detector

- The image runs `YOLO26S_DRONE_PERSON_V1/best_ncnn_model`: NCNN, fp16, 640 px, on the CPU at 3 Hz.
- It was checked against `best.pt`: the same boxes to 0.1 px. See the model's `README.txt`.
- Measure the detector's latency and FAST-LIO's rate at gate G1 (guide 13.2) before raising `detect_hz`.

## Rehearsing the onboard path in simulation

```bash
HW_COMMANDER=1 scripts/test_takeoff.sh false
```

This flies the normal SITL mission with three differences:
- PX4 starts with `EKF2_EV_CTRL` = 10, which the relay must restore.
- The commander arms through `/nidar/cmd/takeoff` instead of the script's own sequence.
- `livox_restamp.py` passes the simulated scans through.

`HW_COMMANDER=gcs` instead waits up to 15 min for TAKEOFF from the GCS Hardware page (CONNECT to
`127.0.0.1`): the whole operator path, GCS included.
