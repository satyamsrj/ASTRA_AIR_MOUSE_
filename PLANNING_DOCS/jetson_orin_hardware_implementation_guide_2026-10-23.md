# Moving NIDAR onto the real drone: Jetson Orin Nano implementation guide

**Date:** 23 Oct 2026.

**Branch it describes:** `refactor/package-cleanup`, the stack that flew the two 15-run trials of 23 Oct
(`trial_failures_and_fixes_2026-10-18.md` sections 10–11).

**Status (25 Oct):** the repository work of sections 5.3 and 6.1 is implemented on branch
`feat/jetson-deployment`; the deployment steps are in `catkin_ws/src/nidar_hardware/README.md`. The GCS
Hardware page links to the Jetson over the ROS link and sends TAKEOFF / LAND / ABORT to the onboard
commander, with its pre-flight checks shown one by one (`nidar_gcs/README.md`, "Hardware"; rehearsed in
SITL with `HW_COMMANDER=gcs`). A telemetry radio on TELEM1 is the GCS's second link (MAVLink straight to
PX4: telemetry, phase, survivors, LAND without the Wi-Fi or the Jetson); the Jetson is on TELEM3 (`hardware.yaml fcu.jetson_port`), USB-C
only on the bench (`hardware.yaml` header). Nothing has
run on a Jetson or real sensors yet: every hardware value marked **VERIFY** is still open, and the gates of
section 13 are still to be passed.

**Builds on:**
- `edge_device_migration_plan_2026-10-13.md` (board choice, compute budget, gates);
- the 4 Oct hardware work on branch `hardware_deployment_test` (`hardware/DEPLOYMENT.md`, the `nidar_hardware`
  package, `hardware.yaml`, `Dockerfile.jetson`).

That branch predates the mission tree, optical-flow fusion and the safety-landing changes of 18–23 Oct. Where
this guide and the branch disagree, this guide is current.

**Hardware (confirmed by the team, 23 Oct):**

| Item | Model | Connects to |
|---|---|---|
| Onboard computer | **NVIDIA Jetson Orin Nano 8 GB** (developer kit) | – |
| Flight controller | **Agam Robotics v6X-RT** (FMUv6X-RT, NXP i.MX RT1176), **PX4 1.16.2** (27 Oct; replaces the AeroMind 6X Mini of 23 Oct, so sections 3.1 and 7 still name the AeroMind: the port map is the Agam's: TELEM1 = `/dev/ttyS2`, TELEM2 = `/dev/ttyS5`, TELEM3 = `/dev/ttyS6`; as wired 5 Nov the Jetson is on TELEM3, TELEM2 is the radio, TELEM1 the MTF-01P, so read TELEM2 below as TELEM3 and the radio/Jetson port rows as `hardware.yaml` has them) | Jetson over UART |
| LiDAR | **Livox Mid-360**, used with its built-in IMU | Jetson over Ethernet |
| Rangefinder | **Benewake TFmini Plus**, downward | **FC** serial port (GPS2) |
| Optical flow | **Holybro PMW3901**, downward, UART | **FC** serial port (TELEM3) |
| Camera | **SIYI A8 mini**, Ethernet / RTSP | Jetson over Ethernet |

**How to read this guide.**
- Sections 1–4 are the plan and the wiring.
- Sections 5–11 are the setup, one device at a time, each ending in a pass/fail check.
- Section 12 is the measurement sheet every number comes from.
- Section 13 is the bring-up order.
- Values marked **VERIFY** come from vendor documents that were incomplete or from a sister board. Confirm them on
  the real hardware before relying on them.

---

## Contents

1. [What changes and what does not](#1-what-changes-and-what-does-not)
2. [System layout](#2-system-layout)
3. [Wiring and power](#3-wiring-and-power)
4. [Network plan](#4-network-plan)
5. [Jetson Orin Nano setup](#5-jetson-orin-nano-setup)
6. [Repository work before the first power-up](#6-repository-work-before-the-first-power-up)
7. [Flight controller (AeroMind 6X Mini, PX4)](#7-flight-controller-aeromind-6x-mini-px4)
8. [LiDAR (Livox Mid-360): setup and calibration](#8-lidar-livox-mid-360-setup-and-calibration)
9. [Rangefinder (TFmini Plus): setup and calibration](#9-rangefinder-tfmini-plus-setup-and-calibration)
10. [Optical flow (Holybro PMW3901): setup and calibration](#10-optical-flow-holybro-pmw3901-setup-and-calibration)
11. [Camera (SIYI A8 mini): setup and calibration](#11-camera-siyi-a8-mini-setup-and-calibration)
12. [Frames and the measurement sheet](#12-frames-and-the-measurement-sheet)
13. [Bring-up sequence and gates](#13-bring-up-sequence-and-gates)
14. [Safety rules for every powered test](#14-safety-rules-for-every-powered-test)
15. [Tuning on the real vehicle](#15-tuning-on-the-real-vehicle)
16. [Troubleshooting](#16-troubleshooting)
17. [Open items](#17-open-items)
18. [Sources](#18-sources)

---

## 1. What changes and what does not

The flight software is the one validated in simulation. It does not get rewritten for hardware; only its
inputs change.

| Unchanged (runs on the Jetson as in SITL) | Changes for hardware |
|---|---|
| FAST-LIO2 with flow aid and back-face rejection (`nidar_slam`) | Sensor drivers instead of Gazebo plugins: `livox_ros_driver2`, MAVROS over a real UART, an RTSP camera reader |
| `relay_odometry.py`: vision to PX4, vision cut, TFmini landing height | `use_sim_time` **false**: real clocks, so time stamping matters (8.4) |
| FUEL exploration with the escape zone and stuck handling | A real PX4 parameter file. The SITL airframe values are **not** copied (7.4) |
| Mission tree `nidar_mission_bt`: slip check, safety landing, brake, back-off | Arming moves to the operator. TAKEOFF from the GCS starts the sequence `test_takeoff.sh` runs in SITL (6.2) |
| Flight envelope guard, 2D map, survivor detector, tracker | Every mount offset is measured on the real frame (section 12) |
| `mission_config.yaml` (arena, mission, speeds) | The arena section is re-measured on the real arena |

**What the hardware has to reproduce exactly.** The simulation already uses the real data paths, so the hardware
has to match these topics:

| Topic | In SITL from | On the drone from |
|---|---|---|
| `/livox/lidar`, `/livox/imu` (`livox_ros_driver2/CustomMsg`, IMU in g) | `nidar_livox_sim` plugins | `livox_ros_driver2`, re-stamped to ROS time (8.4) |
| `/mavros/*` (state, local position, IMU) | PX4 SITL over UDP | AeroMind 6X Mini over TELEM2 UART |
| `/mavros/px4flow/raw/optical_flow_rad` → `/flow/velocity` | PX4's flow simulation → MAVLink `OPTICAL_FLOW_RAD` | PMW3901 → PX4 → the same MAVLink message (identical path) |
| `/tfmini/range` | Gazebo ray sensor | TFmini Plus → PX4 → MAVLink `DISTANCE_SENSOR` → MAVROS → relay node (9.4) |
| `/camera/image_raw`, `/camera/camera_info` | Gazebo camera | A8 mini RTSP → camera publisher node (11.4) |

---

## 2. System layout

```
 ┌────────────────────────────────── DRONE ───────────────────────────────────┐
 │                                                                            │
 │  Livox Mid-360 ──┐                                                         │
 │  (192.168.1.1XX) │   onboard Ethernet switch (GbE, 5-port)                 │
 │  SIYI A8 mini ───┼──────────────┐                                          │
 │  (192.168.144.25)│              │ eth0                                     │
 │                  │      ┌───────┴──────────────────────────────┐           │
 │                  │      │ JETSON ORIN NANO 8 GB (JetPack 6)    │           │
 │                  │      │  Docker "nidar-onboard" (ROS Noetic) │   Wi-Fi   │
 │                  │      │  MAVROS, livox driver2 + re-stamp,   │◄─────────►│◄─► GCS laptop
 │                  │      │  FAST-LIO2, relay, guard, FUEL,      │           │    (map, video,
 │                  │      │  mission tree, detector, 2D map,     │           │     TAKEOFF/RTL)
 │                  │      │  camera + rangefinder bridges        │           │
 │                  │      └──────┬───────────────────────────────┘           │
 │                  │             │ UART 921600 (40-pin header, /dev/ttyTHS1) │
 │                  │      ┌──────┴──────────────────────┐                    │
 │  TFmini Plus ────┼─GPS2─┤  AeroMind 6X Mini (PX4)     ├─TELEM1─ radio ─────┼──► GCS (MAVLink)
 │  PMW3901 flow ───┴─TEL3─┤  EKF2: vision + flow + range├─RC IN── receiver ◄─┼─── safety pilot (RC)
 │                         └──────┬──────────────────────┘                    │
 │                                └─ PWM/DShot ─► 4 ESCs ─► motors            │
 └────────────────────────────────────────────────────────────────────────────┘
```

**Rules that follow from this layout:**
- **PX4 owns the vehicle.** The Jetson streams setpoints in OFFBOARD and FAST-LIO poses as external vision. If
  the Jetson dies, PX4's offboard-loss failsafe lands the drone (7.4).
- **The flow sensor and the TFmini go to the FC, not the Jetson.**
  - PX4 fuses them itself. This is what keeps the safety landing working after FAST-LIO has been cut out.
  - The Jetson receives them over MAVLink, exactly as in SITL.
- **The RC transmitter is the safety pilot.** It can take over in Position mode, land, or kill. The Jetson
  never arms on its own; the operator starts every flight.
- **The GCS laptop stays off the vehicle.** It is described in `hardware/DEPLOYMENT.md` §8 on
  `hardware_deployment_test`, and is unchanged by this guide.

---

## 3. Wiring and power

### 3.1 FC port plan (AeroMind 6X Mini)

The AeroMind 6X is an FMUv6X-standard board (STM32H753): 3 TELEM ports plus one UART, GPS1 (USART1, with the
safety switch), GPS2 (UART8), 2 CAN, 1 SPI, Ethernet, 16 PWM outputs. Its published page does not name which
UART each TELEM port uses. The table assumes the Pixhawk 6X mapping of the same FMUv6X family.

**VERIFY on the real board:** run `mavlink status` and `ls /dev/ttyS*` in the QGroundControl MAVLink console with
devices plugged in, and check the silk-screen labels of the "Mini" baseboard.

| FC port | Pixhawk 6X device (VERIFY) | Connected device | PX4 parameter(s) |
|---|---|---|---|
| **TELEM1** | UART7, `/dev/ttyS6` | Telemetry radio (SiK or the T12 air unit) to the GCS | `MAV_0_CONFIG 101`, `SER_TEL1_BAUD` = radio baud |
| **TELEM2** | UART5, `/dev/ttyS4` | **Jetson** 40-pin UART (as wired: TELEM3, `/dev/ttyS6`) | `MAV_1_CONFIG 103`, `MAV_1_MODE 2` (Onboard), `SER_TEL3_BAUD 921600` (generated from `hardware.yaml`) |
| **TELEM3** | USART2, `/dev/ttyS1` | **Holybro PMW3901** (UART) | `SENS_TFLOW_CFG 103` |
| **GPS2** | UART8, `/dev/ttyS7` | **TFmini Plus** | `SENS_TFMINI_CFG 202` |
| GPS1 | USART1 | Safety switch only (no GPS indoors) | – |
| RC IN | PX4IO | RC receiver (SBUS/PPM/DSM) | `RC_*` from calibration |
| POWER1 (and POWER2) | – | Power module from the main battery (board input 4.5–5.4 V) | `BAT1_*` |
| M1–M4 | – | ESCs | Actuators tab (7.2) |
| CAN, I²C, SPI, Ethernet | – | Unused | – |

**Pixhawk connector standard for TELEM ports** (JST-GH 6-pin, 3.3 V logic):
1 = +5 V, 2 = TX (out of the FC), 3 = RX (into the FC), 4 = CTS, 5 = RTS, 6 = GND.

Wire only the pins each device needs. **Always cross TX → RX.**

### 3.2 Device connections

| Link | From | To | Notes |
|---|---|---|---|
| **FC ↔ Jetson** | FC TELEM3 pin 2 (TX), pin 3 (RX), pin 6 (GND) | Jetson 40-pin header: pin 10 (UART RX), pin 8 (UART TX), pin 6 (GND) | 3.3 V on both sides. **Do not connect +5 V (pin 1).** Twisted, short (< 30 cm), away from ESC wires. Device on the Jetson: `/dev/ttyTHS1` on JetPack 6 (check `ls -l /dev/ttyTHS*`). Bench alternative: FC USB-C to Jetson USB = `/dev/ttyACM0`. |
| **TFmini Plus → FC** | TFmini 5 V, GND, TX, RX | GPS2 port: 5 V, GND, RX ← TFmini TX, TX → TFmini RX | TFmini Plus runs on 5 V with 3.3 V TTL signals. Check the wire colours against the Benewake datasheet; they are not the Pixhawk order. |
| **PMW3901 → FC** | Holybro board's 4-pin cable (TX, V, GND) | TELEM3 | Supply 3–5 V. Sensor TX → FC RX (pin 3). |
| **Mid-360 → switch** | Mid-360 M12 cable, split into power + RJ45 | Ethernet switch | Power **9–27 V DC** (~6.5 W) from the battery through a regulator, never from the Jetson. |
| **A8 mini → switch** | A8 mini Ethernet lead | Ethernet switch | Power from a regulated BEC at the voltage in the SIYI manual (**VERIFY**). Not from the Jetson. |
| **Switch → Jetson** | Switch uplink | Jetson RJ45 (eth0) | The Orin Nano dev kit has **one** GbE port, and two Ethernet devices need it, hence the switch. Alternative: a USB 3 GbE adapter for the camera. |
| **Radio → FC** | Air radio | TELEM1 | Baud = radio setting. |
| **RC receiver → FC** | SBUS out | RC IN | Bind before flight. |

### 3.3 Power tree

| Rail | Feeds | Sizing |
|---|---|---|
| Battery (main) | ESCs, power module, BECs | Pack capacity for ≥ 1.5 × the mission time (Mission Brief: 30 min limit) |
| Power module 5.3 V | AeroMind FC (POWER1) | Board input 4.5–5.4 V |
| BEC A, 12 V (or 19 V) | **Jetson** DC jack | Input range per NVIDIA's carrier-board spec. MAXN SUPER draws up to ~25 W; size for 35 W with USB loads |
| BEC B, 12 V | Mid-360 (9–27 V) + A8 mini (**VERIFY** voltage) + switch | ~6.5 W + camera + ~3 W |
| FC TELEM/GPS 5 V | TFmini Plus, PMW3901 | Small loads; the FC limits combined port current (≈1.5 A on the 6X family) |

**Grounding:** common ground between the FC and the Jetson UART is required, via TELEM3 pin 6. Keep BEC
grounds star-connected at the power distribution board.

---

## 4. Network plan

Three IP networks meet on the Jetson. Keep them on **different subnets**.

| Network | Members | Jetson address | Notes |
|---|---|---|---|
| LiDAR | Mid-360 at `192.168.1.1XX` (XX = last two digits of its serial number) | `192.168.1.50/24` on eth0 | Must match `host_net_info` in the Livox driver config (8.3) |
| Camera | A8 mini at `192.168.144.25` (factory default) | `192.168.144.20/24` on eth0 (second address) | Both subnets ride the same cable through the switch |
| GCS (Wi-Fi) | GCS laptop | A **different** subnet, e.g. `10.42.0.50/24` | If the GCS radio network is itself `192.168.144.0/24` (SIYI/T12 ecosystems often are), change the camera's IP in SIYI Assistant (e.g. to `192.168.2.25`) so no subnet appears on two interfaces |

```bash
# Jetson host (not the container). eth0 carries the LiDAR and the camera subnets:
sudo nmcli con add type ethernet ifname eth0 con-name onboard-eth \
     ipv4.method manual ipv4.addresses "192.168.1.50/24,192.168.144.20/24" ipv6.method ignore
sudo nmcli con up onboard-eth
ping -c3 192.168.1.1XX        # Mid-360
ping -c3 192.168.144.25       # A8 mini
```

**ROS across machines.** The ROS master runs **on the Jetson**:
- Jetson: `ROS_MASTER_URI=http://<jetson_wifi_ip>:11311` and `ROS_IP=<jetson_wifi_ip>`.
- GCS laptop: the same master URI, with its own `ROS_IP`.
- No firewall between them; ROS 1 uses random TCP ports.

**Clocks:**
- Run `chrony` on the Jetson and the laptop so logs line up.
- LiDAR time is handled separately (8.4).
- MAVROS aligns FC time with its timesync, which is on by default.

---

## 5. Jetson Orin Nano setup

### 5.1 OS: JetPack 6, ROS Noetic in Docker

| Decision | Choice | Why |
|---|---|---|
| JetPack | **6.x** (L4T R36, Ubuntu 22.04). 6.1+ for the "Super" power mode | Current, supported; Super mode adds ~70% AI throughput |
| ROS | **ROS Noetic in an Ubuntu 20.04 arm64 container** (`ros:noetic-ros-base-focal`) | Noetic only ships for 20.04; the stack is ROS 1 and porting to ROS 2 is out of scope before the competition |
| Detector backend | **TensorRT on the GPU, on the host** (`perception.device: trt`): the forward pass in `trt_detector_server.py` with JetPack 6's TensorRT, the rest of `survivor_detector.py` in the Noetic container, frames over a Unix socket (11.7) | G1 (27 Oct): NCNN on the CPU held 2.6 Hz at most; TensorRT 10 Hz at 40 ms. NCNN stays as `device: cpu` |

```bash
# Host, once:
cat /etc/nv_tegra_release                 # R36.x = JetPack 6
sudo apt update && sudo apt install -y docker.io nvidia-container-toolkit chrony linuxptp v4l-utils
sudo usermod -aG docker,dialout,video $USER          # log out / in
sudo nvpmodel -q                          # list modes; pick MAXN SUPER (or the highest offered):
sudo nvpmodel -m <id-from-/etc/nvpmodel.conf>
sudo jetson_clocks --fan                  # clocks at max, fan on (make it a boot service, 5.3)
sudo systemctl set-default multi-user.target          # no desktop on the drone: frees ~1 GB RAM
```

### 5.2 Storage, memory, UART

| Item | Action |
|---|---|
| Storage | Boot from an **NVMe SSD**, not the SD card. Raw LiDAR bags are 4.2 MB/s; logs and bags go to NVMe. |
| Swap | Add an 8 GB swap file on NVMe as a safety net: `sudo fallocate -l 8G /swapfile && sudo chmod 600 /swapfile && sudo mkswap /swapfile && sudo swapon /swapfile`, plus an fstab entry. The stack measured 3.5 GB resident on the laptop, with FUEL's map at 1.5 GB (6.1 item 7 shrinks it). |
| UART | Pins 8/10 are `/dev/ttyTHS1` on JetPack 6. Make sure no serial console uses it: `sudo systemctl status nvgetty` (disable it if it names this port), `sudo lsof /dev/ttyTHS1` should be empty. Loopback test: jumper pins 8 to 10, then `python3 -m serial.tools.miniterm /dev/ttyTHS1 921600` echoes what you type. |
| udev | Stable names for USB serial devices, if any are used: `/dev/serial/by-id/...`. |

### 5.3 Onboard container and boot service

The image (`docker/Dockerfile.jetson`) is **self-contained**: the workspace is compiled into it, on the
Jetson, from a repo checkout.
- Livox-SDK v1 is dropped: FAST-LIO reads `livox_ros_driver2/CustomMsg` directly.
- Livox-SDK2 (pinned) is kept; `livox_ros_driver2` is vendored in the workspace.
- The configuration is **not** baked in. `~/nidar_onboard/config` on the host is mounted over
  `nidar_config/config`, so measured mounts and addresses survive image updates.

```bash
git clone <repo> ~/NIDAR && cd ~/NIDAR && git checkout feat/jetson-deployment
scripts/jetson_onboard.sh check         # JetPack, docker, /dev/ttyTHS1, IPs, LiDAR and camera ping
scripts/jetson_onboard.sh image         # build nidar-onboard (30-90 min on the Orin)
scripts/jetson_onboard.sh init-config   # seed ~/nidar_onboard/config from the image, then edit it
scripts/jetson_onboard.sh start         # --net=host --ipc=host --privileged, /dev, config and logs mounted
scripts/jetson_onboard.sh bringup       # the stack; never arms (6.2)
```

**Build:** `docker/jetson/build_workspace.sh` skips everything that only exists for the simulator or the
laptop (`nidar_sim nidar_livox_sim velodyne_* nidar_gcs`) and runs 2 packages × 3 compilers at a time:
FUEL and FAST-LIO can exhaust the 8 GB at -j6. Checked on x86 on 25 Oct with the image's exact context and
recipe: all 25 packages build.

**Boot:**
- A systemd unit (`nidar_hardware/systemd/nidar-onboard.service` on the 4 Oct branch) starts the container and
  the drivers.
- It **never** starts the mission: the GCS TAKEOFF does that (6.2).
- A second unit runs `jetson_clocks --fan` at boot.

### 5.4 Thermal check

Run the full stack on the bench for 30 minutes inside the closed frame. Watch `tegrastats`:
- No `throttle` flags.
- CPU temperature stays below ~85 °C.
- If either fails, add airflow before any flight.

---

## 6. Repository work before the first power-up

### 6.1 Changes, in order

| # | Change | Where | Why |
|---|---|---|---|
| 1 | **Bring the `nidar_hardware` package onto the current branch** from `hardware_deployment_test`, with `hw_drivers.launch`, `hw_mission.launch`, `rangefinder_node.py`, `camera_publisher.py`, `hw_static_tf.py`, `mission_commander.py`, the systemd unit and tests. | new `catkin_ws/src/nidar_hardware/` | The hardware layer exists but sits on a branch from before the mission tree. |
| 2 | **Replace `livox_bridge.py`'s message conversion with a re-stamp-only node.** FAST-LIO reads `livox_ros_driver2/CustomMsg` now, so only the LiDAR-clock → ROS-time mapping is still needed (8.4). | `nidar_hardware/scripts/` | Flow fusion and EV delay need ROS-time stamps. |
| 3 | **Restore `EKF2_EV_CTRL = 11` at start-up, and refuse TAKEOFF unless it reads 11.** The vision cut writes 10 into PX4, and a real FC **saves** it. The next flight would then take off with FAST-LIO x/y switched off. | `relay_odometry.py` (on start, while disarmed), `mission_commander.py` pre-flight check | **Safety-critical.** SITL reloads parameters every run, so the simulation never showed this. |
| 4 | **Update `hardware.yaml`** for this hardware: AeroMind port plan (3.1), Mid-360 **pitched 20° with its own IMU** (the 4 Oct "must be upright" rule is lifted; FAST-LIO's `imu_to_body_R` handles the tilt), flow sensor block (TELEM3, mount), SIYI RTSP source, network plan (section 4). | `nidar_config/config/hardware.yaml` | One file per vehicle. |
| 5 | **Generator:** `apply_hardware_config.py` must produce the FAST-LIO hardware yaml from `nidar_sim_mid360.yaml` (extrinsics, `imu_to_body_R`, flow block, back-face rejection, `tfmini_mount_offset`, `camera_init_world_z`) and the full PX4 parameter file in 7.4, including `SENS_TFLOW_CFG`, `SENS_FLOW_ROT`, `EKF2_OF_*` and `EKF2_EV_POS_*` from the tilted mount (12.3). | `nidar_config/scripts/` | Hand-copied numbers drift; the generator refuses inconsistent ones. |
| 6 | **Hardware launch:** `use_sim_time` false; MAVROS `fcu_url:=/dev/ttyTHS1:921600`; mission tree in active mode; relay, guard, FUEL, detector, map; raw-sensor bag recording on by default (`/livox/lidar /livox/imu /flow/velocity /tfmini/range /mavros/imu/data /camera/image_raw/compressed`) for offline replay with `tools/lio_replay`. | `nidar_bringup/launch/` (`hw_bringup.sh`) | Every early flight should be replayable offline. |
| 7 | **Size FUEL's voxel map to the arena:** today 50 × 50 × 10 m at 0.1 m (25 M voxels, ~1.5 GB). The map is centred on the pad (camera_init) and the exploration box reaches x = 16.3 m from it, so it needs **36 × 16 × 4 m** (2.3 M voxels, ~140 MB). The earlier "24 × 24 m" would cut the arena off. | `nidar_bringup/launch/nidar_fuel_upstream.launch` (args), `hardware.yaml` `fuel_map` | 8 GB is shared with the GPU. |
| 8 | **CPU layout for 6 cores:** FAST-LIO {0,1}, control and MAVROS {2}, FUEL {3}, detector {4}, rest {5}. Replace the laptop's 12-core pinning. | `nidar_bringup/scripts/cpu_repin_loop.sh` | FAST-LIO must keep ≥ 9 Hz. |
| 9 | **Detector model export:** YOLO26S_DRONE_PERSON_V1 to NCNN (`export_detector.sh`), or a TensorRT `.engine` if the GPU path is taken. | `nidar_perception/models/` | Only V3 has an NCNN export today. |
| 10 | **Faster `DISTANCE_SENSOR` on TELEM2:** the Onboard MAVLink mode sends it at 10 Hz. FAST-LIO pins z to it, and the safety landing medians it over 0.3 s; raise it to 50 Hz from the SD card (7.5). | FC SD card `etc/extras.txt` | 10 Hz gives only 3 samples per median window. |

**Where each item landed (25 Oct, branch `feat/jetson-deployment`):**

| # | Implementation | Checked |
|---|---|---|
| 1 | `catkin_ws/src/nidar_hardware/`: drivers and mission launches, rangefinder relay, camera publisher, camera static TF, commander, systemd units, tests | Unit tests (21); launch files resolve in the built image workspace |
| 2 | `livox_restamp.py`: header stamps only (FAST-LIO reads no other time field) | Unit tests; passes the simulated scans through in SITL |
| 3 | `relay_odometry.py` restores 11 while disarmed and reports `/localization/ev_ctrl`; the commander reads it from PX4 again at TAKEOFF | **SITL rehearsal, 25 Oct (`HW_COMMANDER=1 test_takeoff.sh`), 2 runs.** In both, PX4 started with 10, the relay restored 11 before takeoff, and the commander armed. Run 1 slid in the wall-stub room, met the wall on the return leg and was terminated: the known failure, not the onboard path. Run 2 was clean: 95% coverage, FAST-LIO max error 0.59 m, landed on the pad |
| 4 | `nidar_config/config/hardware.yaml`. The LiDAR, TFmini and flow mounts stay in `mission_config.yaml`, which the simulation shares; the Mid-360 gains optional `mount_x`/`mount_y` | The Mid-360 simulation outputs are unchanged (0 values change) |
| 5 | `apply_hardware_config.py` writes `generated/nidar_hw.params`, `extras.txt` and `MID360_config.json`. `--verify-fc` reads every parameter back from the FC, and `hw_bringup.sh` stops on a mismatch | Lever arms and estimator values equal the validated SITL airframe's (unit test) |
| 6 | `nidar_bringup/scripts/hw_bringup.sh`, `hw_stop.sh`. The FAST-LIO config is the simulation's `nidar_sim_mid360.yaml`, regenerated from the mounted `mission_config.yaml`. Bags: `mission` and `raw_sensors` | Syntax only; first real run at gate G1 |
| 7 | `fuel_map: 36 × 16 × 4` passed as launch args (the simulation keeps 50 × 50 × 10) | The parameters resolve |
| 8 | `cpu_repin_loop.sh` `CPU_LAYOUT=jetson6`: FAST-LIO {0,1}; MAVROS, guard, relay, flow, mission tree, commander, LiDAR driver and re-stamp {2}; FUEL {3}; detector, camera, map and bags {4,5} | Measure at G1 |
| 9 | `YOLO26S_DRONE_PERSON_V1/best_ncnn_model`: fp16, 640 px; `export_detector.sh` | Same boxes as `best.pt` to 0.1 px, also on the ncnn release the image installs |
| 10 | `generated/extras.txt` from `fcu.telem2_device` (**VERIFY** `/dev/ttyS4`) | – |

### 6.2 Who arms the drone

In SITL, `test_takeoff.sh` runs AUTO.TAKEOFF → arm → OFFBOARD, and the mission tree takes over once armed
(`ArmAndClimb`). On the drone, `mission_commander.py` does the same when the operator presses **TAKEOFF** on the
GCS, after its pre-flight checks. Each check names what failed:
- FC connected and disarmed;
- FAST-LIO publishing;
- LiDAR and range data live. Flow is reported but does not block: PX4 sends no flow while the sensor sits on
  the pad below its range (seen in SITL on 25 Oct), and the mission tree's flow check abstains until it
  arrives;
- `EKF2_EV_CTRL` = 11 (item 3);
- PX4 local position valid;
- guard streaming setpoints;
- mission tree in TAKEOFF;
- FUEL up;
- vehicle on the pad;
- battery above threshold.

---

## 7. Flight controller (AeroMind 6X Mini, PX4)

### 7.1 Firmware

1. Flash **PX4 v1.16.2**, the version the simulation runs by default (`simulation/PX4-Autopilot-v1.16.2`), from QGroundControl
   over USB. **VERIFY** with Arkin Labs which build target the AeroMind 6X Mini uses. For an FMUv6X clone it is
   normally `px4_fmu-v6x_default`; if Arkin supplies its own `.px4`, use that.
2. After flashing, MAVLink console: `ver all`. It shows the board name and the firmware version; record both.
3. The UART flow driver must be in the build. After 7.4, check `listener sensor_optical_flow` in the console.
   It must print data from the PMW3901. If the driver is missing, PX4 must be built with
   `CONFIG_COMMON_OPTICAL_FLOW`.

### 7.2 QGroundControl setup (FC on USB, props off)

1. **Airframe:** Generic Quadcopter (or the closest X geometry). Then **Actuators**: motor positions and spin
   directions of the real frame, ESC protocol (DShot or PWM), and the motor test, one motor at a time, **props off**.
2. **Sensors:** accelerometer (6 orientations), gyroscope, **level horizon** with the drone on a level surface.
   Skip the compass: there is no magnetometer fusion indoors (`EKF2_MAG_TYPE 5`, `SYS_HAS_MAG 0`).
3. **Radio:** calibrate the RC, then assign switches:
   - **Flight mode:** Position / Land / (Offboard is entered by software);
   - **Kill switch** on a dedicated two-position switch.
4. **Power:** battery cells, charged/empty voltage, and the power module voltage divider and current scale.
   Calibrate with a multimeter and a known load.
5. **Safety switch:** fit it to GPS1, or keep `CBRK_IO_SAFETY` at its default and use the switch. Do not copy
   SITL's breaker values.

### 7.3 Where the SITL airframe differs from the real FC

The SITL airframe `1026_gazebo-classic_x500_mid360` is the reference for the estimator choices. Its file
explains each one. It also contains **simulation-only** settings that must **never** reach the real FC:

| SITL setting | Real FC |
|---|---|
| `COM_LOW_BAT_ACT 0`, `BAT_LOW/CRIT/EMERGEN_THR 0`, `BAT_V_EMPTY 1.0`, `SIM_BAT_DRAIN` | Real battery thresholds and a landing action (7.4) |
| `NAV_RCL_ACT 0`, `COM_RC_IN_MODE 1` | RC is the safety pilot: `COM_RC_IN_MODE 0`, RC loss → Land |
| `CBRK_IO_SAFETY 22027`, `CBRK_SUPPLY_CHK 894281` | Defaults (checks active) |
| `EKF2_EV_DELAY 0` (the relay re-stamps poses with `now()`) | Measured latency, start at 60 ms (15.1) |
| `MPC_THR_HOVER 0.55`, `CA_ROTOR*` | From the real frame (7.2, 15.2) |
| `MPC_Z_VEL_MAX_UP 1.8` | 1.0 for first flights |

### 7.4 The NIDAR parameter file

Generate it (6.1 item 5) and load it with **QGC → Parameters → Tools → Load from file**, then reboot the FC.
Re-load after every regeneration. Values below are the targets.
- **(m)** = from the measurement sheet (12.2).
- **(t)** = tuned later (section 15).

**Links:**

| Parameter | Value | Meaning |
|---|---|---|
| `MAV_0_CONFIG` | 101 | TELEM1 = radio to the GCS |
| `MAV_0_MODE` | 0 | Normal telemetry |
| `SER_TEL1_BAUD` | 57600 | = radio data-link baud |
| `MAV_0_FORWARD` | 1 | Relay GCS ↔ Jetson (TAKEOFF/RTL over the radio) |
| `MAV_1_CONFIG` | 103 | TELEM3 = Jetson (MAVROS); the generator writes this from `fcu.jetson_port` |
| `MAV_1_MODE` | 2 | **Onboard**. Streams `OPTICAL_FLOW_RAD` 10 Hz, `DISTANCE_SENSOR` 10 Hz, `ATTITUDE_QUATERNION` 50 Hz, `HIGHRES_IMU` 50 Hz, `LOCAL_POSITION_NED` 30 Hz (PX4 v1.14 `mavlink_main.cpp`) |
| `SER_TEL3_BAUD` | 921600 | = MAVROS `fcu_url` baud. Drop to 460800 if the link shows errors |
| `MAV_1_FORWARD` | 1 | Relay Jetson ↔ GCS (mission STATUSTEXT, ACKs) |
| `UXRCE_DDS_CFG` | 0 | No ROS 2 DDS client on the Jetson port; it must stay MAVLink |

**Sensors:**

| Parameter | Value | Meaning |
|---|---|---|
| `SENS_TFMINI_CFG` | 202 | TFmini on GPS2 (PX4's `tfmini` driver; output faces down) |
| `SENS_TFLOW_CFG` | 103 | PMW3901 (UART) on TELEM3 |
| `SENS_EN_PMW3901` | 0 | That parameter is for the **SPI** PMW3901 boards only |
| `SENS_FLOW_ROT` | 0 (m) | Flow board rotation; 0 = board front = vehicle front, increasing clockwise (10.2) |
| `SYS_HAS_MAG` | 0 | No compass checks |

**Estimator** (as in the validated SITL airframe):

| Parameter | Value | Meaning |
|---|---|---|
| `EKF2_EV_CTRL` | **11** | Vision supplies horizontal position, vertical position and yaw. The safety landing switches it to 10 in flight; 6.1 item 3 restores it |
| `EKF2_HGT_REF` | 3 | Height reference = vision. FAST-LIO's z is the obstacle-gated TFmini, so PX4's height is still the TFmini |
| `EKF2_RNG_CTRL` | 0 | PX4 does not fuse the raw range as height (it would read survivors as the floor) |
| `EKF2_BARO_CTRL` | 1 | Baro as a backup across vision gaps |
| `EKF2_GPS_CTRL` | 0 | Indoors, no GPS |
| `EKF2_MAG_TYPE` | 5 | No magnetometer fusion |
| `EKF2_EV_DELAY` | 60 (t) | FAST-LIO pose age at PX4, ms |
| `EKF2_EVP_NOISE` / `EVV` / `EVA` | 0.10 / 0.05 / 0.05 | Measured FAST-LIO accuracy (SITL airframe notes) |
| `EKF2_EV_POS_X/Y/Z` | (m) | FAST-LIO body (the Mid-360 IMU) relative to the FC IMU, **FRD**. SITL, 0.21 m mount at 20°: −0.00475 / −0.02329 / −0.16478 (12.3) |
| `EKF2_RNG_POS_X/Y/Z` | (m) | TFmini lens, FRD. SITL: 0 / 0 / +0.0573. **`_Z`, not `_D`**: v1.14 has no `_D` and ignores it silently |
| `EKF2_MIN_RNG` | 0.10 | TFmini minimum |
| `EKF2_OF_CTRL` | 1 | Fuse optical flow. This is PX4's x/y source after the vision cut |
| `EKF2_OF_POS_X/Y/Z` | (m) | Flow lens, FRD. SITL: 0 / −0.045 / +0.03 |
| `EKF2_OF_QMIN`, `EKF2_OF_DELAY` | defaults | Change only with log evidence (15.3) |

**Arming and flight:**

| Parameter | Value | Meaning |
|---|---|---|
| `COM_ARM_WO_GPS` | 1 | Arm without GPS |
| `COM_ARM_MAG_STR` | 0 | No field-strength check |
| `MIS_TAKEOFF_ALT` | 1.5 | AUTO.TAKEOFF height (mission cruise) |
| `NAV_MC_ALT_RAD` | 0.2 | Altitude acceptance |
| `MPC_THR_HOVER` | (t) | Start at the measured bench estimate; PX4 learns it (`MPC_USE_HTE 1`) |
| `MPC_Z_VEL_MAX_UP` | 1.0 | Climb limit for first flights |
| `MPC_TKO_SPEED` / `MPC_LAND_SPEED` | 0.8 / 0.5 | Takeoff climb / final descent |
| `MPC_XY_VEL_MAX` | 1.0 | Planner flies at 0.6 m/s |
| `MC_YAWRATE_MAX`, `MPC_YAWRAUTO_MAX` | 60 | LiDAR de-skew limit: higher yaw rates starved FAST-LIO in SITL |

**Failsafes (indoor rules):**

| Parameter | Value | Meaning |
|---|---|---|
| `COM_RC_IN_MODE` | 0 | RC transmitter required |
| `NAV_RCL_ACT` | 3 | RC loss → Land |
| `COM_RCL_EXCEPT` | 4 | …except in Offboard: the autonomous mission continues |
| `NAV_DLL_ACT` | 0 | GCS link loss: the mission continues (it is autonomous) |
| `COM_OF_LOSS_T` | 1.0 | Offboard setpoint timeout, s |
| `COM_OBL_RC_ACT` | 4 | Offboard loss (Jetson stack died) → Land |
| `COM_LOW_BAT_ACT` | 2 | Critical battery → Land. The mission's own RTL at 30% comes first |
| `BAT_LOW_THR` / `BAT_CRIT_THR` / `BAT_EMERGEN_THR` | defaults or per pack | **Not** SITL's zeros |
| `CBRK_FLIGHTTERM` | 0 | Terminate on attitude failure (> 60° tilt), as in SITL |
| PX4 **Return** mode | never used | Its straight line home crosses the arena walls. The mission's own return follows the breadcrumbs |

**Logging:** `SDLOG_PROFILE` = default + estimator replay + high rate, for EKF tuning and post-flight analysis
with `tools/flightlog`.

### 7.5 SD card extras (stream rates)

Create `etc/extras.txt` on the FC's SD card. Use the Jetson port's device (TELEM3 = `/dev/ttyS6` on the Agam; **VERIFY**: `mavlink status`
lists each instance's device):

```
mavlink stream -d /dev/ttyS4 -s DISTANCE_SENSOR -r 50
```

Reboot, then on the Jetson run `rostopic hz /mavros/distance_sensor/hrlv_ez4_pub`. It should read ≈ 50 Hz.

### 7.6 FC checks (MAVLink console, before any flight)

| Command | Expect |
|---|---|
| `listener distance_sensor` | `current_distance` = tape distance (9.5), `orientation 25` (downward), changing as you lift the drone |
| `listener sensor_optical_flow` | Quality > 50 over the arena floor at 1 m; values change as you slide the drone |
| `listener vehicle_optical_flow_vel` | Velocity ≈ 0 at rest; sign matches motion (10.4) |
| `listener estimator_status_flags` | After the stack runs: `cs_ev_pos 1`, `cs_ev_hgt 1`, `cs_ev_yaw 1`, `cs_opt_flow 1` |
| `param show EKF2_EV_CTRL` | **11** before every flight |

---

## 8. LiDAR (Livox Mid-360): setup and calibration

### 8.1 Mounting

| Rule | Value / reason |
|---|---|
| Position | Directly above the FC (x = y = 0 if possible), so the vision lever arm is small. Height of the optical origin above the FC IMU: simulation placeholder **0.21 m** |
| Tilt | **20° nose-down** (`mission_config.yaml` `lidar_mid360.mount_pitch_deg 20`). Upright, the −7° lowest ray meets the floor ~13 m out, beyond the walls, so FAST-LIO gets no floor. At 20° about 9% of rays hit the floor ahead |
| Prop clearance | The lowest forward ray at 20° is about −26°. The mount must lift the sensor so that ray clears the prop tips (the generator checks this, `mount_height`) |
| Roll / yaw | 0°, with the sensor's x axis forward, square to the frame (±1°). Yaw cannot be measured from the IMU; it is set mechanically and checked in 8.6 |
| Vibration | Soft-mount (dampers rated for ~300 g), cable strain-relieved. The LiDAR IMU is what FAST-LIO integrates |
| Rigidity | The mount must not flex. A 1° wobble is 0.17 m at 10 m |

### 8.2 Network

1. Power the Mid-360 and find its IP: `192.168.1.1XX`, with XX = the last two digits of the serial number on the
   label.
2. Jetson eth0 has `192.168.1.50/24` (section 4). `ping 192.168.1.1XX` must answer.
3. Optional: Livox Viewer 2 on a laptop on the same subnet shows the point cloud, firmware version and IP. Update
   the firmware to Livox's current release before calibration.

### 8.3 Driver configuration

`catkin_ws/src/livox_ros_driver2/config/MID360_config.json` ships with placeholder addresses. Set them, or let
the generator write a hardware copy (6.1 item 5):

| Field | Value |
|---|---|
| `host_net_info.*_ip` (cmd, push, point, imu) | `192.168.1.50` (the Jetson) |
| `lidar_configs[0].ip` | `192.168.1.1XX` (the LiDAR) |
| ports | Leave the defaults (LiDAR 56100–56500, host 56101–56501) |
| `extrinsic_parameter` | **All zero.** Extrinsics live in FAST-LIO's config, never in the driver as well |

Launch with `xfer_format 1` (CustomMsg), `publish_freq 10`, `multi_topic 0`, frame `livox_frame`
(`launch_ROS1/msg_MID360.launch`).

Check:
- `rostopic hz /livox/lidar` → 10 Hz;
- `rostopic hz /livox/imu` → ~200 Hz;
- `rostopic echo -n1 /livox/imu`: linear acceleration in **g** (|a| ≈ 1.0 at rest). FAST-LIO rescales it; the
  simulation publishes g too.

### 8.4 Time stamps

On power-up the Mid-360 stamps scans and IMU with its own clock, which starts at zero, not ROS time. Scan and IMU
share that clock, so FAST-LIO's scan/IMU alignment is fine either way (`time_sync_en: false`). Two other inputs do
need ROS time:
- **Flow fusion.** FAST-LIO matches `/flow/velocity` samples to scans by ROS time. A sample more than 0.2 s off
  is dropped, so the flow aid and the slip checks silently stop working.
- **PX4's `EKF2_EV_DELAY`.** It assumes a fixed latency between the scan and PX4's clock.

Pick one:

| Option | Setup | Quality |
|---|---|---|
| **Re-stamp (start here)** | A node maps the Mid-360 clock to ROS time with one offset (the minimum delay seen over 10 s), for scans and IMU alike (6.1 item 2) | No hardware setup; good to a few ms if the Ethernet is quiet |
| **PTP** | `sudo ptp4l -i eth0 -m -S` on the Jetson host as a service; the Mid-360 locks to it (IEEE 1588). Stamps are then used as-is | Hardware-grade. Do this before tuning `EKF2_EV_DELAY` finely |

Check: compare `rostopic echo /livox/lidar/header/stamp` with `rostime now`. They must differ by < 0.15 s, and
the difference must not grow over 10 minutes.

### 8.5 Calibration

The Mid-360 needs no user intrinsic calibration (factory). What must be right is **where it sits and how it is
tilted relative to the FC**, and how its IMU relates to its points.

**Step L1: Factory LiDAR ↔ IMU extrinsic (do not estimate).**
- The Mid-360's internal IMU sits at a fixed factory offset from the optical origin. In the LiDAR frame, upright,
  that is `[0.011, 0.02329, −0.04412]` m (`mission_config.yaml` `lidar_mid360.imu_offset`).
- FAST-LIO's `extrinsic_T`/`extrinsic_R` and `imu_to_body_R` are **generated** from it and from the mount pitch.
- Keep `extrinsic_est_en: false`. Online estimation only adds drift here.

**Step L2: Mount pose relative to the FC (measure).**
- Measure the **optical origin** (Livox frame origin, about 47 mm above the sensor's bottom face) relative to the
  **FC IMU centre** (`base_link`), in ROS axes: +x forward, +y left, +z up.
- Tape or CAD, ±5 mm. Pitch with a digital inclinometer on the sensor body, ±0.5°.
- Write into `mission_config.yaml`: `lidar_mid360.mount_height` (and x/y if not zero) and `mount_pitch_deg`. Then
  run `apply_mission_config.py` / `apply_hardware_config.py` (12.3).

**Step L3: Confirm the pitch with the LiDAR's own IMU.**
1. Put the drone on a level surface (bubble level on the FC plate).
2. Record `/livox/imu` for 30 s and average the linear acceleration (in g).
3. For a sensor pitched nose-down by θ, gravity reads a_x = −sin θ, a_z = cos θ. Compute
   **θ = atan2(−a_x, a_z)**: expect **≈ 20.0°** (a_x ≈ −0.342, a_z ≈ 0.940).
4. Roll = atan2(a_y, a_z): expect ≈ 0°.
5. If θ differs from the inclinometer by more than 0.5°, use the IMU value in `mount_pitch_deg`. It is what
   FAST-LIO actually experiences. Regenerate.

**Step L4: Blind radius and self-returns.**
1. **Props off:** record 10 s of `/livox/lidar` and plot the points closer than 0.6 m (`tools` or RViz with a
   range filter). Every frame part that shows up must be inside `blind` (default 0.2 m) or masked.
2. **Props on, tethered, at hover throttle:** repeat. Prop discs must not appear.
3. If they do, raise the mount or `blind` past the farthest visible prop tip. Too large a `blind` costs points
   near walls ("No Effective Points").

**Step L5: Static drift test.**
- Drone on the pad, stack running, 120 s. FAST-LIO (`/Fast_LIO/odometry`) must stay within **2 cm and 0.3°**.
- More than that means time stamps (8.4) or IMU noise. Check vibration from nearby fans.

**Step L6: Carry tests (props off, drone carried by hand at about 1.5 m).**

| Test | Pass |
|---|---|
| 1.00 m forward, back, left, right, up (tape on the floor) | FAST-LIO and `/mavros/local_position/pose` agree with the tape within ±0.05 m, with the **right signs** |
| 360° turn in place | Returns within 0.05 m and 1°; no growing yaw error |
| Walk the arena loop (out of the door and back) and return to the pad mark | Closure error < 0.10 m |
| Wall distances in the map vs tape (3 walls) | ±0.05 m |
| Walk slowly through the known weak band (world x −3…1, y −3…6, and the doorway; fix plan doc 8.2) | Error stays < 0.3 m. Record the raw bag either way |

**Step L7: Optional cross-check with LI-Init.**
- [LiDAR_IMU_Init](https://github.com/hku-mars/LiDAR_IMU_Init) estimates the LiDAR–IMU time offset and extrinsic
  from a hand-held excitation sequence.
- With the built-in IMU it should return the factory extrinsic and ~0 ms. Use it only as a check if L5/L6 fail.

**Step L8: IMU noise with props on.**
- Hover (tethered or in Position mode) and record `/livox/imu`.
- If FAST-LIO jitters (more than 2 cm hover noise) and the IMU shows strong vibration peaks, improve the
  isolation first. Only then raise `acc_cov`/`gyr_cov` (0.1) in steps of 2×.

**Record every calibration flight's raw bag** (6.1 item 6) and replay it with `tools/lio_replay` against the
settings in use. This is how the slide fixes were verified in simulation.

---

## 9. Rangefinder (TFmini Plus): setup and calibration

### 9.1 Role

The TFmini is the stack's **altitude datum**:
- FAST-LIO pins its z to it, behind an obstacle gate.
- PX4's height reference is that z (`EKF2_HGT_REF 3`).
- After a vision cut, the relay sends PX4 the TFmini height directly (`CutHeight`, fix plan doc 8.1).
- The optical flow uses it to turn image motion into metres.

A wrong TFmini is a wrong altitude everywhere.

### 9.2 Factory settings

Check once with Benewake's TF series tool on a USB-TTL adapter. **Leave them at these values** (TFmini Plus
factory defaults):
- 115200 baud;
- 100 Hz frame rate;
- standard 9-byte output in cm.

PX4's `tfmini` driver expects exactly this.

### 9.3 Mounting

| Rule | Why |
|---|---|
| Lens pointing straight down, ±1° | Tilt reads long |
| Beam (≈3.6° cone; ~13 cm spot at 2 m) clear of legs, battery straps, the camera gimbal and the flow sensor | Anything in the beam is read as the floor |
| Lens ≥ 0.10 m above the floor when **landed** | Below its 0.10 m minimum the sensor reads invalid on the pad. SITL had the lens ~0.17 m up |
| Near the flow sensor, but not in its view | The flow sensor needs the same floor distance |
| Measure the lens position relative to the FC IMU (FLU) | → `rangefinder.mount_offset` (down distance) and `EKF2_RNG_POS_*` (FRD) |

### 9.4 Data path to ROS

TFmini → GPS2 → PX4 `tfmini` driver (`SENS_TFMINI_CFG 202`) → `distance_sensor` → MAVLink `DISTANCE_SENSOR`
(PX4 numbers the sensor by instance, so this one is **id 0**) → MAVROS
`/mavros/distance_sensor/hrlv_ez4_pub` (MAVROS's id-0 entry) → `rangefinder_node.py` (`source: fcu`) →
**`/tfmini/range`**.

Everything that reads `/tfmini/range` then works unchanged:
- FAST-LIO (`rangeCb`);
- the guard's range watchdog;
- `flow_velocity.py` (fallback only; it prefers the distance PX4 attaches to each flow sample);
- the relay's landing height.

The relay node drops readings outside 0.10–12 m and below the strength threshold, so a silent sensor looks
silent and trips the guard's watchdog instead of faking an altitude.

### 9.5 Calibration and checks

| Test | Pass |
|---|---|
| FC console `listener distance_sensor` at rest | Steady, valid; `orientation 25` |
| Hold the drone level over the **arena floor**, tape-measured lens height 0.30 / 0.50 / 1.00 / 1.50 / 2.00 m | Reading = tape ± 0.03 m (datasheet ±5 cm to 6 m). Check on every floor material in the arena (dark mats and glossy tiles read differently) |
| Same with `/tfmini/range` on the Jetson | Same values, ≈ 50 Hz after 7.5 |
| `/mavros/local_position/pose` z with the stack running, drone held at 1.00 m above the floor | 1.00 ± 0.05 m after the datum offsets (12.3). A constant error means `mount_offset`/`EKF2_RNG_POS_Z` are wrong |
| Pass the drone over a 0.3 m box (survivor stand-in) | FAST-LIO logs "treating as an obstacle", and its z does **not** dip |

---

## 10. Optical flow (Holybro PMW3901): setup and calibration

### 10.1 Role

The flow sensor gives a horizontal velocity that does not depend on walls. It is used in three places:
- FAST-LIO fuses it every scan (`flow_velocity.py` → `/flow/velocity`), which holds FAST-LIO where the LiDAR
  geometry is weak.
- The mission tree compares FAST-LIO with it. The slip and divergence checks start the hold-and-spin or the
  safety landing.
- **After a vision cut, PX4 flies on flow alone** (`EKF2_EV_CTRL 10`, `EKF2_OF_CTRL 1`).

### 10.2 Mounting and PX4 settings

| Item | Value |
|---|---|
| Interface | UART to TELEM3. `SENS_TFLOW_CFG 103`. PX4's UART flow driver sets the port speed itself. **VERIFY** `listener sensor_optical_flow` shows data after a reboot |
| Supply | 3–5 V from the port |
| Orientation | Lens down. `SENS_FLOW_ROT` = the board's rotation relative to the vehicle: 0 when the board's front matches the vehicle's front, increasing clockwise. The board marks its **back** with a notch or arrow |
| Position | Near the centre, beside the TFmini, out of the TFmini beam and the camera's view. Measure the lens relative to the FC IMU (FLU) → `flow_sensor.mount` and `EKF2_OF_POS_*` (FRD) |
| Height | The PMW3901 needs ≥ 8 cm to focus; it is fine from the pad height up to the 4 m `range_max` |
| Floor | Needs **texture and light**. Plain glossy or uniformly coloured floors give low quality. Check the real arena floor (10.4) |

### 10.3 Data path to ROS

PMW3901 → TELEM3 → PX4 → MAVLink `OPTICAL_FLOW_RAD` (10 Hz in Onboard mode) →
`/mavros/px4flow/raw/optical_flow_rad` → `flow_velocity.py` → `/flow/velocity`.

This is the same path as in SITL. `flow_velocity.py`:
- scales by the floor distance PX4 attaches to each sample (the TFmini);
- moves the velocity from the lens to the FAST-LIO body.

### 10.4 Calibration and checks

| Test | Pass |
|---|---|
| Quality over the arena floor at 0.5 / 1.0 / 1.5 m, normal lighting | `quality` ≥ 100 (`flow_sensor.quality_min` is 50). If it is lower, improve the lighting or move the sensor |
| **Rotation test:** spin the drone on the spot, held at 1 m | `/flow/velocity` stays near 0 (< 0.05 m/s). PX4 removes the rotation with the FC gyro; a large reading means `SENS_FLOW_ROT` is wrong |
| **Sign test:** carry 1.00 m forward, then 1.00 m left, at 1.5 m height | Integrated `/flow/velocity` ≈ +1.0 m in x, then +1.0 m in y (FLU), within ±10%. A sign flip = wrong rotation |
| Agreement with FAST-LIO during the carry tests (8.6) | The mission tree's slip and divergence checks stay quiet (BT log) |
| **Noise:** hover still for 60 s (tethered or Position mode) | Std of `/flow/velocity` → set `flow_sensor.sigma_v` (SITL used 0.03 m/s; re-measure on the real sensor and floor, as the config asks) |
| PX4 fusion | `estimator_status_flags` `cs_opt_flow 1` in hover; no repeated flow rejections in the log |

---

## 11. Camera (SIYI A8 mini): setup and calibration

### 11.1 Role

The detector (`survivor_detector.py`, YOLO) finds survivors in `/camera/image_raw`. It then places each one on the
map by intersecting the pixel ray with a plane at the survivor's body height (`perception.target_height_m`),
using the camera's pose relative to `base_link`. So **intrinsics and the camera's pose both decide the survivor
position error** (target ≤ 0.5 m, grid cell correct).

### 11.2 Camera configuration (SIYI Assistant, once)

| Setting | Value |
|---|---|
| IP | `192.168.144.25` (factory) or a non-clashing address (section 4) |
| Main stream | **1280 × 720, H.264, 30 fps**, moderate bitrate (4–6 Mbit/s). 4K costs decode time and buys nothing for a 640-px detector |
| Stream URL | `rtsp://192.168.144.25:8554/main.264` (the URL's IP must match the camera's) |
| Zoom | **1×, fixed.** Digital zoom changes the intrinsics |
| Firmware | Latest SIYI release, before calibrating |

### 11.3 Gimbal mode

The detector assumes a **fixed camera pose relative to the body** (as in simulation: 15° down, no articulation).
The A8 mini is a stabilised gimbal, so choose deliberately:

| Option | Effect | Use |
|---|---|---|
| **Body-fixed ("FPV"-type mode), pitch set to 15° down** | Camera moves with the drone. The static TF (`camera.mount`) is valid | **Phase 1 (recommended)** |
| Stabilised (lock/follow modes) | Steadier image, but the camera's pitch and roll no longer follow the body, so a static TF is wrong while the drone tilts | Only once the gimbal attitude is read back (SIYI SDK over UDP) and published as a live TF |

Set the mode and pitch with SIYI Assistant, or at start-up with the SIYI SDK (UDP to the camera; **VERIFY** the
command set and port in SIYI's SDK document). Mode names differ between firmware versions, so **VERIFY** which
mode keeps the camera body-fixed.

### 11.4 On the Jetson

`camera_publisher.py` (`hardware.yaml` `camera.source: rtsp://...`) opens the stream through GStreamer and
publishes `/camera/image_raw` at `publish_fps` (10) with `/camera/camera_info`. The detector samples it at
`detect_hz`.

- Inside the Noetic container on JetPack 6, decoding is on the CPU (`avdec_h264`). 720p30 costs a fraction of
  one core; measure it in G1.
- Check: `rostopic hz /camera/image_raw` ≈ 10 Hz, image upright (`rotate_180` if mounted upside down), latency
  < 300 ms (wave a hand, compare).

### 11.5 Intrinsic calibration

1. **Target:** a rigid checkerboard, e.g. 9 × 6 inner corners, 25 mm squares, flat on a board.
2. **Capture** at the **exact** resolution and zoom used in flight. From the GCS laptop with the ROS link:
   ```bash
   rosrun camera_calibration cameracalibrator.py --size 9x6 --square 0.025 \
          image:=/camera/image_raw camera:=/camera
   ```
   Move the board through the whole frame (corners and edges), at several tilts and distances (0.5–2 m), until all
   bars are green.
3. **Accept** if the reprojection error is < 0.5 px. Save `ost.yaml` to
   `nidar_hardware/config/camera/ost.yaml` and set `camera.calibration_file`.
4. **Check:** straight edges (door frames) are straight in the undistorted image.

### 11.6 Camera pose relative to the drone (extrinsic)

1. **Measure:**
   - optical centre (lens) relative to the FC IMU, FLU, ±1 cm;
   - pitch with an inclinometer on the camera face, ±0.5°.
   - Write `camera.mount`. Sign: in `hardware.yaml` **positive pitch = lens down** (ROS). The simulation config
     writes the same 15° down as `pitch_deg: -15`. Use one convention per file and check the frame chain the
     generator prints.
2. **Overlay check (recommended):** project LiDAR points into the image with the measured pose (RViz camera
   display, or [direct_visual_lidar_calibration](https://github.com/koide3/direct_visual_lidar_calibration),
   targetless). Wall edges and the door frame must line up within a few pixels. If they are offset, correct
   yaw/pitch.
3. **Field check with dummies:**
   - Place a survivor dummy at a tape-measured arena position.
   - Carry or hover the drone at cruise height so the dummy is seen at 2, 4 and 6 m.
   - The reported position must be within **0.3 m**.
   - Diagnose a bias: lateral → camera yaw; along-range → pitch or `target_height_m`; growing toward the image
     edges → intrinsics.

### 11.7 Detector model

| Path | Steps |
|---|---|
| CPU (fallback) | Export YOLO26S_DRONE_PERSON_V1 to NCNN (`export_detector.sh`), set `perception.model` to the `*_ncnn_model` directory, `device: cpu`, `detect_hz` 2. G1 (27 Oct): **2.6 Hz at most** on cores 4–5 (381 ms per 1280×720 frame), so it fails the 3 Hz it was given |
| **GPU (selected at G1)** | `device: trt`. The 20.04 container cannot load JetPack 6's TensorRT 10 (22.04 only), so the forward pass runs on the **host**: `nidar_hardware/scripts/trt_detector_server.py`, started by `scripts/jetson_onboard.sh bringup`, serving `survivor_detector.py` over `/dev/shm/nidar_trt_detector.sock`. Build the engine once per Jetson/JetPack: `scripts/jetson_onboard.sh trt-engine` (ONNX from the image, fp16 engine on the host, ~10 min; engines are tied to the GPU and TensorRT version). Same head and NMS as `best.pt`. G1 (27 Oct): 39 Hz on the host, 29 Hz through the socket, the node holds 10 Hz at 40 ms; boxes within 2.5 px of `best.pt`, same detections. `detect_hz` 5 |

**Validate on real footage of the arena dummies** before trusting the simulation-trained thresholds:
- recall at 2–6 m;
- false positives on clutter;
- the 0.55 confidence threshold.

---

## 12. Frames and the measurement sheet

### 12.1 Frames and sign conventions

```
world ── map ── camera_init ──(FAST-LIO)── body (Mid-360 IMU) ── base_link (FC IMU) ─┬─ livox_frame
                                                                                      ├─ tfmini_link
                                                                                      ├─ flow_link
                                                                                      └─ camera_link
```

| Convention | Rule |
|---|---|
| ROS / `mission_config.yaml` / `hardware.yaml` | **FLU**: +x forward, +y left, +z up. Metres, degrees |
| PX4 parameters (`EKF2_*_POS_*`) | **FRD**: +x forward, +y right, +z down. From FLU: (x, −y, −z) |
| `base_link` | The **FC IMU** (PX4's body origin). Every mount is measured from the FC centre, not the frame centre |
| `camera_init` | Where FAST-LIO started. **Always start the stack with the drone on the pad centre, nose toward the arena door** (`launch_pad.spawn_yaw`). That places the map, the grid and the survivors in the arena frame |

### 12.2 Measurement sheet (fill in on the built frame)

| # | Quantity | How | Tolerance | Goes to |
|---|---|---|---|---|
| 1 | FC IMU centre (reference point) | Mark the board centre on the frame | – | Origin of everything below |
| 2 | Mid-360 optical origin (x, y, z) | Tape/CAD to the origin (≈47 mm above the sensor base) | ±5 mm | `lidar_mid360.mount_height` (+x/y); generator → FAST-LIO, `EKF2_EV_POS_*` |
| 3 | Mid-360 pitch | Inclinometer, then IMU check (8.5 L3) | ±0.5° | `lidar_mid360.mount_pitch_deg` |
| 4 | TFmini lens (x, y, z) | Tape | **±3 mm in z** (it is the altitude) | `rangefinder.mount_offset`, `EKF2_RNG_POS_*` |
| 5 | Flow lens (x, y, z) and board rotation | Tape; arrow direction | ±1 cm, 90° steps | `flow_sensor.mount`, `EKF2_OF_POS_*`, `SENS_FLOW_ROT` |
| 6 | Camera optical centre (x, y, z), pitch | Tape, inclinometer | ±1 cm, ±0.5° | `camera.mount` |
| 7 | Prop tip radius from the centre | Tape, outermost tip | ±5 mm | `vehicle.collision_radius` (12.4) |
| 8 | FC IMU height above the pad when parked | Tape, drone on the pad | ±5 mm | `vehicle.belly_clearance` (→ `camera_init_world_z`) |
| 9 | Pad thickness, pad position and door position in the arena | Tape on site | ±1 cm | `mission_config.yaml` arena / launch pad / entry |
| 10 | All-up mass, prop size, motor KV | Scale, labels | – | `MPC_THR_HOVER` estimate, the airframe spec |
| 11 | Lowest hanging part below the FC | Tape | ±5 mm | `belly_clearance` check; TFmini dead zone (9.3) |

### 12.3 Derived values (the generator computes them; this is how)

- **FAST-LIO body position** (`EKF2_EV_POS_*`):
  - body = LiDAR origin + R_pitch · IMU offset, where R_pitch is a rotation about +y by the nose-down pitch θ.
  - For the SITL placeholder (origin 0.21 m above the FC, θ = 20°, IMU offset (0.011, 0.02329, −0.04412)):
    body = (−0.00475, 0.02329, 0.16478) m in FLU.
  - In FRD that is **(−0.00475, −0.02329, −0.16478)**, the SITL airframe's values. Recompute from items 2 and 3.
- **FAST-LIO `tfmini_mount_offset`** = TFmini lens depth below the FC + body height above the FC. SITL:
  0.0573 + 0.16478 = 0.22208.
- **FAST-LIO `camera_init_world_z`** = body height above the arena floor at start = FC height above the floor on
  the pad (pad thickness + item 8) + body height. SITL: 0.26 + 0.16478 = 0.42478.
- **PX4 offsets:** FRD of items 4 and 5.

After any change:
1. Edit `mission_config.yaml` / `hardware.yaml`.
2. Run `apply_mission_config.py` and `apply_hardware_config.py`.
3. Read the printed frame chain.
4. Reload the PX4 file (7.4).
5. Restart the stack.

### 12.4 Collision radius: check this first

The simulated frame has a 0.27 m collision radius (centre to the outermost prop tip). The arena's median corridor
at cruise height is about 0.80 m. The planner inflates obstacles by 0.40 m, and that must stay ≥ the radius plus
the localisation error (≥ 0.1 m margin).

**If the real drone's radius is larger than about 0.30 m, it will not fit the corridors** the way the simulated
one does. Measure item 7 before anything else, and re-run the simulation with the real radius
(`vehicle.collision_radius`, `planner.obstacles_inflation`) before the first arena flight.

---

## 13. Bring-up sequence and gates

Do not start a step until the previous gate passes. Record the raw bag on every powered step from 13.4 on.

### 13.1 G0: Laptop, before hardware

- Repository work 6.1 done.
- Unit tests pass (FAST-LIO, FUEL, mission tree, relay `test_cut_height.py`, hardware nodes).
- The simulation acceptance set still passes with `use_sim_time` and the hardware launch.
- Stack pinned to **6 cores** on the laptop: coverage, survivors and FAST-LIO rate within 10% of the
  unrestricted baseline (edge plan G0).

### 13.2 G1: Jetson on the bench, offline

- Container built; workspace built with the `jetson` profile.
- **Replay** recorded SITL bags (`logs/bags/lio_inputs_*`) through FAST-LIO, FUEL and the detector on the Jetson.

**Pass:**
- FAST-LIO ≥ 9 Hz, latency < 100 ms.
- Trajectory within 0.1 m of the laptop replay.
- Detector at its rate with the same boxes.
- No thermal throttling over 30 min.

This gate decides CPU NCNN versus a GPU detector.

**Results, 27 Oct 2026** (MAXN_SUPER, open bench; bag `lio_inputs_20261022_200925_0`, 334 s, 148 m;
logs in `~/nidar_onboard/logs/g1_*` on the Jetson):

| Check | Result | |
|---|---|---|
| FAST-LIO rate | 9.98 Hz, alone and loaded (TensorRT detector flat out from cores 4–5, core 3 busy) | Pass |
| FAST-LIO latency (scan delivered to pose) | 14 ms mean / 38 ms max alone; 10 ms / 31 ms loaded | Pass |
| Trajectory | Scored against the simulator truth (run `20261022_200921`), median / p90 / max: laptop live run 6 / 12 / 17 cm; laptop replay 6 / 11 / 14 cm; Jetson replay alone 6 / 11 / 17 cm; Jetson replay with the TensorRT detector loaded 6 / 10 / 14 cm; no jumps in any. The 14–17 cm peak is in every run, the laptop's too: FAST-LIO on this recording, not the Jetson | **Pass** (27 Oct): the Jetson matches the laptop replay within 3 cm |
| Detector | NCNN on cores 4–5: 2.6 Hz (fails 3 Hz). TensorRT fp16 (11.7): node holds 10 Hz at 40 ms; boxes within 2.5 px of `best.pt`, same detections | GPU selected |
| Thermal, 30 min, six cores at 100 % | CPU max 55.8 °C, no clock drops on the loaded cores, fan ≤ 91/255, ~8.9 W | Pass on the bench; repeat in the closed frame (5.4) |
| FUEL | Not replayed (needs the mission tree); core 3 was held busy in its place | Measure at G2 |

### 13.3 G2: FC and Jetson linked (props off)

1. FC set up (7.1–7.6). FC to Jetson over TELEM2; MAVROS connects.
2. `rostopic hz`: `/mavros/imu/data` ~50 Hz, `/mavros/distance_sensor/hrlv_ez4_pub` ~50 Hz,
   `/mavros/px4flow/raw/optical_flow_rad` 10 Hz.
3. `/tfmini/range` and `/flow/velocity` are live.
4. The GCS connects over each link you will use (radio, Wi-Fi).

**Pass:** all topics at rate; tilting the drone moves the GCS attitude; `EKF2_EV_CTRL` reads 11.

### 13.4 G3: Full stack static and carried (props off)

1. Sensors and calibrations 8.2–8.5 L1–L6, 9.5, 10.4, 11.5–11.6.
2. Full stack up (READY on the GCS).
3. Carry tests: FAST-LIO, PX4 local position and the GCS map agree, with the right signs.
4. **Bench test of the safety landing pipeline, props off:**
   - Carry the drone at ~1.2 m and publish `/mission/vision_cut` (the 23 Oct injector does this).
   - PX4 must switch to `EKF2_EV_CTRL 10`.
   - x/y must come from flow (`cs_opt_flow 1`, `cs_ev_pos 0`).
   - The relay must log "height now from the TFmini range (offset …)".
   - PX4's z must still track the tape.
5. Then **restart** the stack and confirm 11 is restored (6.1 item 3).

**Pass:** all of the above.

### 13.5 G4: First flights (safety pilot, tether for the first ones)

| Step | What | Pass |
|---|---|---|
| a | Manual hover in **Position** mode on vision (RC), 30 s, at 1 m | Holds within ±0.2 m; no EKF resets; vibration metrics green in the log |
| b | Tune `EKF2_EV_DELAY` and `MPC_THR_HOVER` from that log (15.1, 15.2) | Vision innovations centred |
| c | GCS **TAKEOFF**, climb to 1.5 m, hold 20 s, then **RTL** (lands on the pad) | Climb straight up, hold ±0.15 m, land on the pad within 0.3 m |
| d | Takeoff, then a deliberate vision cut over the pad (injector), safety landing | Brakes, lands in place: drift < 0.3 m, tilt < 15°, disarms |
| e | Takeoff and door crossing, then RTL | Through the door without contact; slip checks quiet |
| f | Full mission in the arena | Same acceptance as simulation: coverage, survivors in the right cell, landing on the pad |

After every flight:
- pull the ULog and the raw bag;
- run `tools/flightlog/pack.py` and `tools/lio_replay/score_lio.py` (no truth on hardware, so compare FAST-LIO
  with flow and with the tape marks);
- note anything new in `trial_failures_and_fixes_*.md`.

---

## 14. Safety rules for every powered test

1. **Props off** for everything up to 13.5. Remove them, don't just disarm.
2. Kill switch tested before every flight session. The safety pilot holds the RC with Position mode one flick away.
3. **Tether** (or a net) for the first hovers.
4. Battery charged; real failsafes loaded (7.4). Never fly with SITL's battery values.
5. `param show EKF2_EV_CTRL` = 11 before every takeoff, until 6.1 item 3 enforces it.
6. Clear arena; no people inside the walls during autonomous flight.
7. Start the stack with the drone on the pad, facing the door (12.1). If it was moved, restart the stack.
8. Any unexplained behaviour: land, keep the logs, analyse before the next flight.

---

## 15. Tuning on the real vehicle

### 15.1 `EKF2_EV_DELAY`

The time between a LiDAR scan and PX4 receiving its pose (the relay stamps poses with `now()`). Start at 60 ms.

1. Fly a manual hover with small stick inputs.
2. In the log, compare `vehicle_visual_odometry` with `vehicle_local_position` (PlotJuggler or Flight Review).
3. Step the value by 10 ms until vision innovations stop oscillating during motion.

Do this after the time stamps are settled (8.4).

### 15.2 Hover thrust

After a hover, set `MPC_THR_HOVER` to the logged `hover_thrust_estimate`.

### 15.3 Estimator noise

| Symptom | Knob |
|---|---|
| Vision position resets in the log | Raise `EKF2_EVP_NOISE` (0.10) |
| Sluggish position estimate | Lower `EKF2_EVP_NOISE` |
| Flow rejected in hover | Check quality (10.4), `EKF2_OF_QMIN`, mount rotation |
| Flow fused but PX4 drifts after a cut | Re-check flow scale and sign (10.4), `EKF2_OF_POS_*` |

### 15.4 FAST-LIO

| Symptom | Knob |
|---|---|
| Odometry < 9 Hz, CPU saturated | `point_filter_num` 4 → 6; `filter_size_surf/map` 0.5 → 0.6; lower `detect_hz` |
| "No Effective Points" near walls | Lower `blind` (if no prop returns) |
| Map rotated against the arena | Not started on the pad facing the door; or the LiDAR yaw is wrong |
| Constant altitude error | `rangefinder.mount_offset` / `EKF2_RNG_POS_Z` |
| Slides in the weak band (central-west, doorway) | Known simulation finding (fix plan doc 8.2). Record bags there and replay them |

### 15.5 Flow and mission tree

- `flow_sensor.sigma_v` from the noise test (10.4).
- Slip and divergence thresholds (`lio_flow_max_err` 0.40 m/s, slip 0.9 m over 10 s) were calibrated in
  simulation. Check against real hover and carry data that they stay quiet in normal flight.

### 15.6 Detection

`detect_hz`, `confidence_threshold`, `target_height_m`; tracker association radius and confirmation threshold
(`nidar_perception/launch/detector.launch`).

---

## 16. Troubleshooting

| Problem | Check |
|---|---|
| MAVROS never connects | `fcu_url` device/baud = `SER_TEL2_BAUD`; TX/RX crossed; `MAV_1_CONFIG 102`; `UXRCE_DDS_CFG 0`; nothing else holds `/dev/ttyTHS1` (`lsof`); loopback test (5.2) |
| `/mavros/distance_sensor/*` missing | `SENS_TFMINI_CFG` = the port the TFmini is on; FC rebooted; `listener distance_sensor`; MAVROS distance_sensor plugin loaded |
| `/tfmini/range` missing but MAVROS has the sensor | `rangefinder_node.py` running with `source: fcu`, topic name matches (`rostopic list \| grep distance_sensor`) |
| No `OPTICAL_FLOW_RAD` | `SENS_TFLOW_CFG 103`; `listener sensor_optical_flow`; `MAV_1_MODE 2` (Onboard streams it) |
| `/flow/velocity` all rejected | Quality (light, floor texture); distance band 0.1–4 m; the `flow_velocity` stats line in its log |
| Mid-360 not answering ping | Its power (9–27 V); the switch; the Jetson's `192.168.1.50` address |
| No `/livox/lidar` | Driver JSON IPs (8.3); a firewall on the host; `ss -ulnp \| grep 563` |
| FAST-LIO runs but flow is never fused | Time stamps (8.4): scans not in ROS time |
| Map tilted or floor curved | `mount_pitch_deg` wrong (8.5 L3) |
| Camera stream black or slow | RTSP URL/IP; camera powered after the switch; resolution 720p; CPU decode load |
| Survivors placed wrong | 11.6 diagnosis |
| TAKEOFF refused | The commander names the failing check (6.2) |
| After a safety landing the next flight drifts | `EKF2_EV_CTRL` left at 10 (6.1 item 3) |
| Arming refused | QGC messages: safety switch, battery, RC, pre-arm checks |

---

## 17. Open items

| # | Item | Owner / how |
|---|---|---|
| 1 | AeroMind 6X **Mini** exact port → UART mapping, PX4 build target, TELEM2 device for `extras.txt` | Arkin Labs datasheet; `mavlink status` on the board |
| 2 | SIYI A8 mini supply voltage; the gimbal mode that keeps the camera body-fixed; SDK command port | SIYI manual and SDK document |
| 3 | Holybro PMW3901 connector pinout and default baud on the AeroMind's TELEM3 | Holybro product page; `listener sensor_optical_flow` |
| 4 | Real frame: prop tip radius, mass, prop size, motors, battery (12.2 items 7 and 10) | Build team. **The collision radius decides whether the arena fits (12.4)** |
| 5 | GCS radio: SiK or T12 air unit, its baud and its IP subnet (section 4) | Team |
| 6 | Real arena measurements: pad, door, walls, floor material (flow quality) | On site |
| 7 | CPU NCNN detector or GPU path | **Decided at G1, 27 Oct: GPU (TensorRT on the host, 11.7)** |
| 8 | Repository work 6.1, especially item 3 (`EKF2_EV_CTRL` restore) | Before G2 |

---

## 18. Sources

**Vendor and PX4 documentation (read 23 Oct 2026):**
- Arkin Labs AeroMind 6X product page: https://arkinlabs.in/products/aeromind-6x/
- PX4 v1.15, PMW3901-based flow sensors (Holybro UART board, `SENS_TFLOW_CFG`, `SENS_FLOW_ROT`, external
  rangefinder): https://docs.px4.io/v1.15/en/sensor/pmw3901.html
- PX4 v1.14, Holybro Pixhawk 6X (FMUv6X serial-port mapping used for the AeroMind until verified, power limits):
  https://docs.px4.io/v1.14/en/flight_controller/pixhawk6x.html
- ArduPilot, SIYI gimbals (A8 RTSP URL `rtsp://192.168.144.25:8554/main.264`):
  https://ardupilot.org/sub/docs/common-siyi-zr10-gimbal.html
- SIYI A8 mini camera manager (host addressing on 192.168.144.x): https://github.com/julianoes/siyi-a8-mini-camera-manager
- LiDAR–IMU initialisation and calibration (LI-Init): https://github.com/hku-mars/LiDAR_IMU_Init
- Targetless LiDAR–camera calibration: https://github.com/koide3/direct_visual_lidar_calibration

**Repository facts used:**
- PX4 v1.14 Onboard-mode stream list (`src/modules/mavlink/mavlink_main.cpp`), `DISTANCE_SENSOR` id = instance
  (`streams/DISTANCE_SENSOR.hpp`);
- SITL airframe `1026_gazebo-classic_x500_mid360`;
- `mission_config.yaml` (sensor blocks), `nidar_sim_mid360.yaml`, `flow_velocity.py`, `relay_odometry.py`
  (`CutHeight`, vision cut);
- MAVROS `px4_config.yaml` (distance_sensor id 0 = `hrlv_ez4_pub`);
- `hardware_deployment_test` branch (`hardware/DEPLOYMENT.md`, `nidar_hardware`, `Dockerfile.jetson`).
