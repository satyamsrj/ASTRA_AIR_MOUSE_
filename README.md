# OffGrid GCS (`offgrid-gcs`): Autonomous GPS-Denied Exploration & Mapping

This repository contains **OffGrid GCS** alongside the complete autonomous exploration, volumetric mapping, flight simulation, and companion-computer deployment stack. It is designed for **zero-friction team deployment** using Docker, ROS Noetic, Gazebo Classic, FAST-LIO2, FUEL, PX4 Autopilot SITL, and the standalone cross-platform Electron desktop application (`OffGrid GCS`).

---

## System Prerequisites & Requirements

Before setting up the environment, ensure your host system meets the following software and hardware requirements:

### 1. Host Operating System
* **Recommended:** Ubuntu 20.04 LTS or Ubuntu 22.04 LTS (or any Linux distribution running an X11 display server).

### 2. Docker Engine & User Permissions
* **Docker Engine Version:** Docker Engine `v20.10.0` or higher (`v24.0+` recommended).
* **Non-Root Docker Privileges:** Ensure your user account is added to the `docker` group so container management scripts execute without requiring `sudo`:
  ```bash
  sudo usermod -aG docker $USER
  newgrp docker
  ```

### 3. Display Authorization & Graphical Forwarding (X11)
* **X11 Utilities:** Install `xhost` on the host to allow the Docker container to render Gazebo and RViz GUIs on your host display:
  ```bash
  sudo apt-get update && sudo apt-get install -y x11-xserver-utils
  ```
* **Graphics Drivers:** OpenGL 3.3+ hardware acceleration (NVIDIA proprietary drivers or Intel/AMD Mesa drivers).

### 4. GPU Access for Onboard Inference (optional, for YOLO detection work)
* **NVIDIA Driver:** Host driver `>= 525` (CUDA 12.1 compatible; the image ships a self-contained CUDA 12.1 PyTorch build, no host CUDA toolkit needed).
* **NVIDIA Container Toolkit:** Required so Docker can pass the GPU through to the container:
  ```bash
  distribution=$(. /etc/os-release; echo $ID$VERSION_ID)
  curl -fsSL https://nvidia.github.io/libnvidia-container/gpgkey | sudo gpg --dearmor -o /usr/share/keyrings/nvidia-container-toolkit-keyring.gpg
  curl -s -L https://nvidia.github.io/libnvidia-container/$distribution/libnvidia-container.list | \
    sed 's#deb https://#deb [signed-by=/usr/share/keyrings/nvidia-container-toolkit-keyring.gpg] https://#g' | \
    sudo tee /etc/apt/sources.list.d/nvidia-container-toolkit.list
  sudo apt-get update && sudo apt-get install -y nvidia-container-toolkit
  sudo nvidia-ctk runtime configure --runtime=docker
  sudo systemctl restart docker
  ```
* **Verify:** `docker info | grep -i nvidia` should list the `nvidia` runtime. `scripts/docker_dev_start.sh` and `./run.sh` auto-detect this and add `--gpus all` when launching the container; they fall back to CPU-only with a warning if not found.
* **Test trial:** once inside the container, run `python3 scripts/test_gpu_inference.py` to confirm the container sees the GPU and can run a real YOLOv8 forward pass on it.

### 5. Recommended Hardware Specifications
* **CPU:** Quad-core 2.5GHz+ processor (8+ threads recommended for concurrent SITL, SLAM, and FUEL planning loops).
* **RAM:** Minimum **8 GB** (16 GB recommended for parallel `catkin build` compilation).
* **Disk Storage:** **25 GB** free storage space (for Docker image, PX4 SITL build targets, and ROS workspace build files).

---

## Quickstart: Single-Command Execution

The compilation, container lifecycle, simulation, Web GCS, and hardware verification checks are unified under a **single master executable runner** (`./run.sh` / `python run.py`):

```bash
# Clone the repository with all submodules
git clone --recurse-submodules https://github.com/satyamsrj/offgrid-gcs.git
cd offgrid-gcs

# Single command to build and run the full autonomous mission:
./run.sh
```

> **Cross-Platform Compatibility:**
> * **Linux / macOS:** Run `./run.sh` (or `bash run.sh`).
> * **Windows:** Run `python run.py` (or `./run.sh` in Git Bash / WSL2).

### What the Single Command Does Autonomously

1. **Host Display & GPU Authorization:** Configures host X11 display socket forwarding (`xhost +local:docker`) and passes `--gpus all` if NVIDIA Container Toolkit is present.
2. **Docker Container Management:** Detects whether you are running on host or inside container; builds `ros-noetic-workspace` if missing, and starts/attaches to the persistent `ros_workspace` container.
3. **Automated PX4 Firmware Build:** Checks if PX4 SITL (`v1.16.2` by default, or `PX4_SIM_VERSION=1.14.3`) is compiled; runs `./catkin_ws/src/nidar_platform/scripts/build_px4.sh` if missing.
4. **Automated Catkin Build:** Checks whether `catkin_ws/devel/setup.bash` exists; runs `catkin build` automatically if uncompiled.
5. **Environment Sourcing & Launch:** Sources `./scripts/setup_env.sh` and launches `./scripts/test_takeoff.sh` (delegating to `nidar_bringup/scripts/test_takeoff.sh`).

### Command Matrix & Execution Options

| Command | Execution Mode | Description |
|---|---|---|
| `./run.sh` *(or `python run.py`)* | **Full Mission (GUI)** | Auto-builds all targets and executes the complete autonomous flight mission with Gazebo GUI. |
| `./run.sh headless` | **Headless Mission** | Executes full simulation headlessly (no Gazebo GUI). Saves significant CPU/RAM; recommended for CI and laptops. |
| `./run.sh rviz` | **Mission + RViz** | Launches simulation with RViz 3D point cloud, real-time occupancy grid, and B-spline trajectory visualization. |
| `./run.sh gcs` | **Web GCS UI** | Starts the FastAPI backend + React Web GCS on `http://localhost:8000` (`nidar_gcs/scripts/start_gcs.sh`). |
| `./run.sh hardware` | **Hardware Verification** | Runs Jetson/FC G2 check (`scripts/g2_check.sh`) if `nidar_onboard` container is running, else runs `nidar_hardware/test/test_hw_nodes.py` unit tests and pre-flight parity checks. |
| `./run.sh build` | **Build Only** | Pre-compiles the PX4 SITL target and Catkin workspace without launching simulation. |
| `./run.sh clean` | **Process Cleanup** | Stops all simulation, ROS, Gazebo, PX4, FAST-LIO, and FUEL processes via `nidar_bringup/scripts/stop_sim.sh`. |
| `./run.sh help` | **Help Reference** | Displays CLI usage syntax, flags, and quick examples. |

---

## Alternative: Step-by-Step Manual Container Workflow (Optional)

### Step 1: Launch the Automated Dev Container
Run the included Docker dev starter script. This will automatically set up host X11 socket authorization, build the ROS Noetic + Livox-SDK + FUEL container image if needed, and create/attach a persistent development container named `ros_workspace`:
```bash
chmod +x scripts/docker_dev_start.sh
./scripts/docker_dev_start.sh
```

> **Note on Container Lifecycle:** The dev container is persistent (`ros_workspace`). After exiting the container shell, you can re-attach at any time by running `./scripts/docker_dev_start.sh` or:
> ```bash
> docker start ros_workspace && docker exec -it ros_workspace /bin/bash
> ```

### Step 2: Build & Run Simulation
Inside the Docker interactive shell, execute the build scripts to compile the PX4 firmware and ROS packages:
```bash
# 1. Compile PX4 SITL target
./catkin_ws/src/nidar_platform/scripts/build_px4.sh

# 2. Compile custom ROS packages (FAST-LIO2, FUEL, Drivers)
cd catkin_ws && catkin build
source devel/setup.bash && cd ~/NIDAR

# 3. Launch automated flight & autonomous exploration (with GUI)
./scripts/test_takeoff.sh true
```

### Run it from the web GCS instead

```bash
catkin_ws/src/nidar_gcs/scripts/setup_gcs.sh   # once per machine: backend deps, Node, UI build
catkin_ws/src/nidar_gcs/scripts/start_gcs.sh   # then open http://localhost:8000 -> SIMULATION -> START
```

START/PAUSE/RESET drive the same orchestrator; telemetry, mission phase, live 2D map, camera with
detections, survivors and health are live in the UI. See [`catkin_ws/src/nidar_gcs/README.md`](catkin_ws/src/nidar_gcs/README.md).

---

## OffGrid GCS (`v1.1.0`) — Desktop App Setup & Installation (Windows & Linux)

The GCS is packaged as the **OffGrid GCS** Electron desktop application in [`application/`](application/README.md) (and [`catkin_ws/src/nidar_gcs/desktop/`](catkin_ws/src/nidar_gcs/desktop/package.json)). It spawns the FastAPI backend on an ephemeral loopback port (`127.0.0.1:<port>`), serves the offline React UI, and connects directly to telemetry radios (`pymavlink`), RTSP cameras (`best.onnx`), and—on Ubuntu/ROS hosts—the ROS bridge & simulation stack.

### Option A: Windows 10 / 11 Setup & Build
*Supports Hardware Telemetry Radio (`COM*` / UDP / TCP), RTSP Camera + YOLO ONNX inference, and `GCS_MOCK=True` natively (for Gazebo/ROS simulation on Windows, use Docker via `python run.py gcs`).*

```bat
:: 1. Install Python runtime dependencies (Python 3.10+)
pip install -r application\backend\requirements-runtime.txt
pip install onnxruntime opencv-python-headless numpy

:: 2. Install Electron dependencies & launch OffGrid GCS (Node.js 20+/22+)
cd application\desktop
npm install
npm run dev

:: 3. (Optional) Build Windows installer (OffGrid GCS Setup 1.0.0.exe) -> application\dist\
npm run dist:win
```
Once built, launch `application\dist\win-unpacked\OffGrid GCS.exe` or double-click [`application/launch_gcs.bat`](application/launch_gcs.bat).

### Option B: Linux (Ubuntu 20.04 / 22.04) Setup & Build
*Supports all features natively: Simulation (`START` / `PAUSE` / `RESET`), Jetson Wi-Fi ROS bridge, Telemetry Radio MAVLink, and RTSP/ONNX Vision.*

```bash
# 1. Source ROS Noetic & Catkin workspace (required for Simulation & Jetson Wi-Fi ROS)
source /opt/ros/noetic/setup.bash
source catkin_ws/devel/setup.bash

# 2. Install Python runtime dependencies (requires Python 3.8+ and Node.js 20+/22+)
python3 -m pip install -r application/backend/requirements-runtime.txt

# 3. Launch OffGrid GCS desktop app (installs desktop npm deps automatically on first run)
./application/launch_gcs.sh

# 4. (Optional) Build Linux .AppImage & .deb installers -> application/dist/
cd application/desktop && npm install && npm run dist:linux
```

### Option C: Run Desktop App from `catkin_ws/src/nidar_gcs/desktop/` (Developer Mode)
```bash
cd catkin_ws/src/nidar_gcs/frontend && npm ci && npm run build
cd ../desktop && npm install && npm run dev
```

---

## Jetson Onboard Hardware Deployment

For physical hardware deployment on the NVIDIA Jetson Orin companion computer (`nidar_hardware`, `docker/Dockerfile.jetson`, `fc_params/`):

```bash
# On the Jetson host:
./scripts/jetson_onboard.sh bringup   # Launch hardware drivers + mission stack in nidar_onboard container
./scripts/g2_check.sh                 # Read-only Gate G2 verification (FC <-> Jetson link, rates, EKF2_EV_CTRL)

# Offline pure-logic unit tests (no ROS or hardware required):
python3 catkin_ws/src/nidar_hardware/test/test_hw_nodes.py
```

See [`catkin_ws/src/nidar_hardware/README.md`](catkin_ws/src/nidar_hardware/README.md) and [`PLANNING_DOCS/jetson_orin_hardware_implementation_guide_2026-10-23.md`](PLANNING_DOCS/jetson_orin_hardware_implementation_guide_2026-10-23.md).

---

## Repository Structure

Split into one catkin package per subsystem (see [`PLANNING_DOCS/package_split_production_ready_2026-09-11.md`](PLANNING_DOCS/package_split_production_ready_2026-09-11.md)). Every path below is loaded or executed by a live `scripts/test_takeoff.sh` or Jetson bringup run; [`catkin_ws/src/nidar_bringup/README.md`](catkin_ws/src/nidar_bringup/README.md) lists the bring-up order.

```directory
offgrid-gcs/
├── run.sh                         # Master single-command runner (Host Docker + Simulation + GCS + Checks)
├── run.py                         # Cross-platform single-command runner (Linux, WSL, macOS, Windows)
├── TASK_STATUS.md                 # Active integration & flight-readiness tracker
├── docker/
│   ├── Dockerfile                 # Ubuntu 20.04 + ROS Noetic + MAVROS + Livox-SDK + FUEL + CUDA PyTorch
│   └── Dockerfile.jetson          # Jetson Orin onboard deployment image
├── scripts/
│   ├── test_takeoff.sh            # Entry point: thin wrapper -> nidar_bringup/scripts/test_takeoff.sh
│   ├── setup_env.sh               # ROS/Gazebo/PX4 env + model & plugin paths
│   ├── docker_dev_start.sh        # Interactive Docker dev container launcher (with GPU detection)
│   ├── jetson_onboard.sh          # Jetson onboard container lifecycle & hardware bringup
│   ├── g2_check.sh                # Read-only G2 FC-to-Jetson readiness check
│   └── ...                        # dev/diagnostic tools (test_gpu_inference, pose_rig, verify_*)
├── fc_params/
│   └── nidar_fc_load.params       # Physical flight controller parameter load set
├── tools/
│   ├── flightlog/                 # flight recorder, crash watchdog, run-bundle packer
│   └── lio_replay/                # FAST-LIO & planner offline replay/scoring tools
├── catkin_ws/src/
│   ├── nidar_msgs/                # Survivor.msg, SurvivorArray.msg (message-only)
│   ├── nidar_config/              # SINGLE SOURCE OF TRUTH: mission_config.yaml, hardware.yaml,
│   │                              #   arena_grid.yaml, flight_envelope_guard.yaml + generators
│   ├── nidar_sim/                 # SIM ONLY: worlds/nidar_competition.world, models/ (arena, pad,
│   │                              #   tfmini, VLP-16), launch/nidar_sim.launch (Gazebo + PX4 + MAVROS)
│   ├── nidar_platform/            # relay_odometry.py (FAST-LIO -> EKF2), build_px4.sh
│   ├── nidar_slam/                # nidar_mapping.launch, FAST-LIO config, URDF, RViz profile
│   ├── nidar_planner/             # nidar_fuel_upstream.launch (FUEL + traj_server)
│   ├── nidar_safety/              # flight_envelope_guard.py (setpoint validation)
│   ├── nidar_mission/             # mission_manager.py (node: entry_detection_module), coverage
│   │                              #   reporter, telemetry logger
│   ├── nidar_mission_bt/          # Behavior-tree mission execution node
│   ├── nidar_perception/          # camera TF chain, survivor_detector.py, detection model weights
│   ├── nidar_map2d/               # /map_2d slicer, grid overlay + survivor tags, view_map2d.sh
│   ├── nidar_qa/                  # verify_fix_parity.sh (pre-flight gate), analyze_exploration.py
│   ├── nidar_bringup/             # test_takeoff.sh orchestrator, stop_sim.sh, hw_bringup.sh,
│   │                              #   mission_only.launch, cpu_repin_loop.sh
│   ├── nidar_hardware/            # Physical drone nodes (rangefinder, camera, TRT detector, commander)
│   ├── nidar_gcs/                 # OffGrid GCS: React UI + FastAPI backend + Electron desktop shell
│   ├── nidar_livox_sim/           # Livox simulation bridge
│   ├── FAST_LIO/                  # LiDAR-inertial SLAM; publishes /Fast_LIO/odometry
│   ├── fuel/                      # FUEL exploration planner (+ uav_simulator/Utils/quadrotor_msgs)
│   ├── ikd-Tree/                  # Incremental k-d tree used by FAST-LIO
│   ├── livox_ros_driver2/         # Livox Mid-360 ROS driver (SDK2)
│   └── velodyne_simulator/        # Gazebo VLP-16 plugin + meshes
├── application/                   # Standalone OffGrid GCS v1.1.0 desktop app bundle (Win & Linux)
├── simulation/
│   ├── *.STL                      # CAD sources for the arena, pad, camera and TFmini meshes
│   ├── PX4-Autopilot-v1.16.2/     # Default SITL tree, same firmware as the FC. Not committed: created by
│   │                              #   px4_1162_overlay/setup.sh (build_px4.sh runs it on first use)
│   ├── px4_1162_overlay/          # Our changes to upstream 1.16.2 (airframes 1025-1028, launch, IMU patch)
│   └── PX4-Autopilot-v1.14.3/     # Vendored PX4 1.14.3, kept selectable: PX4_SIM_VERSION=1.14.3
│       └── .../models/x500_vlp16/x500_vlp16.sdf   # <- the model Gazebo ACTUALLY spawns (copied into 1.16.2)
├── assets/                        # CAD & world assets
├── context/                       # System architecture & competition specs context docs
├── reports/                       # GPU offload & Jetson optimization plans
└── PLANNING_DOCS/                 # Active engineering plans; archive/ holds resolved ones
```

## Key Technical Profiles
* **PX4 version:** the simulation runs PX4 **1.16.2** by default, the FC's firmware (since 9 Nov 2026).
  `export PX4_SIM_VERSION=1.14.3` before `source scripts/setup_env.sh` selects the old tree. First use of
  1.16.2 on a fresh clone: `simulation/px4_1162_overlay/setup.sh` (downloads about 1 GB), then
  `catkin_ws/src/nidar_platform/scripts/build_px4.sh`. Migration results:
  [`PLANNING_DOCS/px4_1162_migration_benchmark_2026-11-06.md`](PLANNING_DOCS/px4_1162_migration_benchmark_2026-11-06.md).
* **EKF External Vision Fusion:** PX4 ROMFS defaults are hard-coded (`EKF2_EV_CTRL = 11`) to enable robust GPS-denied state estimation driven by `/Fast_LIO/odometry`, with `EKF2_BARO_CTRL = 1` fusing barometric height as a cross-check.
* **Exploration Safety Bounds:** Maximum exploration velocity is capped at **$0.6\text{ m/s}$** (`max_vel` in `catkin_ws/src/nidar_planner/launch/nidar_fuel_upstream.launch`, rendered from `nidar_config`), with safety clearances optimized for narrow indoor corridors and warehouse obstacles.

---

## Troubleshooting & Known Issues

### `ERROR: cannot launch node of type [fast_lio/fastlio_mapping]: fast_lio`
* **Cause:** `catkin_ws/devel/setup.bash` was deleted or unlinked by a partial package build, leaving ROS package environment variables (`ROS_PACKAGE_PATH`) unaware of `fast_lio` or other nodes.
* **Fix:** Relink the merged devel space and regenerate setup files by running a full workspace build:
  ```bash
  cd catkin_ws && catkin build
  source devel/setup.bash
  cd ~/NIDAR
  ```
* **Auto-Healing:** `./scripts/setup_env.sh` automatically detects if `catkin_ws/devel/setup.bash` is missing and triggers `catkin build` to repair workspace linking.

### `Makefile:39: *** YOU HAVE TO USE GIT TO DOWNLOAD THIS REPOSITORY. ABORTING.` (during `build_px4.sh`)
* **Cause:** `simulation/PX4-Autopilot-v1.14.3` is vendored into this repository as plain files rather than
  a git submodule, so a fresh clone has no `.git` there — but PX4's own build system requires one (both at
  its root, and inside a couple of nested paths its version-header generator checks, e.g.
  `src/modules/mavlink/mavlink`).
* **Auto-Healing:** `catkin_ws/src/nidar_platform/scripts/build_px4.sh` automatically detects and bootstraps a minimal, self-contained
  local git repo in each place PX4's build tooling needs one — no action required, this runs automatically
  on every invocation and is a no-op once already bootstrapped.
