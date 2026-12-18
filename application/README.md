# OffGrid GCS v1.1.0 — Standalone Desktop Application

Self-contained Electron desktop application folder for **Windows 10/11** and **Ubuntu 20.04/22.04**.

## Contents
- `desktop/` — Electron main process, preload, and `electron-builder` packaging config
- `frontend/dist/` — Prebuilt production React UI bundle (offline fonts included)
- `backend/` — FastAPI + WebSocket + MAVLink radio + YOLO ONNX vision backend (`weights/best.onnx`)
- `nidar_config/` — Arena, mission, and hardware configuration YAMLs
- `scripts/` — `gcs_ros_bridge.py` (used on Ubuntu/ROS hosts)
- `dist/` — Packaged Windows/Linux binaries & installers (generated locally; git-ignored)

## Setup & Run on Windows 10/11
1. Install backend Python runtime dependencies (Python 3.10+):
   ```bat
   pip install -r backend\requirements-runtime.txt
   pip install onnxruntime opencv-python-headless numpy
   ```
2. Install Electron dependencies and launch **OffGrid GCS**:
   ```bat
   cd desktop
   npm install
   npm run dev
   ```
   Or build a Windows installer (`dist\OffGrid GCS Setup 1.0.0.exe`) and unpacked app (`dist\win-unpacked\OffGrid GCS.exe`):
   ```bat
   cd desktop
   npm run dist:win
   ```
   Once built, double-click `launch_gcs.bat` (or `dist\win-unpacked\OffGrid GCS.exe`).

## Setup & Run on Linux (Ubuntu 20.04 / 22.04)
1. Source ROS Noetic & the Catkin workspace (for Simulation and Jetson Wi-Fi ROS):
   ```bash
   source /opt/ros/noetic/setup.bash
   source ../catkin_ws/devel/setup.bash
   ```
2. Install Python backend dependencies (requires Python 3.8+ and Node.js 20+/22+):
   ```bash
   python3 -m pip install -r backend/requirements-runtime.txt
   ```
3. Launch **OffGrid GCS** directly:
   ```bash
   ./launch_gcs.sh
   ```
   Or build `.AppImage` and `.deb` installers in `dist/`:
   ```bash
   cd desktop
   npm install
   npm run dist:linux
   ```
