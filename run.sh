#!/usr/bin/env bash
# ==============================================================================
# ASTRA AIR MOUSE 2026 - Master Single-Command Project Runner
# ==============================================================================
# Single command entrypoint to build, configure, and run the autonomous drone
# exploration stack, Web GCS, and hardware verification suite.
#
# Usage:
#   ./run.sh                  # Full autonomous mission in simulation (with GUI)
#   ./run.sh headless         # Autonomous mission without Gazebo GUI
#   ./run.sh rviz             # Autonomous mission with RViz visualization
#   ./run.sh gcs              # Launch Web GCS backend + UI (http://localhost:8000)
#   ./run.sh hardware         # Run hardware unit tests / Jetson G2 check
#   ./run.sh build            # Build PX4 SITL & ROS workspace only
#   ./run.sh clean            # Stop all simulation / ROS / PX4 / Gazebo processes
#   ./run.sh help             # Show this help guide
# ==============================================================================
set -e

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
IMAGE_NAME="ros-noetic-workspace"
CONTAINER_NAME="ros_workspace"
PX4_SIM_VERSION="${PX4_SIM_VERSION:-1.16.2}"

print_header() {
    echo "================================================================================"
    echo "       ASTRA AIR MOUSE 2026 — MASTER AUTONOMOUS DRONE RUNNER"
    echo "================================================================================"
}

print_help() {
    print_header
    cat << EOF
Usage: ./run.sh [COMMAND / OPTION]

Commands:
  (no args)             Auto-build & run full autonomous flight mission in Gazebo SITL
  sim, --sim            Run full autonomous flight mission with Gazebo GUI (default)
  headless, --headless  Run full simulation headlessly (no Gazebo GUI, saves CPU)
  rviz, --rviz          Run simulation with RViz 3D point cloud & trajectory visualization
  gcs, --gcs            Launch Web GCS backend & UI on http://localhost:8000
  hardware, --hardware  Run hardware checks (Jetson G2 check if onboard, else unit tests)
  g2, --g2              Run Jetson/FC G2 hardware readiness check (scripts/g2_check.sh)
  build, --build-only   Compile PX4 SITL target & Catkin workspace without launching
  clean, --clean        Stop all simulation, Gazebo, PX4, FAST-LIO, and FUEL processes
  help, -h, --help      Display this help reference

Examples:
  ./run.sh                     # Launch complete end-to-end mission
  ./run.sh headless            # Run headlessly on low-resource machines / CI
  ./run.sh gcs                 # Open Web GCS UI at http://localhost:8000
  ./run.sh --hardware          # Verify hardware nodes / Jetson G2 readiness
EOF
}

# ------------------------------------------------------------------------------
# 1. Strip internal container marker if present, then handle Help / Hardware / Clean
# ------------------------------------------------------------------------------
if [ "${1:-}" = "--internal" ]; then
    shift
fi

FIRST_ARG="${1:-}"

if [ "$FIRST_ARG" = "help" ] || [ "$FIRST_ARG" = "--help" ] || [ "$FIRST_ARG" = "-h" ]; then
    print_help
    exit 0
fi

if [ "$FIRST_ARG" = "g2" ] || [ "$FIRST_ARG" = "--g2" ]; then
    shift || true
    exec "$REPO_ROOT/scripts/g2_check.sh" "$@"
fi

if [ "$FIRST_ARG" = "hardware" ] || [ "$FIRST_ARG" = "--hardware" ] || [ "$FIRST_ARG" = "-hw" ]; then
    shift || true
    print_header
    if command -v docker >/dev/null 2>&1 && [ "$(docker inspect -f '{{.State.Running}}' "${CONTAINER:-nidar_onboard}" 2>/dev/null)" = "true" ]; then
        echo "[*] Active Jetson container detected — running G2 readiness check..."
        exec "$REPO_ROOT/scripts/g2_check.sh" "$@"
    else
        echo "[*] Running nidar_hardware & nidar_config unit tests..."
        if command -v python3 >/dev/null 2>&1; then
            PY_CMD="python3"
        else
            PY_CMD="python"
        fi
        "$PY_CMD" "$REPO_ROOT/catkin_ws/src/nidar_hardware/test/test_hw_nodes.py" "$@"
        if [ -f "$REPO_ROOT/catkin_ws/src/nidar_qa/scripts/verify_fix_parity.sh" ]; then
            echo ""
            echo "[*] Running pre-flight parity gate (verify_fix_parity.sh)..."
            bash "$REPO_ROOT/catkin_ws/src/nidar_qa/scripts/verify_fix_parity.sh"
        fi
        exit 0
    fi
fi

if [ "$FIRST_ARG" = "clean" ] || [ "$FIRST_ARG" = "--clean" ]; then
    print_header
    echo "[*] Stopping simulation, ROS, Gazebo, PX4, FAST-LIO, and FUEL processes..."
    if [ -x "$REPO_ROOT/catkin_ws/src/nidar_bringup/scripts/stop_sim.sh" ]; then
        bash "$REPO_ROOT/catkin_ws/src/nidar_bringup/scripts/stop_sim.sh"
    else
        killall -9 rosmaster rosout roslaunch gzserver gzclient px4 mavros_node rostopic rviz 2>/dev/null || true
        pkill -f flight_envelope_guard.py 2>/dev/null || true
        pkill -f relay_odometry.py 2>/dev/null || true
        pkill -f exploration_node 2>/dev/null || true
        pkill -f traj_server 2>/dev/null || true
        pkill -f fast_lio 2>/dev/null || true
        pkill -f FAST_LIO 2>/dev/null || true
    fi
    echo "[OK] All background simulator and node processes terminated."
    exit 0
fi

# ------------------------------------------------------------------------------
# 2. Parse Simulation / GCS Options
# ------------------------------------------------------------------------------
GUI_ARG="true"
RVIZ_ARG="0"
BUILD_ONLY=0
RUN_GCS=0

while [ $# -gt 0 ]; do
    case "$1" in
        --internal)
            shift
            ;;
        sim|--sim)
            GUI_ARG="true"
            shift
            ;;
        headless|--headless)
            GUI_ARG="false"
            shift
            ;;
        rviz|--rviz)
            RVIZ_ARG="1"
            shift
            ;;
        gcs|--gcs)
            RUN_GCS=1
            shift
            ;;
        build|--build-only)
            BUILD_ONLY=1
            shift
            ;;
        *)
            break
            ;;
    esac
done

# ------------------------------------------------------------------------------
# 3. Detect Container vs Host Environment
# ------------------------------------------------------------------------------
IS_INSIDE_CONTAINER=false
if [ -f "/.dockerenv" ] || [ -f "/ros_entrypoint.sh" ] || [ "$HOSTNAME" = "ros_workspace" ] || [ "${ASTRA_IN_DOCKER:-0}" = "1" ]; then
    IS_INSIDE_CONTAINER=true
fi

# ------------------------------------------------------------------------------
# 4. Container Execution Path (Auto-Build & Launch)
# ------------------------------------------------------------------------------
if [ "$IS_INSIDE_CONTAINER" = "true" ] || { [ -f "/opt/ros/noetic/setup.bash" ] && ! command -v docker >/dev/null 2>&1; }; then
    print_header
    echo "[1/3] Checking environment & build targets inside ROS environment..."

    if [ -f "/opt/ros/noetic/setup.bash" ]; then
        source /opt/ros/noetic/setup.bash
    fi

    # Auto-Build 1: PX4 SITL target (default PX4 1.16.2 via nidar_platform)
    PX4_BUILD_DIR="$REPO_ROOT/simulation/PX4-Autopilot-v${PX4_SIM_VERSION}/build/px4_sitl_default"
    if [ "$RUN_GCS" = "0" ] && [ ! -d "$PX4_BUILD_DIR" ]; then
        echo "Notice: PX4 v${PX4_SIM_VERSION} SITL build artifacts missing. Compiling via nidar_platform/scripts/build_px4.sh..."
        "$REPO_ROOT/catkin_ws/src/nidar_platform/scripts/build_px4.sh"
    elif [ "$RUN_GCS" = "0" ]; then
        echo "PX4 v${PX4_SIM_VERSION} SITL target is compiled and ready."
    fi

    # Auto-Build 2: ROS Catkin Workspace
    CATKIN_SETUP="$REPO_ROOT/catkin_ws/devel/setup.bash"
    if [ ! -f "$CATKIN_SETUP" ]; then
        echo "Notice: Catkin devel setup missing. Compiling ROS workspace (catkin build)..."
        (cd "$REPO_ROOT/catkin_ws" && catkin build)
    else
        echo "Catkin workspace packages are compiled and linked."
    fi

    if [ "$BUILD_ONLY" = "1" ]; then
        echo "[OK] Build complete. (--build-only specified)"
        exit 0
    fi

    if [ "$RUN_GCS" = "1" ]; then
        echo "[2/3] Launching NIDAR Web GCS on http://localhost:8000..."
        exec "$REPO_ROOT/catkin_ws/src/nidar_gcs/scripts/start_gcs.sh" "$@"
    fi

    echo "[2/3] Sourcing simulation workspace paths..."
    source "$REPO_ROOT/scripts/setup_env.sh"

    echo "[3/3] Launching automated autonomous flight mission..."
    echo "       Mode: GUI=${GUI_ARG}, RVIZ=${RVIZ_ARG}, PX4=${PX4_SIM_VERSION}"
    export RVIZ="$RVIZ_ARG"
    exec "$REPO_ROOT/scripts/test_takeoff.sh" "$GUI_ARG" "$@"
fi

# ------------------------------------------------------------------------------
# 5. Host Execution Path (Host Docker Management)
# ------------------------------------------------------------------------------
print_header

if ! command -v docker >/dev/null 2>&1; then
    echo "[ERROR] Docker is not installed or not available in PATH on this host."
    echo ""
    echo "The ASTRA autonomous flight simulation requires Docker with ROS Noetic."
    echo "Please install Docker Engine or Docker Desktop: https://docs.docker.com/get-docker/"
    echo ""
    echo "Alternatively, to run offline hardware node unit tests on this machine:"
    echo "  ./run.sh --hardware"
    echo "  python3 catkin_ws/src/nidar_hardware/test/test_hw_nodes.py"
    exit 1
fi

echo "[1/3] Configuring host X11 display & GPU access..."
if command -v xhost >/dev/null 2>&1; then
    xhost +local:docker 2>/dev/null || true
else
    echo "Notice: xhost not found. X11 GUI forwarding will use current DISPLAY (${DISPLAY:-:0})."
fi

GPU_ARGS=()
if command -v nvidia-smi >/dev/null 2>&1 && docker info 2>/dev/null | grep -qi nvidia; then
    echo "NVIDIA runtime detected. Container will launch with --gpus all."
    GPU_ARGS=(--gpus all)
else
    echo "Notice: NVIDIA Container Toolkit not detected; launching without --gpus all."
fi

echo "[2/3] Checking Docker simulation image ($IMAGE_NAME)..."
if ! docker image inspect "$IMAGE_NAME" >/dev/null 2>&1; then
    echo "Image '$IMAGE_NAME' not found locally. Building from $REPO_ROOT/docker/Dockerfile..."
    docker build -t "$IMAGE_NAME" -f "$REPO_ROOT/docker/Dockerfile" "$REPO_ROOT/docker"
else
    echo "Image '$IMAGE_NAME' is ready."
fi

INTERNAL_CMD="./run.sh --internal"
if [ "$GUI_ARG" = "false" ]; then
    INTERNAL_CMD="$INTERNAL_CMD headless"
fi
if [ "$RVIZ_ARG" = "1" ]; then
    INTERNAL_CMD="$INTERNAL_CMD rviz"
fi
if [ "$RUN_GCS" = "1" ]; then
    INTERNAL_CMD="$INTERNAL_CMD gcs"
fi
if [ "$BUILD_ONLY" = "1" ]; then
    INTERNAL_CMD="$INTERNAL_CMD build"
fi
for extra_arg in "$@"; do
    INTERNAL_CMD="$INTERNAL_CMD $extra_arg"
done

echo "[3/3] Executing single-command pipeline in container ($CONTAINER_NAME)..."
if docker container inspect "$CONTAINER_NAME" >/dev/null 2>&1; then
    IS_RUNNING=$(docker inspect -f '{{.State.Running}}' "$CONTAINER_NAME" 2>/dev/null || echo "false")
    if [ "$IS_RUNNING" = "true" ]; then
        echo "Attaching to active container '$CONTAINER_NAME'..."
        exec docker exec -it "$CONTAINER_NAME" /bin/bash -c "cd /home/developer/NIDAR && $INTERNAL_CMD"
    else
        echo "Starting existing container '$CONTAINER_NAME'..."
        docker start "$CONTAINER_NAME" >/dev/null
        exec docker exec -it "$CONTAINER_NAME" /bin/bash -c "cd /home/developer/NIDAR && $INTERNAL_CMD"
    fi
else
    echo "Creating persistent container '$CONTAINER_NAME' and starting run..."
    exec docker run -it \
        --net=host \
        "${GPU_ARGS[@]}" \
        --name "$CONTAINER_NAME" \
        --ipc=host \
        --privileged \
        -e DISPLAY="${DISPLAY:-:0}" \
        -e LIBGL_ALWAYS_SOFTWARE=0 \
        -e QT_X11_NO_MITSHM=1 \
        -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
        -v "$REPO_ROOT:/home/developer/NIDAR" \
        -w /home/developer/NIDAR \
        "$IMAGE_NAME" /bin/bash -c "cd /home/developer/NIDAR && $INTERNAL_CMD"
fi
