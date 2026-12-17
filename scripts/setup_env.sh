#!/bin/bash
ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

source /opt/ros/noetic/setup.bash

if [ -f "$ROOT_DIR/catkin_ws/devel/setup.bash" ]; then
    source "$ROOT_DIR/catkin_ws/devel/setup.bash"
else
    echo "Notice: $ROOT_DIR/catkin_ws/devel/setup.bash is missing. Running 'catkin build' to relink merged devel space and generate setup environment..."
    (cd "$ROOT_DIR/catkin_ws" && catkin build)
    if [ -f "$ROOT_DIR/catkin_ws/devel/setup.bash" ]; then
        source "$ROOT_DIR/catkin_ws/devel/setup.bash"
    else
        echo "ERROR: Failed to generate $ROOT_DIR/catkin_ws/devel/setup.bash! Run 'catkin build' manually inside catkin_ws."
        exit 1
    fi
fi

export DISPLAY="${DISPLAY:-:1}"
# Gazebo rendering path. NIDAR_GAZEBO_GPU=1 (default) uses the NVIDIA GLX vendor,
# which requires the container to have been launched with `--gpus all` and
# NVIDIA_DRIVER_CAPABILITIES including 'graphics' (both handled by
# scripts/docker_dev_start.sh and docker/Dockerfile).
#
# WHY IT MATTERS. At LIBGL_ALWAYS_SOFTWARE=1 gzserver renders through llvmpipe
# and can burn 200-300% CPU on the scene alone at the 250 Hz world update rate
# in nidar_competition.world -- competing with FAST-LIO and FUEL for the same
# cores. On the RTX 3050 laptop this is the difference between a healthy 8-12
# Hz FAST-LIO and one that starves under detector+SLAM load (Phase 4 §4.2).
#
# Set NIDAR_GAZEBO_GPU=0 to fall back to software rendering (headless CI, or
# a host with a broken NVIDIA driver). If the GPU init fails at Gazebo start,
# the symptoms are `libEGL` warnings and a black gzclient window; toggle this
# back to 0 to recover.
if [ "${NIDAR_GAZEBO_GPU:-1}" = "1" ]; then
    export LIBGL_ALWAYS_SOFTWARE=0
    export __GLX_VENDOR_LIBRARY_NAME=nvidia
else
    export LIBGL_ALWAYS_SOFTWARE=1
fi
export QT_X11_NO_MITSHM=1

# Which PX4 tree the simulation uses: simulation/PX4-Autopilot-v$PX4_SIM_VERSION. Default 1.16.2, the
# real FC's firmware (since 9 Nov); PX4_SIM_VERSION=1.14.3 selects the old tree. Exported so that
# everything started from this shell (GCS, batch runs) agrees.
export PX4_SIM_VERSION="${PX4_SIM_VERSION:-1.16.2}"
PX4_TREE="$ROOT_DIR/simulation/PX4-Autopilot-v$PX4_SIM_VERSION"
if [ ! -d "$PX4_TREE" ]; then
    echo "setup_env.sh: PX4 tree not found: $PX4_TREE" >&2
    [ "$PX4_SIM_VERSION" = "1.16.2" ] && echo "  create it with simulation/px4_1162_overlay/setup.sh, or use PX4_SIM_VERSION=1.14.3" >&2
    return 1 2>/dev/null || exit 1
fi
# Drop any other PX4 tree inherited from the calling shell: the first path found would win.
_nidar_drop_px4() { printf '%s' "$1" | tr ':' '\n' | grep -v '/simulation/PX4-Autopilot-v' | paste -sd: -; }
ROS_PACKAGE_PATH="$(_nidar_drop_px4 "${ROS_PACKAGE_PATH:-}")"
GAZEBO_MODEL_PATH="$(_nidar_drop_px4 "${GAZEBO_MODEL_PATH:-}")"
GAZEBO_PLUGIN_PATH="$(_nidar_drop_px4 "${GAZEBO_PLUGIN_PATH:-}")"
LD_LIBRARY_PATH="$(_nidar_drop_px4 "${LD_LIBRARY_PATH:-}")"
unset -f _nidar_drop_px4

export ROS_PACKAGE_PATH="${ROS_PACKAGE_PATH:+$ROS_PACKAGE_PATH:}$PX4_TREE:$PX4_TREE/Tools/simulation/gazebo-classic/sitl_gazebo-classic"
export GAZEBO_MODEL_PATH="$ROOT_DIR/catkin_ws/src/nidar_sim/models:$PX4_TREE/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models:${GAZEBO_MODEL_PATH}"
export GAZEBO_PLUGIN_PATH="$ROOT_DIR/catkin_ws/devel/lib:${GAZEBO_PLUGIN_PATH}"
export LD_LIBRARY_PATH="$ROOT_DIR/catkin_ws/devel/lib:${LD_LIBRARY_PATH}"
export GAZEBO_PLUGIN_PATH="$PX4_TREE/build/px4_sitl_default/build_gazebo-classic:${GAZEBO_PLUGIN_PATH}"
export LD_LIBRARY_PATH="$PX4_TREE/build/px4_sitl_default/build_gazebo-classic:${LD_LIBRARY_PATH}"
