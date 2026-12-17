#!/bin/bash
# Build the onboard catkin workspace: the last step of docker/Dockerfile.jetson, and the same
# build run on a laptop to check it (any arch).
#
#   PKG_JOBS=2 MAKE_JOBS=3 build_workspace.sh <catkin_ws>
#
# Skips everything that only exists for the simulator or the GCS laptop. PKG_JOBS x MAKE_JOBS
# compilers at once: FAST-LIO and FUEL take ~1-2 GB each, so keep it at 6 on the 8 GB Orin
# (guide 5.3: -j6 per package exhausted its RAM).
set -e
WS=${1:?usage: build_workspace.sh <catkin_ws>}
source /opt/ros/noetic/setup.bash
cd "$WS"
catkin config --init --extend /opt/ros/noetic \
    --skiplist nidar_sim nidar_livox_sim velodyne_simulator velodyne_gazebo_plugins \
               velodyne_description nidar_gcs \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DCATKIN_ENABLE_TESTING=OFF > /dev/null
catkin build --no-status --summarize -p "${PKG_JOBS:-2}" -j "${MAKE_JOBS:-3}"
