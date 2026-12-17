#!/bin/bash
# Creates simulation/PX4-Autopilot-v1.16.2: clones upstream v1.16.2 with submodules, then applies
# NIDAR's changes. The tree itself is not committed (1.1 GB of source); only this overlay is.
#
# What gets applied:
#   - files under this folder, copied over the clone at the same paths (airframes 1025-1028 and
#     their CMakeLists entry, the iris_vlp16/x500_vlp16 SITL targets, mavros_posix_sitl.launch,
#     and the IMU plugin header with the rotor-vibration hook);
#   - from the vendored 1.14.3 tree, files that are identical on both versions: the x500 vehicle
#     models, rotor_vibration.h and gazebo_imu_plugin.cpp.
#
# usage: simulation/px4_1162_overlay/setup.sh   (does nothing if the tree already exists)
set -e
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SIM="$(dirname "$HERE")"
DST="$SIM/PX4-Autopilot-v1.16.2"
SRC14="$SIM/PX4-Autopilot-v1.14.3"
GZ=Tools/simulation/gazebo-classic/sitl_gazebo-classic

if [ -d "$DST" ]; then
    echo "$DST already exists; leaving it as it is."
    exit 0
fi

git clone --depth 1 --branch v1.16.2 --recurse-submodules --shallow-submodules \
    https://github.com/PX4/PX4-Autopilot.git "$DST"

# The shallow NuttX submodule has no tags, and PX4's version-header script needs one.
(cd "$DST/platforms/nuttx/NuttX/nuttx" && git tag nuttx-11.0.0 2>/dev/null || true)

(cd "$HERE" && find . -type f ! -name setup.sh ! -name README.md -print0) |
    while IFS= read -r -d '' f; do
        mkdir -p "$DST/$(dirname "$f")"
        cp -p "$HERE/$f" "$DST/$f"
    done

for m in x500 x500_vlp16 x500_mid360 x500_airy96 x500_jt128 iris_vlp16_cam; do
    cp -rp "$SRC14/$GZ/models/$m" "$DST/$GZ/models/"
done
cp -p "$SRC14/$GZ/include/rotor_vibration.h" "$DST/$GZ/include/"
cp -p "$SRC14/$GZ/src/gazebo_imu_plugin.cpp" "$DST/$GZ/src/"

echo "PX4 1.16.2 tree ready at $DST. Build: PX4_SIM_VERSION=1.16.2 catkin_ws/src/nidar_platform/scripts/build_px4.sh"
