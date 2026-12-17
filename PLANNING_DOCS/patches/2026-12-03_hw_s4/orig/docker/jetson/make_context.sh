#!/bin/bash
# Assemble the onboard image's build context from a repo checkout (scripts/jetson_onboard.sh image).
#
#   docker/jetson/make_context.sh <out_dir>
#
# <out_dir>/Dockerfile          docker/Dockerfile.jetson
# <out_dir>/nidar/catkin_ws/src  every catkin package except the GCS (its node_modules alone is
#                                ~250 MB); the simulator-only ones are copied but skipped by the
#                                build, because the config generator edits files in them
# <out_dir>/nidar/simulation/... the PX4 airframes and vehicle SDFs the generator reads and edits
# <out_dir>/nidar/tools          flight-log and LIO replay tools
# <out_dir>/nidar/build          build_workspace.sh
# <out_dir>/nidar/VERSION        the commit it was built from
set -e
OUT=${1:?usage: make_context.sh <out_dir>}
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
# Vehicle models only (identical on 1.14.3 and 1.16.2); the committed 1.14.3 tree is always present.
PX4=simulation/PX4-Autopilot-v1.14.3
MODELS=$PX4/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models
rm -rf "$OUT"
mkdir -p "$OUT/nidar/build"
cp "$REPO/docker/Dockerfile.jetson" "$OUT/Dockerfile"
cp "$REPO/docker/jetson/build_workspace.sh" "$OUT/nidar/build/"
cd "$REPO"
tar -c --exclude=nidar_gcs --exclude=__pycache__ --exclude=node_modules --exclude=.catkin_tools \
    catkin_ws/src \
    $PX4/ROMFS/px4fmu_common/init.d-posix/airframes \
    $MODELS/x500_mid360 $MODELS/x500_vlp16 $MODELS/x500_airy96 $MODELS/x500_jt128 \
    tools | tar -x -C "$OUT/nidar"
{
    git -C "$REPO" rev-parse --short HEAD 2>/dev/null || echo unknown
    [ -n "$(git -C "$REPO" status --porcelain 2>/dev/null)" ] && echo "with local changes"
    date -u +%Y-%m-%dT%H:%M:%SZ
} > "$OUT/nidar/VERSION"
du -sh "$OUT" | cut -f1
