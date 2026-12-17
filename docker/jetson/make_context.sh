#!/bin/bash
# Assemble the onboard image's build context from a repo checkout (scripts/jetson_onboard.sh image).
#
#   docker/jetson/make_context.sh <out_dir>
#
# <out_dir>/Dockerfile          docker/Dockerfile.jetson
# <out_dir>/nidar/catkin_ws/src  every catkin package except the GCS (its node_modules alone is
#                                ~250 MB); the simulator-only ones are copied but skipped by the
#                                build, because the config generator edits files in them
# <out_dir>/nidar/simulation/... the tracked simulation/ files (px4_1162_overlay). The PX4 trees are
#                                not in git (1.14.3 removed 29 Nov, 1.16.2 never committed); the
#                                generator SKIPs their files, the onboard stack never reads them.
# <out_dir>/nidar/tools          flight-log and LIO replay tools
# <out_dir>/nidar/build          build_workspace.sh
# <out_dir>/nidar/VERSION        the commit it was built from
set -e
OUT=${1:?usage: make_context.sh <out_dir>}
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
rm -rf "$OUT"
mkdir -p "$OUT/nidar/build"
cp "$REPO/docker/Dockerfile.jetson" "$OUT/Dockerfile"
cp "$REPO/docker/jetson/build_workspace.sh" "$OUT/nidar/build/"
cd "$REPO"
tar -c --exclude=nidar_gcs --exclude=__pycache__ --exclude=node_modules --exclude=.catkin_tools \
    catkin_ws/src \
    $(git -C "$REPO" ls-files simulation/px4_1162_overlay | xargs -r -n1 dirname | sort -u) \
    tools | tar -x -C "$OUT/nidar"
{
    git -C "$REPO" rev-parse --short HEAD 2>/dev/null || echo unknown
    [ -n "$(git -C "$REPO" status --porcelain 2>/dev/null)" ] && echo "with local changes"
    date -u +%Y-%m-%dT%H:%M:%SZ
} > "$OUT/nidar/VERSION"
du -sh "$OUT" | cut -f1
