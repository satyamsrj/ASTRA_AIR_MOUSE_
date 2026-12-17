#!/bin/bash
# Usage: run_tests.sh [1|0] [pkg...]  -- 1 = rebuild the scratch mirror from the repo and apply fixset3 (patch -p1);
# 0 = unpatched baseline mirror. No mode = reuse the mirror. Packages default: nidar_mission_bt nidar_config.
# The mirror has REAL copies of the two touched packages and symlinks to the repo for everything else; the repo is never written.
W=${W:-/tmp/claude-1000/-home-developer-NIDAR/3ebc9765-3d74-435b-95cf-44b8f8ee1368/scratchpad/work3}
S=/home/developer/nidar_analysis/fixset3_20261203
R=/home/developer/NIDAR
export PYTHONDONTWRITEBYTECODE=1
source /opt/ros/noetic/setup.bash
export PYTHONPATH=$R/catkin_ws/devel/lib/python3/dist-packages:$PYTHONPATH
MODE=$1; shift
PKGS=${@:-nidar_mission_bt nidar_config}
if [ "$MODE" = 1 ] || [ "$MODE" = 0 ]; then
  rm -rf $W; mkdir -p $W/catkin_ws/src
  for d in $R/* $R/.[a-z]*; do [ "$(basename $d)" = catkin_ws ] || ln -s $d $W/$(basename $d); done 2>/dev/null
  for d in $R/catkin_ws/* $R/catkin_ws/.[a-z]*; do [ "$(basename $d)" = src ] || ln -s $d $W/catkin_ws/$(basename $d); done 2>/dev/null
  for d in $R/catkin_ws/src/*; do ln -s $d $W/catkin_ws/src/$(basename $d); done
  for p in nidar_mission_bt nidar_config; do rm $W/catkin_ws/src/$p; cp -r $R/catkin_ws/src/$p $W/catkin_ws/src/$p; done
  find $W -name __pycache__ -prune -exec rm -rf {} + 2>/dev/null
  if [ "$MODE" = 1 ]; then (cd $W && patch -p1 --no-backup-if-mismatch < $S/1_plateau_revive/patch.diff) || exit 1; fi
fi
for p in $PKGS; do
  echo "== $p"; (cd $W/catkin_ws/src/$p && nice -n 19 bash -c 'ulimit -v 4000000; python3 -m pytest -q -p no:cacheprovider 2>&1 | tail -3')
done
