#!/bin/bash
# Usage: run_tests.sh [overlay]   -- overlay=1 rebuilds the scratch mirror from the repo and applies the 3 patches in order.
# The mirror ($W) has REAL copies of nidar_mission_bt and nidar_config and symlinks to the repo for everything else.
# The repo itself is never written (PYTHONDONTWRITEBYTECODE).
W=${W:-/tmp/claude-1000/-home-developer-NIDAR/3ebc9765-3d74-435b-95cf-44b8f8ee1368/scratchpad/work2}
S=/home/developer/nidar_analysis/fixset2_20261129
R=/home/developer/NIDAR
export PYTHONDONTWRITEBYTECODE=1
source /opt/ros/noetic/setup.bash
export PYTHONPATH=$R/catkin_ws/devel/lib/python3/dist-packages:$PYTHONPATH
if [ "$1" = 1 ] || [ "$1" = 0 ]; then   # 0 = unpatched baseline mirror
  rm -rf $W; mkdir -p $W/catkin_ws/src
  for d in $R/* $R/.[a-z]*; do [ "$(basename $d)" = catkin_ws ] || ln -s $d $W/$(basename $d); done 2>/dev/null
  for d in $R/catkin_ws/* $R/catkin_ws/.[a-z]*; do [ "$(basename $d)" = src ] || ln -s $d $W/catkin_ws/$(basename $d); done 2>/dev/null
  for d in $R/catkin_ws/src/*; do ln -s $d $W/catkin_ws/src/$(basename $d); done
  for p in nidar_mission_bt nidar_config; do rm $W/catkin_ws/src/$p; cp -r $R/catkin_ws/src/$p $W/catkin_ws/src/$p; done
  find $W -name __pycache__ -prune -exec rm -rf {} + 2>/dev/null
  if [ "$1" = 1 ]; then python3 $S/apply_py_patches.py $W $S/1_held_corner $S/2_stuck_displacement $S/3_timeout_policy || exit 1; fi
fi
for p in nidar_mission_bt nidar_config; do
  echo "== $p"; (cd $W/catkin_ws/src/$p && python3 -m pytest -q -p no:cacheprovider 2>&1 | tail -3)
done
