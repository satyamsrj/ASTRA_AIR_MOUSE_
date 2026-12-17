#!/bin/bash
# Usage: run_tests.sh [overlay]   -- overlay=1 copies every <fix>/new/ over the scratch mirror first.
# The mirror at $W holds REAL copies of the 4 touched python packages + tools, and symlinks to the
# repo for everything else (read-only: PYTHONDONTWRITEBYTECODE). The repo itself is never written.
W=${W:-/tmp/claude-1000/-home-developer-NIDAR/3ebc9765-3d74-435b-95cf-44b8f8ee1368/scratchpad/work}
S=/home/developer/nidar_analysis/fixset_20261129
R=/home/developer/NIDAR
export PYTHONDONTWRITEBYTECODE=1
source /opt/ros/noetic/setup.bash
export PYTHONPATH=$R/catkin_ws/devel/lib/python3/dist-packages:$PYTHONPATH
if [ "$1" = 1 ]; then
  for p in nidar_mission_bt nidar_config nidar_perception nidar_safety; do rm -rf $W/catkin_ws/src/$p; cp -r $R/catkin_ws/src/$p $W/catkin_ws/src/$p; done
  rm -rf $W/tools; cp -r $R/tools $W/tools
  for d in $R/catkin_ws/src/*; do [ -e $W/catkin_ws/src/$(basename $d) ] || ln -s $d $W/catkin_ws/src/$(basename $d); done
  # fuel: only exploration_manager + active_perception are real copies (C++ sources the patches touch)
  rm -rf $W/catkin_ws/src/fuel; mkdir -p $W/catkin_ws/src/fuel/fuel_planner
  for d in $R/catkin_ws/src/fuel/*; do [ $(basename $d) = fuel_planner ] || ln -s $d $W/catkin_ws/src/fuel/$(basename $d); done
  for d in $R/catkin_ws/src/fuel/fuel_planner/*; do case $(basename $d) in exploration_manager|active_perception) cp -r $d $W/catkin_ws/src/fuel/fuel_planner/;; *) ln -s $d $W/catkin_ws/src/fuel/fuel_planner/$(basename $d);; esac; done
  find $W -name __pycache__ -prune -exec rm -rf {} + 2>/dev/null
  python3 $S/apply_py_patches.py $W $(ls -d $S/[A-Z]_*/ | sed 's|/$||') || exit 1
fi
for p in nidar_safety nidar_config nidar_mission_bt nidar_perception; do
  echo "== $p"; (cd $W/catkin_ws/src/$p && python3 -m pytest -q -p no:cacheprovider 2>&1 | tail -1)
done
echo "== tools/flightlog"; (cd $W/tools/flightlog && python3 -m pytest -q -p no:cacheprovider 2>&1 | tail -1)
echo "== C++ (g++ -fsyntax-only on the patched mirror, + retire_policy_test)"
FP=$W/catkin_ws/src/fuel/fuel_planner; RP=$R/catkin_ws/src/fuel/fuel_planner
INC="-I$FP/active_perception/include -I$FP/exploration_manager/include $(for d in $RP/*/include $RP/utils/*/include; do echo -I$d; done) -I/usr/include/pcl-1.10 -I/usr/include/eigen3 -I/opt/ros/noetic/include -I$R/catkin_ws/devel/include"
for f in exploration_manager/src/fast_exploration_fsm.cpp exploration_manager/src/fast_exploration_manager.cpp exploration_manager/src/plan_home_service.cpp active_perception/src/frontier_finder.cpp; do
  n=$(g++ -std=c++14 -fsyntax-only $INC $FP/$f 2>&1 | grep -c "error"); echo "$f errors=$n"; done
(cd $FP/active_perception/test && g++ -std=c++14 -I/usr/include/eigen3 -I../include retire_policy_test.cpp -o /tmp/rp_test_run && /tmp/rp_test_run)
