#!/bin/bash
# cxx_check.sh <fix-dir>...: g++ -fsyntax-only of the fuel C++ files in each new/ tree, with that
# tree's include dirs FIRST (so new headers win over the repo's). Several fix dirs: all are searched
# in the given order (first = highest priority), so pass the combined set of fixes that touch a header.
R=/home/developer/NIDAR/catkin_ws/src/fuel/fuel_planner
INC=""
for d in "$@"; do for i in $d/new/catkin_ws/src/fuel/fuel_planner/*/include; do [ -d $i ] && INC="$INC -I$i"; done; done
INC="$INC $(for d in $R/*/include $R/utils/*/include; do echo -I$d; done) -I/usr/include/pcl-1.10 -I/usr/include/eigen3 -I/opt/ros/noetic/include -I/home/developer/NIDAR/catkin_ws/devel/include"
for d in "$@"; do for f in $(find $d/new/catkin_ws/src/fuel -name "*.cpp"); do
  echo "== $f"; g++ -std=c++14 -fsyntax-only $INC $f 2>&1 | grep -E "error|Error" | head -8; done; done
