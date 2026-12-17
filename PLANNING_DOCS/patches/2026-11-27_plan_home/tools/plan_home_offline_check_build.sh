W=/home/developer/NIDAR/catkin_ws; S=$W/src/fuel/fuel_planner
g++ -g -O2 -std=c++14 check.cpp $S/exploration_manager/src/plan_home_service.cpp -o check \
 -I$S/exploration_manager/include -I$S/plan_env/include -I$S/path_searching/include -I/opt/ros/noetic/include -I/usr/include/eigen3 -I/usr/include/pcl-1.10 \
 -L$W/devel/.private/plan_env/lib -L$W/devel/.private/path_searching/lib -L/opt/ros/noetic/lib -lpath_searching -lplan_env -lroscpp -lrosconsole -lroscpp_serialization -lrostime -lxmlrpcpp -lcpp_common -lboost_system -Wl,-rpath,$W/devel/.private/plan_env/lib:$W/devel/.private/path_searching/lib:/opt/ros/noetic/lib 2>&1 | grep error
source /opt/ros/noetic/setup.bash; export ROS_MASTER_URI=http://localhost:11399 ROS_HOME=$PWD/roshome; timeout 200 catchsegv ./check > run.log 2>&1; grep -v "^origin\|^map size" run.log | grep -E "done|svc|poses|Backtrace|plan_home|^  [0-9-]|\[|lib" | head -70
