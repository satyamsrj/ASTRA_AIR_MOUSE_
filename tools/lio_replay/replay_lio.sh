#!/bin/bash
# Replay one recorded flight's FAST-LIO inputs through FAST-LIO with a parameter variant, offline.
#
#   tools/lio_replay/replay_lio.sh <lio_inputs bag(s) glob> <out_dir> [param:=value ...]
#
# Inputs come from a run recorded with RECORD_LIO_INPUTS=1 (test_takeoff.sh). Runs on its own
# ROS master (port 11411) with simulated time, so it never touches a live simulation on 11311.
# Loads the same parameters as nidar_slam/launch/nidar_mapping.launch, then applies the overrides
# (e.g. flow/consistency_gate:=false mapping/backface_reject:=true). Writes:
#   <out_dir>/odom.bag        the replayed /Fast_LIO/odometry (as /replay/odometry)
#   <out_dir>/fast_lio.log    its log ([LIODIAG], [FLOWGATE], [FLOW] ...)
#   <out_dir>/params.txt      the overrides used
set -u
BAGS="$1"; OUT="$2"; shift 2
REPO=$(cd "$(dirname "$0")/../.." && pwd)
PORT=${REPLAY_PORT:-11411}
RATE=${REPLAY_RATE:-1.0}
mkdir -p "$OUT"
source /opt/ros/noetic/setup.bash
source "$REPO/catkin_ws/devel/setup.bash"
export ROS_MASTER_URI=http://localhost:$PORT
export ROS_HOSTNAME=localhost

roscore -p "$PORT" > "$OUT/roscore.log" 2>&1 &
CORE=$!
for _ in $(seq 50); do rosparam list >/dev/null 2>&1 && break; sleep 0.2; done

rosparam set use_sim_time true
rosparam load "$REPO/catkin_ws/src/nidar_slam/config/fast_lio/nidar_sim_mid360.yaml"
rosparam set feature_extract_enable false
rosparam set point_filter_num 4
rosparam set max_iteration 3
rosparam set filter_size_surf 0.5
rosparam set filter_size_map 0.5
rosparam set cube_side_length 1000
rosparam set runtime_pos_log_enable false
rosparam set publish/scan_publish_en false
rosparam set publish/dense_publish_en false
: > "$OUT/params.txt"
for kv in "$@"; do
    k="${kv%%:=*}"; v="${kv#*:=}"
    rosparam set "$k" "$v"
    echo "$k=$v" >> "$OUT/params.txt"
done

rosrun fast_lio fastlio_mapping /Odometry:=/replay/odometry __name:=laserMapping \
    > "$OUT/fast_lio.log" 2>&1 &
LIO=$!
rosbag record -O "$OUT/odom.bag" /replay/odometry > "$OUT/record.log" 2>&1 &
REC=$!
sleep 3
# The recorded online output is renamed so it cannot be mistaken for the replay.
rosbag play --clock -q -r "$RATE" $BAGS /Fast_LIO/odometry:=/online/odometry \
    > "$OUT/play.log" 2>&1
sleep 2
kill -INT $REC 2>/dev/null; sleep 2
kill -INT $LIO 2>/dev/null
# fastlio_mapping catches SIGINT but can stay blocked in its loop without a clock; force it.
for _ in $(seq 10); do kill -0 $LIO 2>/dev/null || break; sleep 0.5; done
kill -9 $LIO 2>/dev/null
kill $CORE 2>/dev/null
wait $REC $LIO $CORE 2>/dev/null
echo "replay done -> $OUT"
