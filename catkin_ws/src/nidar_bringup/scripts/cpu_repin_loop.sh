#!/bin/bash
# Periodically re-applies CPU-core pinning to the NIDAR sim/flight-control processes.
#
# A one-shot `taskset -pc <cores> <pid>` only pins the single thread it's called on, and only
# catches threads that exist at the moment it runs. gzserver in particular spawns worker threads
# continuously (physics stepping, sensor plugins, ROS transport) after startup, so a one-time pin
# gets left behind as new, unpinned threads appear -- confirmed empirically: `ps -eLo pid,psr` on a
# freshly-pinned gzserver still showed threads executing on cores well outside the target pair
# within seconds. cgroups (cpuset) would enforce this properly for a process's whole thread/child
# tree automatically, but /sys/fs/cgroup is read-only in this environment even with root, so this
# loop is the practical alternative: keep re-pinning on an interval so newly spawned threads get
# caught quickly instead of drifting indefinitely.
#
# Started in the background by test_takeoff.sh once all target processes are up; killed by the
# next test_takeoff.sh invocation's cleanup step, same as every other process it starts.

pin_all_threads() {
    local pattern="$1" cores="$2" pid tid
    for pid in $(pgrep -f "$pattern"); do
        for tid in /proc/"$pid"/task/*; do
            [ -d "$tid" ] || continue
            taskset -pc "$cores" "$(basename "$tid")" >/dev/null 2>&1
        done
    done
}

# The Jetson Orin Nano has 6 cores and no simulator (hw_bringup.sh sets CPU_LAYOUT=jetson6):
#   0-1  FAST-LIO alone (user decision: keep 0-1, although core 0 also takes all Ethernet IRQs,
#        6-8% of it, which is the LiDAR's own traffic)
#   2    the safety / flight-controller chain: ROS master, MAVROS, guard, odometry relay, flow,
#        mission tree and commander, LiDAR driver (+ livox_restamp.py monitor), rangefinder
#   3    FUEL (exploration_node, traj_server): the single planner core
#   4-5  the rest, 2026-11-02 completed: detector, camera decode, map, recorder, rosout, TF
#        publishers, path/vis relays, robot_state_publisher, trt_detector_server
# Processes not named here float over all six cores and can land on FAST-LIO's.
if [ "${CPU_LAYOUT:-laptop12}" = "jetson6" ]; then
    while true; do
        pin_all_threads "fastlio_mapping" "0,1"
        for p in rosmaster mavros_node flight_envelope_guard.py relay_odometry.py flow_velocity.py \
                 mission_bt_node.py mission_commander.py livox_ros_driver2_node livox_restamp.py \
                 rangefinder_node.py; do
            pin_all_threads "$p" "2"
        done
        pin_all_threads "exploration_node" "3"
        pin_all_threads "traj_server" "3"
        # "lib/rosout/rosout" not "rosout": the bare word is also in rosbag's /rosout_agg argument.
        # trt_detector_server.py runs on the HOST (jetson_onboard.sh bringup): from the container
        # it is visible only with a shared PID namespace, so this line may match nothing -- then
        # pin it from the host (taskset -a -pc 4,5 $(pgrep -f trt_detector_server.py)).
        for p in survivor_detector.py camera_publisher.py map_2d_slicer.py lidar_map_2d.py \
                 grid_visualizer.py coverage_reporter.py "rosbag.*record" "lib/rosout/rosout" \
                 hw_static_tf.py static_transform_publisher flight_path_publisher.py \
                 fuel_vis_relay.py robot_state_publisher "topic_tools/throttle" \
                 trt_detector_server.py; do
            pin_all_threads "$p" "4,5"
        done
        sleep 3
    done
fi

while true; do
    pin_all_threads "gzserver" "2,3"
    pin_all_threads "bin/px4" "4,5"
    pin_all_threads "mavros_node" "6,7"
    pin_all_threads "fastlio_mapping" "0,1"
    pin_all_threads "flight_envelope_guard.py" "6,7"
    pin_all_threads "relay_odometry.py" "6,7"
    pin_all_threads "flow_velocity.py" "6,7"

    # Phase 4 + Phase 5 mission-layer Python nodes. Every one of these was
    # UNPINNED before 2026-09-11 and free to schedule on FAST-LIO's cores
    # (0,1). Comparing run 20260911_103244 (before survivor_detector /
    # coverage_reporter were added) to 20260911_162727 (after Phase 5 landed):
    # plan_fail rose from 1043 to 28523 (27x), no_path from 990 to 12659, and
    # localisation p90 error blew out to 5.4 m -- classic FAST-LIO CPU
    # starvation signature ("No Effective Points!" in fast_lio.log, then
    # dead-reckoning IMU divergence). survivor_detector runs NCNN inference at
    # 5 Hz, map_2d_slicer numpy-slices a 100k-point cloud at 2 Hz, and neither
    # were being kept off FAST-LIO's cores. Cores 8..11 are otherwise idle in
    # this 12-core layout, so send the mission-layer python and the rosbag
    # recorder over there.
    pin_all_threads "exploration_node" "8,9"
    pin_all_threads "traj_server" "8,9"
    pin_all_threads "survivor_detector.py" "10,11"
    pin_all_threads "map_2d_slicer.py" "10,11"
    pin_all_threads "lidar_map_2d.py" "10,11"
    pin_all_threads "grid_visualizer.py" "10,11"
    pin_all_threads "coverage_reporter.py" "10,11"
    pin_all_threads "mission_manager.py" "6,7"
    pin_all_threads "mission_bt_node.py" "6,7"
    pin_all_threads "rosbag.*record" "10,11"

    sleep 3
done
