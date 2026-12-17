#!/bin/bash
# Bring up the NIDAR stack on the REAL drone (inside the onboard container on the Jetson;
# scripts/jetson_onboard.sh bringup runs it).
#
#   hw_bringup.sh                     full stack
#   CAMERA=0 hw_bringup.sh            without camera and detector
#   LIDAR=0 hw_bringup.sh             bench: FC link, rangefinder and flow only
#   SKIP_PARAM_CHECK=1 hw_bringup.sh  do not stop when the FC's parameters differ from
#                                     config/generated/nidar_fc_load.params (bench work only)
#
# The hardware counterpart of test_takeoff.sh: the same stack in the same order with the same
# readiness waits, the physical sensors in place of Gazebo -- and it NEVER ARMS. When everything
# is up it reports READY; the operator then runs `scripts/jetson_onboard.sh takeoff` (or calls
# /nidar/cmd/takeoff), and mission_commander.py checks the stack once more, arms and hands the
# vehicle to the mission tree.
#
# Settings: nidar_config/config/hardware.yaml and mission_config.yaml (regenerated at every start).
# Logs: logs/hw/<run>/ (one file per process) and rosbags of the mission and the raw sensors.
# Ctrl-C (or hw_stop.sh) stops the stack. If the drone is flying, PX4's offboard-loss failsafe
# lands it (COM_OBL_RC_ACT): stop it on the ground.
set -u
ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../../.." && pwd)"
SRC="$ROOT_DIR/catkin_ws/src"
CFG_DIR="$SRC/nidar_config/config"
HW_CFG="$CFG_DIR/hardware.yaml"
RUN_ID="$(date +%Y%m%d_%H%M%S)"
LOG_DIR="$ROOT_DIR/logs/hw/$RUN_ID"
mkdir -p "$LOG_DIR"
PIDS=()

say()  { echo "[hw_bringup] $*"; }
die()  { echo "[hw_bringup] ERROR: $*" >&2; cleanup; exit 1; }
hw()   { python3 -c "
import yaml
c = yaml.safe_load(open('$HW_CFG'))['hardware']
v = $1
print('' if v is None else (str(v).lower() if isinstance(v, bool) else v))"; }

cleanup() {
    trap - INT TERM
    if [ ${#PIDS[@]} -gt 0 ]; then
        say "stopping the stack (logs: $LOG_DIR)"
        for pid in ${BAG_PIDS:-}; do kill -INT "$pid" 2>/dev/null; done
        sleep 2
        for pid in "${PIDS[@]}"; do kill -INT "$pid" 2>/dev/null; done
        sleep 3
        for pid in "${PIDS[@]}"; do kill -9 "$pid" 2>/dev/null; done
    fi
}
trap 'cleanup; exit 130' INT TERM

start() {  # start <logname> <command...>
    local name=$1; shift
    "$@" > "$LOG_DIR/$name.log" 2>&1 &
    PIDS+=($!)
    say "started $name (pid $!) -> logs/hw/$RUN_ID/$name.log"
}

wait_topic() {  # wait_topic <topic> <timeout_s> <what>
    say "waiting for $3 ($1, up to $2 s)..."
    timeout "$2" rostopic echo -n 1 "$1" > /dev/null 2>&1 || die "$3 not publishing on $1 (see $LOG_DIR)"
    say "  $1 OK"
}

# ── 0. configuration ────────────────────────────────────────────────────────────────────────
source /opt/ros/noetic/setup.bash
source "$ROOT_DIR/catkin_ws/devel/setup.bash" || die "catkin_ws is not built"
[ -f "$HW_CFG" ] || die "missing $HW_CFG"
python3 "$SRC/nidar_config/scripts/apply_hardware_config.py" > "$LOG_DIR/config.log" 2>&1 \
    || die "hardware.yaml / mission_config.yaml rejected:
$(grep -E 'ERROR|WARNING|failed' "$LOG_DIR/config.log")"
grep -q '\[WROTE\]' "$LOG_DIR/config.log" && say "generated files changed (see $LOG_DIR/config.log):
$(grep '\[WROTE\]' "$LOG_DIR/config.log")
  If nidar_fc_load.params or extras.txt changed, load them on the FC and reboot it before flying."
FCU_URL=$(hw "c['fcu']['url']")
GCS_URL=$(hw "c['fcu'].get('gcs_url') or ''")
JETSON_IP=$(hw "c['network']['jetson_ip']")
LIDAR_IP=$(hw "c['lidar']['lidar_ip']")
TIME_SYNC=$(hw "c['lidar'].get('time_sync', 'auto')")
CAM_ENABLED=$(hw "bool(c['camera'].get('enabled', True))")
CAM_SOURCE=$(hw "c['camera']['source']")
MODEL=$(hw "c['perception']['model']")
[ "${MODEL:0:1}" = "/" ] || MODEL="$ROOT_DIR/$MODEL"
FLOW_ENABLED=$(python3 -c "import yaml; print(str(yaml.safe_load(open('$CFG_DIR/mission_config.yaml'))['nidar']['flow_sensor'].get('enabled', True)).lower())")
LIDAR_ARG=true; [ "${LIDAR:-1}" = "0" ] && LIDAR_ARG=false
[ "${CAMERA:-1}" = "0" ] && CAM_ENABLED=false
# The real airframe's vehicle profile (hardware.yaml vehicle_profile, 3 Dec 2026): FAST-LIO URDF/TF,
# guard overlay, FUEL launch and the merged mission config, as test_takeoff.sh does for a profile
# in simulation. "" = the x500_mid360 files (the behaviour before 3 Dec).
VEHICLE=$(hw "c.get('vehicle_profile') or ''")
MISSION_CFG="$CFG_DIR/mission_config.yaml"; GUARD_OVERLAY=""; FUEL_LAUNCH_FILE=nidar_fuel_upstream.launch
MAPPING_PROFILE_ARGS=""
if [ -n "$VEHICLE" ]; then
    MISSION_CFG="$LOG_DIR/mission_config_${VEHICLE}.yaml"
    python3 "$SRC/nidar_config/scripts/apply_mission_config.py" --emit-profile-config "$VEHICLE" "$MISSION_CFG" \
        > "$LOG_DIR/profile.log" 2>&1 || die "vehicle profile $VEHICLE: no merged mission config (see $LOG_DIR/profile.log)"
    GUARD_OVERLAY="$CFG_DIR/flight_envelope_guard_${VEHICLE}.yaml"
    FUEL_LAUNCH_FILE="nidar_fuel_upstream_${VEHICLE}.launch"
    for f in "$GUARD_OVERLAY" "$SRC/nidar_bringup/launch/$FUEL_LAUNCH_FILE" \
             "$SRC/nidar_slam/config/${VEHICLE}.urdf" "$SRC/nidar_slam/config/fast_lio/nidar_sim_${VEHICLE}.yaml"; do
        [ -f "$f" ] || die "vehicle profile $VEHICLE: $f missing (apply_mission_config.py)"
    done
    MAPPING_PROFILE_ARGS="mission_config:=$MISSION_CFG guard_overlay:=$GUARD_OVERLAY"
else
    VEHICLE=x500_mid360
fi

say "run $RUN_ID  vehicle=$VEHICLE  fcu=$FCU_URL  gcs_url=${GCS_URL:-none}  lidar=$LIDAR_ARG($LIDAR_IP, sync=$TIME_SYNC)  camera=$CAM_ENABLED($CAM_SOURCE)  flow=$FLOW_ENABLED"

# ── 1. checks before anything starts ───────────────────────────────────────────────────────
FCU_DEV=${FCU_URL%%:*}
if [ "${FCU_DEV:0:5}" = "/dev/" ]; then
    [ -e "$FCU_DEV" ] || die "flight controller port $FCU_DEV does not exist (ls -l /dev/ttyTHS* /dev/ttyACM*)"
    [ -r "$FCU_DEV" ] && [ -w "$FCU_DEV" ] || die "no permission on $FCU_DEV (dialout group, or the container's --privileged)"
fi
if [ "$LIDAR_ARG" = "true" ]; then
    ping -c 2 -W 1 "$LIDAR_IP" > /dev/null 2>&1 \
        || die "Mid-360 at $LIDAR_IP does not answer ping: power, cable, and the Jetson's eth0 address $(hw "c['lidar']['host_ip']") (guide 4, 8.2)"
fi
if [ "$CAM_ENABLED" = "true" ]; then
    CAM_HOST=$(echo "$CAM_SOURCE" | sed -n 's#^rtsp://\([^:/]*\).*#\1#p')
    [ -z "$CAM_HOST" ] || ping -c 2 -W 1 "$CAM_HOST" > /dev/null 2>&1 \
        || die "camera $CAM_HOST does not answer ping (guide 4, 11.2), or run with CAMERA=0"
    if [ "$(hw "c['perception'].get('device', 'cpu')")" = "trt" ]; then
        [ -S /dev/shm/nidar_trt_detector.sock ] \
            || die "perception.device is trt but trt_detector_server.py is not serving: start the stack with scripts/jetson_onboard.sh bringup"
    else
        [ -e "$MODEL" ] || die "detector model $MODEL not found (hardware.yaml perception.model)"
    fi
fi

# ── 2. ROS master ───────────────────────────────────────────────────────────────────────────
# Advertise the Jetson's GCS-network address so the laptop's ROS link can reach every node.
if ip -4 addr 2>/dev/null | grep -q " $JETSON_IP/"; then
    export ROS_IP="$JETSON_IP"
else
    say "WARNING: $JETSON_IP (hardware.yaml network.jetson_ip) is not on any interface; the GCS ROS link will not reach this Jetson"
fi
export ROS_MASTER_URI=http://localhost:11311
unset ROS_HOSTNAME
if ! rosnode list > /dev/null 2>&1; then
    start roscore roscore
    for _ in $(seq 1 30); do rosnode list > /dev/null 2>&1 && break; sleep 0.5; done
fi
rosparam set /use_sim_time false

# ── 3. drivers: MAVROS, LiDAR, rangefinder, camera, static TF ─────────────────────────────────
start drivers roslaunch nidar_hardware hw_drivers.launch fcu_url:="$FCU_URL" gcs_url:="$GCS_URL" \
    lidar:="$LIDAR_ARG" time_sync:="$TIME_SYNC" camera:="$CAM_ENABLED"
DRIVERS_PID=${PIDS[-1]}
say "waiting for MAVROS to connect to PX4..."
for i in $(seq 1 60); do
    timeout 3 rostopic echo -n 1 /mavros/state 2>/dev/null | grep -q "connected: True" && break
    [ "$i" = 60 ] && die "MAVROS never connected to PX4 on $FCU_URL (MAV_1_CONFIG = hardware.yaml fcu.jetson_port, and that port's SER_TELn_BAUD = the baud? TX/RX crossed? FC rebooted after setting them?)"
    sleep 1
done
say "  MAVROS connected"
# Only the load set: failsafe, RC, battery, geofence, radio ports, lens positions and hover thrust
# are the team's (set by hand on the FC) and not compared.
say "reading the FC's parameters back against config/generated/nidar_fc_load.params..."
if ! python3 "$SRC/nidar_config/scripts/apply_hardware_config.py" --verify-fc > "$LOG_DIR/fc_params.log" 2>&1; then
    if [ "${SKIP_PARAM_CHECK:-0}" = "1" ]; then
        say "WARNING: FC parameters differ (SKIP_PARAM_CHECK=1):"; tail -n 60 "$LOG_DIR/fc_params.log"
    else
        die "the FC's parameters differ from config/generated/nidar_fc_load.params:
$(tail -n 60 "$LOG_DIR/fc_params.log")
  fix: QGC -> Parameters -> Tools -> Load from file (that file), reboot the FC (guide 7.4)"
    fi
fi
wait_topic /tfmini/range 20 "TFmini rangefinder (via PX4; on the pad it must read above 0.1 m)"
[ "$FLOW_ENABLED" = "true" ] && wait_topic /mavros/px4flow/raw/optical_flow_rad 20 "optical flow (via PX4)"
if [ "$LIDAR_ARG" != "true" ]; then
    say "LIDAR=0: drivers only (bench mode). Ctrl-C to stop."
    wait "$DRIVERS_PID"; cleanup; exit 0
fi
wait_topic /livox/imu 30 "Mid-360 IMU (time_sync $TIME_SYNC)"
wait_topic /livox/lidar 30 "Mid-360 scans (time_sync $TIME_SYNC)"
if [ "$TIME_SYNC" = "none" ]; then
    # Nothing shifts the sensor stamps in this mode (2026-11-02): a Mid-360 clock far from ROS
    # time would put the flow match and PX4's vision delay off, so stop here instead of in the air.
    say "checking the Mid-360 clock against ROS time (/nidar/livox/status)..."
    # One IMU sample stamped ahead would fail a single reading: stop on three False in a row.
    CLOCK_OK=""; N_FALSE=0
    for _ in $(seq 1 15); do
        # rospy, not `rostopic echo`: YAML folds a string this long over several lines.
        CLOCK_OK=$(python3 -c "
import json, rospy
from std_msgs.msg import String
rospy.init_node('hw_clock_check', anonymous=True)
print(json.loads(rospy.wait_for_message('/nidar/livox/status', String, timeout=3).data).get('clock_ok'))" 2>/dev/null)
        [ "$CLOCK_OK" = "True" ] && break
        if [ "$CLOCK_OK" = "False" ]; then N_FALSE=$((N_FALSE + 1)); [ "$N_FALSE" -ge 3 ] && break
        else N_FALSE=0; fi
        sleep 1
    done
    [ "$CLOCK_OK" = "True" ] \
        || die "Mid-360 clock check failed (clock_ok=${CLOCK_OK:-none}): the sensor stamps are > 0.1 s from ROS time or livox_restamp is not reporting. Set lidar.time_sync: restamp in hardware.yaml, or fix the clock sync (see $LOG_DIR/drivers.log)"
    say "  Mid-360 clock within 0.1 s of ROS time"
fi
[ "$CAM_ENABLED" = "true" ] && wait_topic /camera/camera_info 30 "camera"

# ── 4. localisation: FAST-LIO (+ flow aid) -> PX4 EKF2 ───────────────────────────────────────
# lio_config_override: the hardware FAST-LIO config (same 20 deg tilt as the simulation's, unused
# publishers off, mount marked MEASURE). apply_hardware_config.py checked it against the sim's.
start fast_lio roslaunch nidar_slam nidar_mapping.launch rviz:=false vehicle:="$VEHICLE" \
    lio_config_override:=nidar_hw_mid360.yaml $MAPPING_PROFILE_ARGS
wait_topic /Fast_LIO/odometry 60 "FAST-LIO odometry"
start relay_odometry "$SRC/nidar_platform/scripts/relay_odometry.py"
say "waiting for PX4 to take the vision pose (EKF2 local position)..."
wait_topic /mavros/local_position/pose 60 "PX4 local position (EKF2_EV_CTRL 11? EKF2_HGT_REF 3?)"

# ── 5. safety, planner, mission layer ────────────────────────────────────────────────────────
rosparam load "$CFG_DIR/flight_envelope_guard.yaml" /
# the profile's guard keys (body offset, reach centre, z band) go on top again: the line above
# would otherwise put the x500 values back after nidar_mapping.launch loaded the overlay
[ -n "$GUARD_OVERLAY" ] && rosparam load "$GUARD_OVERLAY" /
# the guard's per-command CSV: its default is the laptop's /home/developer/NIDAR/logs (3 Dec: the
# guard died with PermissionError on the Jetson). Into this run's log folder instead.
rosparam set /flight_envelope_guard/diag_log_dir "$LOG_DIR"
start guard "$SRC/nidar_safety/scripts/flight_envelope_guard.py"
wait_topic /mavros/setpoint_raw/local 20 "flight envelope guard setpoints"
# map x/y size and origin come from the launch defaults that apply_mission_config.py derives from
# the arena + pad (27 Nov 2026); only the height is a hardware choice.
start fuel roslaunch nidar_bringup "$FUEL_LAUNCH_FILE" \
    map_size_z:="$(hw "c['fuel_map']['z']")"
sleep 5
start mission roslaunch nidar_hardware hw_mission.launch camera:="$CAM_ENABLED" model_path:="$MODEL" \
    mission_config:="$MISSION_CFG" \
    device:="$(hw "c['perception'].get('device', 'cpu')")" \
    rotate_180:="$(hw "bool(c['camera'].get('rotate_180', False))")" \
    detect_hz:="$(hw "c['perception'].get('detect_hz', 3.0)")"
wait_topic /edm/mission_state 30 "mission tree"
wait_topic /nidar/onboard/status 20 "mission commander"
start cpu_repin env CPU_LAYOUT=jetson6 "$SRC/nidar_bringup/scripts/cpu_repin_loop.sh"

# ── 6. recording ──────────────────────────────────────────────────────────────────────────────
BAG_PIDS=""
rosbag record --lz4 --split --size=500 -O "$LOG_DIR/mission" \
    /map_2d /grid_markers /survivor_tags /survivors /survivor_detector/detections /tf_static \
    /edm/mission_state /mission/bt_phase /mission/bt_status /mission/vision_cut /mission/landing \
    /mavros/state /mavros/local_position/pose /mavros/vision_pose/pose /Fast_LIO/odometry \
    /Fast_LIO/match_frac /localization/healthy /localization/ev_ctrl /sdf_map/coverage \
    /flight_envelope_guard/status /nidar/onboard/status /nidar/livox/status /rosout_agg \
    > "$LOG_DIR/rosbag_mission.log" 2>&1 &
BAG_PIDS="$!"; PIDS+=("$!")
if [ "$(hw "bool(c['recording'].get('raw_sensors', True))")" = "true" ]; then
    # FAST-LIO's inputs, replayable offline with tools/lio_replay (guide 6.1 item 6), ~4 MB/s.
    CAM_TOPICS=""
    CAM_HZ=$(hw "c['recording'].get('camera_hz', 0)")
    if [ "$CAM_ENABLED" = "true" ] && [ "$CAM_HZ" != "0" ]; then
        start throttle rosrun topic_tools throttle messages /nidar/gcs/camera/compressed "$CAM_HZ" \
            /camera/throttled/compressed
        CAM_TOPICS=/camera/throttled/compressed
    fi
    rosbag record --lz4 --split --size=2048 -O "$LOG_DIR/raw_sensors" \
        /livox/lidar /livox/imu /flow/velocity /tfmini/range /mavros/imu/data \
        /mavros/px4flow/raw/optical_flow_rad /mavros/distance_sensor/hrlv_ez4_pub /Fast_LIO/odometry \
        $CAM_TOPICS > "$LOG_DIR/rosbag_raw.log" 2>&1 &
    BAG_PIDS="$BAG_PIDS $!"; PIDS+=("$!")
fi

# ── 7. ready ─────────────────────────────────────────────────────────────────────────────────
STATUS=$(timeout 5 rostopic echo -n 1 /nidar/onboard/status/data 2>/dev/null | head -1)
say "============================================================"
say "Onboard stack UP. Commander: $STATUS"
say "TAKEOFF: scripts/jetson_onboard.sh takeoff   (ABORT: ... abort, LAND: ... land)"
say "Ctrl-C or scripts/jetson_onboard.sh stop ends the stack (on the ground only)."
say "============================================================"
wait "$DRIVERS_PID"
say "the driver launch exited (see $LOG_DIR/drivers.log)"
cleanup
