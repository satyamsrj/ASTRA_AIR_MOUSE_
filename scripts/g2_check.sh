#!/bin/bash
# G2 check: FC and Jetson linked (props off). READ-ONLY. Run ON THE JETSON HOST from the repo
# checkout while the flight stack is already up (scripts/jetson_onboard.sh bringup).
# Guide: PLANNING_DOCS/jetson_orin_hardware_implementation_guide_2026-10-23.md section 13.3.
#
#   scripts/g2_check.sh     print the G2 report; exit 0 = G2 PASS, 1 = G2 FAIL
#
# Only observes: rostopic echo/hz/list and `mavparam get`. It never arms, never sets a parameter,
# never calls a service and never sends a MAVLink command. Takes about 1 minute (6 s per topic).
#
# Mandatory (G2 PASS needs all): /mavros/state connected and not armed; the rates in section 2;
# EKF2_EV_CTRL = 11. Informational: mode, EKF2_HGT_REF, EKF2_RNG_CTRL, the Jetson port's baud, the status topics.
set -u
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CONTAINER=${CONTAINER:-nidar_onboard}
NIDAR_HOME=${NIDAR_HOME:-$HOME/nidar_onboard}

cfg_file() {  # the hardware.yaml in use: the host copy once seeded, else the repo's
    [ -f "$NIDAR_HOME/config/hardware.yaml" ] && echo "$NIDAR_HOME/config/hardware.yaml" \
        || echo "$REPO_ROOT/catkin_ws/src/nidar_config/config/hardware.yaml"
}
hw() { python3 -c "import yaml; c=yaml.safe_load(open('$(cfg_file)'))['hardware']; print($1)"; }
running() { [ "$(docker inspect -f '{{.State.Running}}' "$CONTAINER" 2>/dev/null)" = "true" ]; }

# The checks, run inside the container. $1 = rangefinder MAVROS topic, $2 = expected baud,
# $3 = the Jetson port's baud parameter (SER_TEL3_BAUD for TELEM3).
inner_body() {
cat <<'INNER'
source /opt/ros/noetic/setup.bash
source /opt/nidar/catkin_ws/devel/setup.bash
set -u
RANGE_TOPIC=${1:-}
BAUD_EXPECT=${2:-}
BAUD_PARAM=${3:-SER_TEL2_BAUD}
fails=()
pass() { echo "  PASS  $*"; }
fail() { echo "  FAIL  $*"; fails+=("$*"); }
info() { echo "  INFO  $*"; }
warn() { echo "  WARN  $*"; }

echo "== 1. /mavros/state (mandatory: connected, not armed)"
state=$(timeout 6 rostopic echo -n1 /mavros/state 2>/dev/null)
connected=$(printf '%s\n' "$state" | awk '/^connected:/{print $2; exit}')
armed=$(printf '%s\n' "$state" | awk '/^armed:/{print $2; exit}')
mode=$(printf '%s\n' "$state" | awk '/^mode:/{sub(/^mode: */,""); gsub(/"/,""); print; exit}')
info "mode: ${mode:-unknown}"
if [ "$connected" = True ]; then pass "connected: True"; else fail "connected: ${connected:-no /mavros/state message}"; fi
case "$armed" in
    False) pass "armed: False" ;;
    True)  fail "armed: True"
           echo "  !!!!!! THE DRONE IS ARMED. Props must be off: disarm now (kill switch / RC). !!!!!!" ;;
    *)     fail "armed: ${armed:-unknown}" ;;
esac

echo
echo "== 2. rates (mandatory: average rate within +-20% of expected; live = any rate above 0)"
check_rate() {  # $1 topic, $2 expected Hz (empty = presence only)
    local t=$1 exp=$2 r
    r=$(timeout 6 rostopic hz -w 50 "$t" 2>/dev/null | awk '/average rate:/{r=$3} END{print r}')
    if [ -z "$r" ]; then fail "$t: no messages in 6 s"; return; fi
    if [ -z "$exp" ]; then
        if awk -v r="$r" 'BEGIN{exit !(r > 0)}'; then pass "$t: $r Hz (live)"
        else fail "$t: $r Hz (expect live)"; fi
    elif awk -v r="$r" -v e="$exp" 'BEGIN{exit !(r >= 0.8*e && r <= 1.2*e)}'; then
        pass "$t: $r Hz (expect $exp +-20%)"
    else
        fail "$t: $r Hz (expect $exp +-20%)"
    fi
}
check_rate /mavros/imu/data 50
check_rate "$RANGE_TOPIC" 50
check_rate /mavros/px4flow/raw/optical_flow_rad 10
check_rate /tfmini/range ""
check_rate /flow/velocity ""
check_rate /livox/lidar 10
check_rate /livox/imu 200
check_rate /Fast_LIO/odometry 10

echo
echo "== 3. parameters (read only: mavparam get)"
get_param() {  # the value is the last field of the line naming the parameter
    timeout 20 rosrun mavros mavparam get "$1" 2>&1 | awk -v p="$1" 'index($0,p){v=$NF} /^-?[0-9.]+$/{v=$1} END{print v}'   # mavparam get prints the bare value (3 Dec)
}
ev=$(get_param EKF2_EV_CTRL)
if awk -v v="$ev" 'BEGIN{exit !(v ~ /^-?[0-9.]+$/ && v+0 == 11)}'; then
    pass "EKF2_EV_CTRL = $ev (expect 11)"
else
    fail "EKF2_EV_CTRL = ${ev:-no value} (expect 11)"
fi
info "EKF2_HGT_REF = $(get_param EKF2_HGT_REF)"
info "EKF2_RNG_CTRL = $(get_param EKF2_RNG_CTRL)"
tb=$(get_param "$BAUD_PARAM")
info "$BAUD_PARAM = ${tb:-no value} (hardware.yaml jetson_baud: ${BAUD_EXPECT:-?})"
if [ -n "$BAUD_EXPECT" ] && [ -n "$tb" ] && ! awk -v v="$tb" -v e="$BAUD_EXPECT" 'BEGIN{exit !(v+0 == e+0)}'; then
    warn "$BAUD_PARAM $tb differs from hardware.yaml jetson_baud $BAUD_EXPECT"
fi

echo
echo "== 4. status (informational)"
echo "-- /nidar/livox/status:"
timeout 5 rostopic echo -n1 /nidar/livox/status 2>/dev/null || info "/nidar/livox/status: no message"
if timeout 5 rostopic list 2>/dev/null | grep -qx /nidar/onboard/status; then
    echo "-- /nidar/onboard/status:"
    timeout 5 rostopic echo -n1 /nidar/onboard/status 2>/dev/null || info "/nidar/onboard/status: no message"
else
    info "/nidar/onboard/status is not published"
fi

echo
if [ ${#fails[@]} -eq 0 ]; then
    echo "G2 PASS: all mandatory checks passed"
    exit 0
fi
echo "G2 FAIL: ${#fails[@]} mandatory check(s) failed:"
for f in "${fails[@]}"; do echo "  - $f"; done
exit 1
INNER
}

echo "== G2 check (read only, props must be off)"
running || { echo "G2 FAIL: container $CONTAINER is not running (scripts/jetson_onboard.sh start, then bringup)"; exit 1; }

RANGE_TOPIC=$(hw "c['rangefinder']['mavros_topic']") || { echo "G2 FAIL: cannot read $(cfg_file)"; exit 1; }
JET_PORT=$(hw "c['fcu']['jetson_port']")
JET_DEV=$(hw "c['fcu']['jetson_device']")
JET_BAUD=$(hw "c['fcu']['jetson_baud']")
BAUD_PARAM="SER_TEL${JET_PORT#TELEM}_BAUD"
echo "== config: $(cfg_file)"
echo "   FC url $(hw "c['fcu']['url']"), Jetson on $JET_PORT (device ${JET_DEV:-not set}), baud $JET_BAUD"
echo "   rangefinder topic $RANGE_TOPIC"
echo

docker exec "$CONTAINER" bash -lc "$(inner_body)" g2_check "$RANGE_TOPIC" "$JET_BAUD" "$BAUD_PARAM"
exit $?
