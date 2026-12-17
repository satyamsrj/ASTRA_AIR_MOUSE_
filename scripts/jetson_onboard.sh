#!/bin/bash
# NIDAR onboard (Jetson Orin Nano) helper. Run ON THE JETSON from the repo checkout.
# Guide: PLANNING_DOCS/jetson_orin_hardware_implementation_guide_2026-10-23.md (section 5).
#
#   scripts/jetson_onboard.sh check         host checks: JetPack, Docker, UART, addresses, LiDAR, camera
#   scripts/jetson_onboard.sh image         build the self-contained image nidar-onboard (30-90 min)
#   scripts/jetson_onboard.sh init-config   seed ~/nidar_onboard/config from the image (first time only)
#   scripts/jetson_onboard.sh config-diff   your config against the image's defaults (after an update)
#   scripts/jetson_onboard.sh start         create/start the container nidar_onboard (idle)
#   scripts/jetson_onboard.sh recreate      replace the container with the newest image (stack stopped)
#   scripts/jetson_onboard.sh trt-engine    build the detector's TensorRT engine (perception.device: trt)
#   scripts/jetson_onboard.sh bringup       start the flight stack (hw_bringup.sh); never arms
#   scripts/jetson_onboard.sh status        the commander's readiness (ready, or the reason it is not)
#   scripts/jetson_onboard.sh takeoff       pre-flight checks, arm, OFFBOARD: the mission flies
#   scripts/jetson_onboard.sh abort         the mission tree lands where it is
#   scripts/jetson_onboard.sh land          PX4 AUTO.LAND where it is
#   scripts/jetson_onboard.sh stop [--force]  stop the flight stack (refuses while armed)
#   scripts/jetson_onboard.sh params        print where the generated PX4/SD-card/Livox files are
#   scripts/jetson_onboard.sh shell         a shell in the container
#   scripts/jetson_onboard.sh save <file>   docker save the image (gzip) to copy to another Jetson
#
# bringup passes LIDAR=0 CAMERA=0 SKIP_PARAM_CHECK=1 through to hw_bringup.sh.
# Host directories: $NIDAR_HOME (default ~/nidar_onboard)/config is mounted over the image's
# catkin_ws/src/nidar_config/config, $NIDAR_HOME/logs over its logs/.
set -e
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
IMAGE=${IMAGE:-nidar-onboard}
CONTAINER=${CONTAINER:-nidar_onboard}
NIDAR_HOME=${NIDAR_HOME:-$HOME/nidar_onboard}
IN_ROOT=/opt/nidar
IN_CFG=$IN_ROOT/catkin_ws/src/nidar_config/config
ROS_ENV="source /opt/ros/noetic/setup.bash && source $IN_ROOT/catkin_ws/devel/setup.bash"

cfg_file() {  # the hardware.yaml in use: the host copy once seeded, else the repo's
    [ -f "$NIDAR_HOME/config/hardware.yaml" ] && echo "$NIDAR_HOME/config/hardware.yaml" \
        || echo "$REPO_ROOT/catkin_ws/src/nidar_config/config/hardware.yaml"
}
hw() { python3 -c "import yaml; c=yaml.safe_load(open('$(cfg_file)'))['hardware']; print($1)"; }
running() { [ "$(docker inspect -f '{{.State.Running}}' "$CONTAINER" 2>/dev/null)" = "true" ]; }
in_container() {  # -it only with a terminal (systemd has none); forwards hw_bringup.sh's switches
    local args=()
    [ -t 0 ] && args+=(-it)
    for v in LIDAR CAMERA SKIP_PARAM_CHECK; do [ -n "${!v:-}" ] && args+=(-e "$v=${!v}"); done
    running || { echo "container $CONTAINER is not running (scripts/jetson_onboard.sh start)"; exit 1; }
    docker exec "${args[@]}" "$CONTAINER" bash -c "$ROS_ENV && $*"
}
TRT_SERVER=$REPO_ROOT/catkin_ws/src/nidar_hardware/scripts/trt_detector_server.py
TRT_SOCKET=/dev/shm/nidar_trt_detector.sock      # survivor_detector.py TRT_SOCKET; /dev is mounted in
trt_engine() { local e; e=$(hw "c['perception'].get('trt_engine', '')"); echo "${e/#\~/$HOME}"; }
trt_server_start() {  # perception.device: trt -> the detector's forward pass on the host GPU
    [ "$(hw "c['perception'].get('device', 'cpu')")" = "trt" ] || return 0
    local engine; engine=$(trt_engine)
    [ -f "$engine" ] || { echo "TensorRT engine '$engine' not found: scripts/jetson_onboard.sh trt-engine"; exit 1; }
    pkill -f "trt_detector_server.py serve" 2>/dev/null || true
    rm -f "$TRT_SOCKET"; mkdir -p "$NIDAR_HOME/logs"
    nohup python3 "$TRT_SERVER" serve "$engine" >> "$NIDAR_HOME/logs/trt_detector.log" 2>&1 &
    for _ in $(seq 60); do [ -S "$TRT_SOCKET" ] && return 0; sleep 0.5; done
    echo "trt_detector_server.py did not come up: $NIDAR_HOME/logs/trt_detector.log"; exit 1
}

case "${1:-}" in
check)
    echo "== JetPack / L4T";  cat /etc/nv_tegra_release 2>/dev/null || echo "  not a Jetson?"
    echo "== power mode";     (nvpmodel -q 2>/dev/null || echo "  nvpmodel not found") | tail -2
    echo "== docker";         docker --version
    echo "== groups";         id -nG | tr ' ' '\n' | grep -E "^(docker|dialout|video)$" | tr '\n' ' '; echo
    echo "== memory / swap";  free -h | sed -n '1,3p'
    echo "== disk ($NIDAR_HOME)"; mkdir -p "$NIDAR_HOME"; df -h "$NIDAR_HOME" | tail -1
    echo "== FC serial";      ls -l /dev/ttyTHS* /dev/ttyACM* 2>/dev/null || echo "  none"
    lsof /dev/ttyTHS1 2>/dev/null | tail -n +2 | sed 's/^/  !! in use: /' || true
    echo "== config";         echo "  $(cfg_file)"
    HOST_IP=$(hw "c['lidar']['host_ip']"); LIDAR_IP=$(hw "c['lidar']['lidar_ip']")
    JETSON_IP=$(hw "c['network']['jetson_ip']")
    CAM_HOST=$(hw "c['camera']['source']" | sed -n 's#^rtsp://\([^:/]*\).*#\1#p')
    echo "== network (Jetson $JETSON_IP on the GCS network, $HOST_IP on the LiDAR subnet)"
    ip -4 -brief addr
    ip -4 addr | grep -q " $HOST_IP/" || echo "  !! $HOST_IP is not configured on eno1 (guide section 4; hardware.yaml lidar.host_ip)"
    ip route get "$LIDAR_IP" 2>/dev/null | grep -q "dev eno1" \
        || echo "  !! the route to the LiDAR $LIDAR_IP does not go out eno1 (Wi-Fi on the same subnet?)"
    ip -4 addr | grep -q " $JETSON_IP/" || echo "  !! $JETSON_IP (network.jetson_ip) is not on any interface: the GCS ROS link will fail"
    ping -c 1 -W 1 "$LIDAR_IP" > /dev/null 2>&1 && echo "  LiDAR $LIDAR_IP answers" \
        || echo "  !! LiDAR $LIDAR_IP does not answer ping"
    [ -z "$CAM_HOST" ] || { ping -c 1 -W 1 "$CAM_HOST" > /dev/null 2>&1 && echo "  camera $CAM_HOST answers" \
        || echo "  !! camera $CAM_HOST does not answer ping"; }
    echo "== image";          docker image inspect -f '{{.Id}} {{.Created}}' "$IMAGE" 2>/dev/null || echo "  not built"
    echo "== container";      docker ps -a --filter name="^$CONTAINER\$" --format '  {{.Status}}  {{.Image}}'
    ;;
image)
    CTX=$(mktemp -d)
    trap 'rm -rf "$CTX"' EXIT
    "$REPO_ROOT/docker/jetson/make_context.sh" "$CTX" > /dev/null
    TAG=$(head -1 "$CTX/nidar/VERSION")
    echo "building $IMAGE:$TAG from $(tr '\n' ' ' < "$CTX/nidar/VERSION")"
    docker build -t "$IMAGE:$TAG" -t "$IMAGE:latest" \
        --build-arg USER_UID="$(id -u)" --build-arg USER_GID="$(id -g)" "$CTX"
    echo "built $IMAGE:latest; next: init-config (first time), then start (or recreate)"
    ;;
init-config)
    mkdir -p "$NIDAR_HOME/config" "$NIDAR_HOME/logs"
    if [ -n "$(ls -A "$NIDAR_HOME/config")" ]; then
        echo "$NIDAR_HOME/config already holds a configuration; not overwritten (config-diff shows the image's changes)"
        exit 0
    fi
    docker run --rm "$IMAGE:latest" tar -C "$IN_CFG" -c . | tar -x -C "$NIDAR_HOME/config"
    echo "seeded $NIDAR_HOME/config from $IMAGE:latest. Edit hardware.yaml (addresses, ports) and the"
    echo "measured mounts in mission_config.yaml (guide section 12), then: start, bringup"
    ;;
config-diff)
    TMP=$(mktemp -d); trap 'rm -rf "$TMP"' EXIT
    docker run --rm "$IMAGE:latest" tar -C "$IN_CFG" -c . | tar -x -C "$TMP"
    diff -ru "$TMP" "$NIDAR_HOME/config" && echo "identical to the image's defaults" || true
    ;;
start)
    [ -f "$NIDAR_HOME/config/hardware.yaml" ] || { echo "run init-config first"; exit 1; }
    if docker container inspect "$CONTAINER" > /dev/null 2>&1; then
        docker start "$CONTAINER" > /dev/null
    else
        # host network: LiDAR UDP, MAVLink UDP to the GCS, ROS to the GCS. privileged + /dev:
        # the FC UART, USB serial adapters and cameras, including ones plugged in later. --init:
        # PID 1 is otherwise the image's sleep, which never reaps, so stopped nodes stay as zombies.
        docker run -d --init --name "$CONTAINER" --restart unless-stopped \
            --net=host --ipc=host --privileged -v /dev:/dev \
            -v "$NIDAR_HOME/config:$IN_CFG" -v "$NIDAR_HOME/logs:$IN_ROOT/logs" \
            "$IMAGE:latest" > /dev/null
    fi
    echo "container $CONTAINER running ($(docker inspect -f '{{.Config.Image}}' "$CONTAINER")); next: bringup"
    ;;
recreate)
    if running && docker exec "$CONTAINER" pgrep -f hw_bringup.sh > /dev/null 2>&1; then
        echo "the flight stack is running: scripts/jetson_onboard.sh stop first"; exit 1
    fi
    docker rm -f "$CONTAINER" > /dev/null 2>&1 || true
    "$0" start
    ;;
trt-engine)
    # perception.device: trt. The ONNX comes from the image (only its ultralytics reads YOLO26), the
    # engine is built here: TensorRT engines are tied to this GPU and JetPack's TensorRT version.
    ENGINE=$(trt_engine); ONNX=${ENGINE%_fp16.engine}.onnx
    PT=$(hw "c['perception']['model']"); PT=${PT%_ncnn_model}.pt; [ "${PT:0:1}" = "/" ] || PT=$IN_ROOT/$PT
    mkdir -p "$(dirname "$ENGINE")"
    docker run --rm -v "$(dirname "$ENGINE"):/out" "$IMAGE:latest" bash -c "
        pip install -q --no-cache-dir 'onnx>=1.12,<1.18' onnxslim && cp $PT /tmp/m.pt && cd /tmp &&
        python3 -c \"from ultralytics import YOLO; YOLO('/tmp/m.pt').export(format='onnx', imgsz=640, opset=17, simplify=True)\" &&
        cp /tmp/m.onnx /out/$(basename "$ONNX")"
    python3 "$TRT_SERVER" build "$ONNX" "$ENGINE"
    ;;
bringup)
    trt_server_start
    in_container "$IN_ROOT/catkin_ws/src/nidar_bringup/scripts/hw_bringup.sh"
    ;;
status)
    in_container "python3 -c \"
import json, rospy
from std_msgs.msg import String
rospy.init_node('onboard_status', anonymous=True)
d = json.loads(rospy.wait_for_message('/nidar/onboard/status', String, timeout=5).data)
print('READY' if d['ready'] else 'NOT READY: ' + d['reason'])
print(json.dumps({k: d[k] for k in d if k != 'ages'}))
print('topic ages (s): ' + json.dumps(d['ages']))\""
    ;;
takeoff|abort|land)
    in_container "rosservice call /nidar/cmd/$1"
    ;;
stop)
    in_container "$IN_ROOT/catkin_ws/src/nidar_bringup/scripts/hw_stop.sh ${2:-}"
    pkill -f "trt_detector_server.py serve" 2>/dev/null || true
    ;;
params)
    echo "Generated at every bringup (and by apply_hardware_config.py) into $NIDAR_HOME/config/generated/:"
    ls -l "$NIDAR_HOME/config/generated/" 2>/dev/null || echo "  (none yet: run bringup once)"
    echo "  nidar_hw.params     QGC -> Parameters -> Tools -> Load from file, reboot the FC (guide 7.4)"
    echo "  extras.txt          FC SD card etc/extras.txt, reboot the FC (guide 7.5)"
    ;;
shell)
    running || { echo "container $CONTAINER is not running"; exit 1; }
    docker exec -it "$CONTAINER" bash
    ;;
save)
    OUT=${2:?usage: jetson_onboard.sh save <file.tar.gz>}
    docker save "$IMAGE:latest" | gzip > "$OUT"
    echo "saved $OUT (load elsewhere: gunzip -c $OUT | docker load)"
    ;;
*)
    sed -n '2,24p' "$0"; exit 1 ;;
esac
