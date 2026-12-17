#!/bin/bash
# Replay one recorded flight's FAST-LIO inputs through FAST-LIO *and* the FUEL planner, offline,
# to measure the planner's compute on this machine (Jetson G1 step 4, 2026-11-01).
#
#   tools/lio_replay/replay_planner.sh <lio_inputs bag(s) glob> <out_dir>
#
# Uses the flight launch files, not a copy of their parameters: nidar_slam/nidar_mapping.launch
# (FAST-LIO, Mid-360) and nidar_bringup/nidar_fuel_upstream.launch (FUEL + traj_server), with the
# map size the Jetson flies with (hardware.yaml fuel_map, override with MAP="x y z").
# The recording drives the position, so FUEL's plans do not move anything: it maps, finds
# frontiers and plans as it would in flight, which is the compute being measured. A small helper
# triggers exploration once the replayed odometry is above 1 m and re-triggers every 10 s
# (as the mission re-arms an early finish).
#
# Env: REPLAY_PORT (11412), REPLAY_RATE (1.0), MAP ("x y z"), CPU_LAYOUT (jetson6: pin as in
# flight with cpu_repin_loop.sh; bag playback and the sampler go on core 2), LOAD (a command run
# alongside for the whole replay, e.g. the detector bench; killed at the end).
# Runs on its own ROS master, so it never touches a live simulation on 11311.
# Writes to <out_dir>: fuel.log, mapping.log, play.log, proc.csv (per-process CPU % of one core
# and RSS, per-core load, max temperature, once a second), summary.txt.
set -u
BAGS="$1"; OUT="$2"
HERE=$(cd "$(dirname "$0")" && pwd)
if [ -n "${WS:-}" ]; then :
elif [ -f /opt/nidar/catkin_ws/devel/setup.bash ]; then WS=/opt/nidar/catkin_ws
else WS=$(cd "$HERE/../.." && pwd)/catkin_ws; fi
PORT=${REPLAY_PORT:-11412}
RATE=${REPLAY_RATE:-1.0}
mkdir -p "$OUT"
# ROS setup files read unset variables (the Jetson container has no ROS_MASTER_URI).
set +u; source /opt/ros/noetic/setup.bash; source "$WS/devel/setup.bash"; set -u
export ROS_MASTER_URI=http://localhost:$PORT
export ROS_HOSTNAME=localhost
if [ -z "${MAP:-}" ]; then
    MAP=$(python3 -c "import yaml; m=yaml.safe_load(open('$WS/src/nidar_config/config/hardware.yaml'))['hardware']['fuel_map']; print(m['x'], m['y'], m['z'])")
fi
read -r MX MY MZ <<< "$MAP"
echo "map ${MX} x ${MY} x ${MZ} m, rate ${RATE}, layout ${CPU_LAYOUT:-none}, bags: $BAGS" | tee "$OUT/summary.txt"

# Each launch gets its own session (process group) so the cleanup reaches its children too: a
# kill -9 of roslaunch before it had finished stopping them orphaned fastlio_mapping.
PIDS=()
roscore -p "$PORT" > "$OUT/roscore.log" 2>&1 &
CORE=$!
for _ in $(seq 50); do rosparam list >/dev/null 2>&1 && break; sleep 0.2; done
rosparam set use_sim_time true

setsid roslaunch --wait nidar_slam nidar_mapping.launch vehicle:=x500_mid360 rviz:=false \
    > "$OUT/mapping.log" 2>&1 &
PIDS+=($!)
setsid roslaunch --wait nidar_bringup nidar_fuel_upstream.launch \
    map_size_x:="$MX" map_size_y:="$MY" map_size_z:="$MZ" > "$OUT/fuel.log" 2>&1 &
PIDS+=($!)
if [ "${CPU_LAYOUT:-}" = "jetson6" ]; then
    setsid env CPU_LAYOUT=jetson6 "$WS/src/nidar_bringup/scripts/cpu_repin_loop.sh" > /dev/null 2>&1 &
    PIDS+=($!)
    PIN="taskset -c 2"
else
    PIN=""
fi
if [ -n "${LOAD:-}" ]; then
    setsid bash -c "$LOAD" > "$OUT/load.log" 2>&1 &
    PIDS+=($!)
fi

# FUEL's map takes the sensor pose from /mavros/vision_pose/pose, which relay_odometry.py fills in
# flight (FAST-LIO's pose, stamped now); stand in for it. Then the exploration trigger, as the
# mission gives it after take-off.
python3 - > "$OUT/trigger.log" 2>&1 <<'EOF' &
import rospy
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped
rospy.init_node('replay_trigger')
pub = rospy.Publisher('/waypoint_generator/waypoints', Path, queue_size=1)
vis = rospy.Publisher('/mavros/vision_pose/pose', PoseStamped, queue_size=10)
st = {'z': 0.0}
def odom(m):
    st['z'] = m.pose.pose.position.z
    p = PoseStamped(); p.header.frame_id = 'map'; p.header.stamp = rospy.Time.now()
    p.pose = m.pose.pose; vis.publish(p)
rospy.Subscriber('/Fast_LIO/odometry', Odometry, odom)
while not rospy.is_shutdown() and st['z'] < 1.0:
    rospy.sleep(0.5)
print('airborne at sim t=%.1f, triggering every 10 s' % rospy.get_time(), flush=True)
while not rospy.is_shutdown():
    p = Path(); p.header.frame_id = 'world'; p.header.stamp = rospy.Time.now()
    q = PoseStamped(); q.header = p.header; q.pose.position.z = 1.0; q.pose.orientation.w = 1.0
    p.poses = [q]; pub.publish(p)
    try:
        rospy.sleep(10.0)
    except rospy.ROSInterruptException:
        break
EOF
PIDS+=($!)

# Sampler: wall-clock, once a second, from /proc.
$PIN python3 - "$OUT/proc.csv" > /dev/null 2>&1 <<'EOF' &
import os, sys, time, glob
names = ['fastlio_mapping', 'exploration_node', 'traj_server', 'rosbag']
hz = os.sysconf('SC_CLK_TCK'); page = os.sysconf('SC_PAGE_SIZE') / 1e6
def procs():
    out = {}
    for d in glob.glob('/proc/[0-9]*'):
        try:
            cmd = open(d + '/cmdline', 'rb').read().split(b'\0')
            exe = os.path.basename(cmd[0].decode())
            if exe in ('python3', 'python') and len(cmd) > 1:
                exe = os.path.basename(cmd[1].decode())
            if exe == 'play' or (exe == 'rosbag' and b'play' in cmd):
                exe = 'rosbag'
            if exe in names:
                s = open(d + '/stat').read().rsplit(')', 1)[1].split()
                out.setdefault(exe, [0, 0])
                out[exe][0] += int(s[11]) + int(s[12])
                out[exe][1] += int(open(d + '/statm').read().split()[1]) * page
        except Exception:
            pass
    return out
def cores():
    r = []
    for l in open('/proc/stat'):
        if l.startswith('cpu') and l[3].isdigit():
            v = list(map(int, l.split()[1:])); r.append((sum(v), v[3] + v[4]))
    return r
def temp():
    t = []
    for f in glob.glob('/sys/class/thermal/thermal_zone*/temp'):
        try: t.append(int(open(f).read()) / 1000)
        except Exception: pass
    return max(t) if t else float('nan')
f = open(sys.argv[1], 'w')
f.write('t,' + ','.join('%s_cpu,%s_rss_mb' % (n, n) for n in names) + ',cores,temp_c\n')
p0, c0, t0 = procs(), cores(), time.time()
while True:
    time.sleep(1.0)
    p1, c1, t1 = procs(), cores(), time.time()
    row = ['%.1f' % t1]
    for n in names:
        if n in p1 and n in p0:
            row += ['%.1f' % (100.0 * (p1[n][0] - p0[n][0]) / hz / (t1 - t0)), '%.0f' % p1[n][1]]
        else:
            row += ['', '']
    load = ['%.0f' % (100.0 * (1 - (b[1] - a[1]) / max(1, b[0] - a[0]))) for a, b in zip(c0, c1)]
    row += [' '.join(load), '%.1f' % temp()]
    f.write(','.join(row) + '\n'); f.flush()
    p0, c0, t0 = p1, c1, t1
EOF
SAMP=$!

for _ in $(seq 60); do grep -q "wait for trigger\|Triggered" "$OUT/fuel.log" 2>/dev/null && break; sleep 1; done
sleep 3
# The recorded online output is renamed so it cannot be mistaken for the replay.
$PIN rosbag play --clock -q -r "$RATE" $BAGS /Fast_LIO/odometry:=/online/odometry \
    > "$OUT/play.log" 2>&1
sleep 3
kill $SAMP 2>/dev/null
# roslaunch starts every node in a session of its own, so the group kill misses them; note the
# nodes first, give roslaunch the time it needs to stop them (SIGINT, then SIGTERM after 15 s),
# then kill whatever is left.
NODES=$(for p in "${PIDS[@]}"; do pgrep -P "$p"; done)
for p in "${PIDS[@]}"; do kill -INT -- "-$p" 2>/dev/null || kill -INT "$p" 2>/dev/null; done
for _ in $(seq 25); do
    alive=0; for p in "${PIDS[@]}" $NODES; do kill -0 "$p" 2>/dev/null && alive=1; done
    [ "$alive" = 0 ] && break; sleep 1
done
for p in "${PIDS[@]}"; do kill -9 -- "-$p" 2>/dev/null || kill -9 "$p" 2>/dev/null; done
for p in $NODES; do kill -9 "$p" 2>/dev/null; done
kill $CORE 2>/dev/null
wait 2>/dev/null
python3 "$HERE/score_planner.py" "$OUT" | tee -a "$OUT/summary.txt"
echo "planner replay done -> $OUT"
