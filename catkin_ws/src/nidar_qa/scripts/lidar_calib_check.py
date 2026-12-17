#!/usr/bin/env python3
"""Mid-360 calibration check: run with the drone parked level on the pad, motors off.

    rosrun nidar_qa lidar_calib_check.py [--seconds 20] [--truth]

Works the same against the simulation and the real drone (livox_ros_driver2 publishes the same
/livox/lidar CustomMsg and /livox/imu). Every expected value comes from mission_config.yaml
(nidar.lidar_mid360, the launch pad, the vehicle), never from a second hand-kept copy.

  1. Consistency: the LiDAR->IMU extrinsic and the IMU->base_link lever arm must agree across
     mission_config.yaml, FAST-LIO's yaml, the URDF, the PX4 airframe and the guard yaml.
  2. LiDAR mount: RANSAC floor plane in the LiDAR frame -> height above the floor and tilt. The
     drone's own tilt on the pad (from the flight controller IMU) is taken out first.
  3. IMU: gravity direction must match the floor normal (same housing, so ~0 deg), plus bias,
     noise and units (the Mid-360 reports acceleration in g).
  4. Timing: scan period, in-scan point time span, IMU rate, and IMU stamps covering each scan.
  5. FAST-LIO at rest: the pose must not wander.
  --truth (simulation only): base_link from /gazebo/model_states, to separate a wrong mount
     height from a wrong spawn height.
Exit status 0 when every check passes.
"""
import argparse, math, os, re, sys, threading, time
import numpy as np
import rospy, yaml
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry

REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..', '..', '..'))
CFG = os.path.join(REPO, 'catkin_ws', 'src', 'nidar_config', 'config', 'mission_config.yaml')
FASTLIO = os.path.join(REPO, 'catkin_ws', 'src', 'nidar_slam', 'config', 'fast_lio', 'nidar_sim_mid360.yaml')
URDF = os.path.join(REPO, 'catkin_ws', 'src', 'nidar_slam', 'config', 'x500_mid360.urdf')
GUARD = os.path.join(REPO, 'catkin_ws', 'src', 'nidar_config', 'config', 'flight_envelope_guard.yaml')
# Selected by scripts/setup_env.sh; see PX4_SIM_VERSION there.
PX4_TREE = 'PX4-Autopilot-v' + os.environ.get('PX4_SIM_VERSION', '1.16.2')
AIRFRAME = os.path.join(REPO, 'simulation', PX4_TREE, 'ROMFS', 'px4fmu_common',
                        'init.d-posix', 'airframes', '1026_gazebo-classic_x500_mid360')
G = 9.80665
results = []


def check(name, ok, detail):
    results.append((name, ok, detail))
    print('%-4s %-34s %s' % ('PASS' if ok else 'FAIL', name, detail))


def close(a, b, tol=1e-4):
    return all(abs(float(x) - float(y)) <= tol for x, y in zip(a, b))


def static_consistency(cfg):
    m3 = cfg['lidar_mid360']
    io = np.array([float(v) for v in m3['imu_offset']])
    p = math.radians(float(m3.get('mount_pitch_deg', 0.0)))
    R = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    rio = R @ io
    b = [round(rio[0], 5), round(rio[1], 5), round(float(m3['mount_height']) + rio[2], 5)]
    fy = yaml.safe_load(open(FASTLIO))['mapping']
    check('FAST-LIO extrinsic_T = -R*imu_offset', close(fy['extrinsic_T'], -rio, 2e-5), '%s vs %s' % (fy['extrinsic_T'], np.round(-rio, 5)))
    check('FAST-LIO extrinsic_R = mount pitch', close(fy['extrinsic_R'], R.ravel(), 2e-6), 'pitch %.1f deg' % math.degrees(p))
    check('FAST-LIO imu_to_body_R = mount pitch', close(fy.get('imu_to_body_R', np.eye(3).ravel()), R.ravel(), 2e-6), 'IMU tilted with the housing')
    gb = yaml.safe_load(open(GUARD))['flight_envelope_guard']['body_offset_in_base']
    check('guard body_offset_in_base = b', close(gb, b), '%s vs %s' % (gb, b))
    u = open(URDF).read()
    jb = re.search(r'name="body_to_base_link_joint".*?<origin xyz="([^"]*)"', u, re.S).group(1).split()
    check('URDF body->base_link = -b', close(jb, [-v for v in b]), '%s vs %s' % (jb, [-v for v in b]))
    jl = re.search(r'name="livox_joint".*?<origin xyz="([^"]*)"', u, re.S).group(1).split()
    jr = re.search(r'name="livox_joint".*?<origin xyz="[^"]*" rpy="([^"]*)"', u, re.S).group(1).split()
    check('URDF base_link->livox = mount', close(jl, [0, 0, m3['mount_height']]) and close(jr, [0, p, 0], 2e-6),
          'xyz %s rpy %s' % (jl, jr))
    if os.path.exists(AIRFRAME):
        a = open(AIRFRAME).read()
        ev = [float(re.search(r'EKF2_EV_POS_%s (-?[0-9.]+)' % k, a).group(1)) for k in 'XYZ']
        check('PX4 EKF2_EV_POS = b in FRD', close(ev, [b[0], -b[1], -b[2]]), '%s vs %s' % (ev, [b[0], -b[1], -b[2]]))
    return b


def fit_floor(pts, iters=300, tol=0.02, below=None):
    """RANSAC plane through the points below the sensor; returns unit normal (up) and offset."""
    cand = pts[pts[:, 2] < -0.15] if below is None else pts[below(pts)]
    if len(cand) < 200:
        return None
    rng = np.random.default_rng(0)
    best, best_n = None, 0
    for _ in range(iters):
        p = cand[rng.choice(len(cand), 3, replace=False)]
        n = np.cross(p[1] - p[0], p[2] - p[0])
        if np.linalg.norm(n) < 1e-6:
            continue
        n /= np.linalg.norm(n)
        if abs(n[2]) < 0.8:          # floor, not a wall (allows a pitched housing)
            continue
        inl = np.abs((cand - p[0]) @ n) < tol
        if inl.sum() > best_n:
            best, best_n = inl, inl.sum()
    if best is None:
        return None
    q = cand[best]
    c = q.mean(axis=0)
    n = np.linalg.svd(q - c, full_matrices=False)[2][-1]
    n = n if n[2] > 0 else -n
    return n, -float(n @ c), int(best_n)       # plane n.x + d = 0; d = height above floor


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seconds', type=float, default=20.0)
    ap.add_argument('--truth', action='store_true', help='simulation: compare with /gazebo/model_states')
    ap.add_argument('--model', default='x500_mid360')
    a = ap.parse_args()
    cfg = yaml.safe_load(open(CFG))['nidar']
    m3 = cfg['lidar_mid360']
    pad = cfg['launch_pad']
    spawn_z = round(float(pad['thickness']) + float(cfg['vehicle']['belly_clearance']), 3)
    mount = float(m3['mount_height'])

    print('== 1. extrinsic consistency across files')
    b = static_consistency(cfg)
    pitch_deg = float(m3.get('mount_pitch_deg', 0.0))

    from livox_ros_driver2.msg import CustomMsg
    rospy.init_node('lidar_calib_check', anonymous=True)
    lock = threading.Lock()
    scans, imu, fcimu, odom, truth = [], [], [], [], []

    def on_scan(m):
        p = np.array([(q.x, q.y, q.z, q.offset_time) for q in m.points], dtype=float)
        with lock:
            scans.append((m.header.stamp.to_sec(), p))

    def on_imu(m):
        with lock:
            imu.append((m.header.stamp.to_sec(), m.linear_acceleration.x, m.linear_acceleration.y,
                        m.linear_acceleration.z, m.angular_velocity.x, m.angular_velocity.y,
                        m.angular_velocity.z))

    def on_fc(m):
        q = m.orientation
        roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
        pitch = math.asin(max(-1, min(1, 2 * (q.w * q.y - q.z * q.x))))
        with lock:
            fcimu.append((roll, pitch))

    def on_odom(m):
        p = m.pose.pose.position
        with lock:
            odom.append((m.header.stamp.to_sec(), p.x, p.y, p.z))

    rospy.Subscriber(m3['topic'], CustomMsg, on_scan, queue_size=50)
    rospy.Subscriber(m3['imu_topic'], Imu, on_imu, queue_size=2000)
    rospy.Subscriber('/mavros/imu/data', Imu, on_fc, queue_size=200)
    rospy.Subscriber('/Fast_LIO/odometry', Odometry, on_odom, queue_size=200)
    if a.truth:
        from gazebo_msgs.msg import ModelStates

        def on_truth(m):
            if a.model in m.name:
                p = m.pose[m.name.index(a.model)]
                q = p.orientation
                with lock:
                    truth.append((p.position.x, p.position.y, p.position.z,
                                  math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y)),
                                  math.asin(max(-1, min(1, 2 * (q.w * q.y - q.z * q.x))))))
        rospy.Subscriber('/gazebo/model_states', ModelStates, on_truth, queue_size=5)

    print('\n== collecting %.0f s of data (drone parked, motors off)' % a.seconds)
    t_end = time.time() + a.seconds
    while time.time() < t_end and not rospy.is_shutdown():
        time.sleep(0.2)
    with lock:
        scans_, imu_, fc_, odom_, truth_ = list(scans), np.array(imu), list(fcimu), np.array(odom), list(truth)
    if len(scans_) < 20 or len(imu_) < 200:
        check('data received', False, '%d scans, %d IMU samples' % (len(scans_), len(imu_)))
        return 1

    print('\n== 2. LiDAR mount (floor plane)')
    pts = np.vstack([p[:, :3] for _, p in scans_])
    pts = pts[np.isfinite(pts).all(axis=1) & (np.linalg.norm(pts, axis=1) > float(m3['blind']))]
    # Points below the sensor in the LEVEL frame (undo the mount pitch) are floor candidates.
    pr = math.radians(pitch_deg)
    fit = fit_floor(pts, below=lambda q: (-math.sin(pr) * q[:, 0] + math.cos(pr) * q[:, 2]) < -0.15)
    # Airframe tilt on the pad: Gazebo truth in simulation; on hardware the flight controller's
    # attitude, which is only as good as its accelerometer calibration (~1 deg), hence the wider
    # tolerance there.
    if a.truth and truth_:
        roll_fc, pitch_fc = float(np.mean([t[3] for t in truth_])), float(np.mean([t[4] for t in truth_]))
        tilt_src, tilt_tol = 'truth', 0.3
    else:
        roll_fc = float(np.mean([r for r, _ in fc_])) if fc_ else 0.0
        pitch_fc = float(np.mean([p for _, p in fc_])) if fc_ else 0.0
        tilt_src, tilt_tol = 'flight-controller attitude', 1.5
    exp_h = spawn_z + mount
    if a.truth and truth_:
        exp_h = float(np.mean([t[2] for t in truth_])) + mount
    if fit is None:
        check('floor plane found', False, 'no floor points below the sensor')
        n = None
    else:
        n, h, ninl = fit
        # floor normal in the LiDAR frame -> LiDAR tilt; remove the airframe's own tilt on the pad
        # up in the LiDAR frame is R^T z: a roll r gives (0, sin r, cos r), a pitch p (-sin p, 0, cos p)
        l_roll = math.degrees(math.atan2(n[1], n[2]))
        l_pitch = math.degrees(math.atan2(-n[0], n[2]))
        # A housing pitched nose-down by p sees the floor normal tipped by +p in its own frame.
        d_roll = l_roll - math.degrees(roll_fc)
        d_pitch = l_pitch - math.degrees(pitch_fc) - pitch_deg
        check('floor plane found', ninl > 500, '%d inlier points' % ninl)
        check('LiDAR height above floor', abs(h - exp_h) < 0.02,
              '%.3f m (expected %.3f = %s + mount %.3f)' % (h, exp_h, 'truth base z' if a.truth and truth_ else 'spawn z', mount))
        check('LiDAR mount tilt vs airframe', abs(d_roll) < tilt_tol and abs(d_pitch) < tilt_tol,
              'roll %+.2f deg, pitch %+.2f deg off the %.1f deg mount (airframe on pad, %s: roll %+.2f, pitch %+.2f)'
              % (d_roll, d_pitch, pitch_deg, tilt_src, math.degrees(roll_fc), math.degrees(pitch_fc)))

    print('\n== 3. Mid-360 IMU (static)')
    acc, gyr = imu_[:, 1:4], imu_[:, 4:7]
    am = acc.mean(axis=0)
    norm = float(np.linalg.norm(am))
    unit = 'g' if norm < 2.0 else 'm/s^2'
    check('accel units / magnitude', abs(norm - (1.0 if unit == 'g' else G)) < (0.02 if unit == 'g' else 0.2),
          '|a| = %.4f %s (Mid-360 reports g; FAST-LIO rescales by the measured norm)' % (norm, unit))
    if n is not None:
        ang = math.degrees(math.acos(max(-1, min(1, float(am @ n) / norm))))
        # Same housing, so the rotation is factory-fixed; what remains is accelerometer turn-on
        # bias (ICM-40609: ~0.2 m/s^2 = ~1.1 deg). FAST-LIO takes its initial gravity from this
        # mean, so it starts tilted by this much and corrects it through its bias states.
        check('IMU gravity vs LiDAR floor normal', ang < 2.0,
              '%.2f deg apart (accelerometer bias level; > 2 deg means a rotated mount or bad IMU)' % ang)
    gb = gyr.mean(axis=0)
    check('gyro bias at rest', np.abs(gb).max() < 0.01, 'mean %s rad/s' % np.round(gb, 5))
    check('IMU noise at rest', acc.std(axis=0).max() < 0.05 * (1 if unit == 'g' else G),
          'accel std %s %s, gyro std %s rad/s' % (np.round(acc.std(axis=0), 4), unit, np.round(gyr.std(axis=0), 4)))

    print('\n== 4. timing')
    st = np.array([s for s, _ in scans_])
    period = float(np.median(np.diff(st)))
    check('scan period', abs(period - 0.1) < 0.01, '%.3f s (10 Hz expected)' % period)
    span = float(np.median([(p[:, 3].max() - p[:, 3].min()) * 1e-9 for _, p in scans_ if len(p)]))
    check('in-scan point time span', 0.05 < span <= 0.105, '%.1f ms (offset_time, ns)' % (span * 1e3))
    it = imu_[:, 0]
    rate = (len(it) - 1) / max(1e-9, it[-1] - it[0])
    check('IMU rate', rate > 150, '%.0f Hz (200 expected)' % rate)
    covered = np.mean([((it >= s) & (it <= s + span)).sum() >= 10 for s in st[:-2]])
    check('IMU samples inside every scan', covered > 0.98, '%.0f%% of scans have >= 10 IMU samples' % (100 * covered))

    print('\n== 5. FAST-LIO at rest')
    if len(odom_) > 20:
        d = odom_[-1, 1:4] - odom_[0, 1:4]
        exc = np.abs(odom_[:, 1:4] - odom_[:, 1:4].mean(axis=0)).max(axis=0)
        check('pose drift over window', np.linalg.norm(d) < 0.02 and exc.max() < 0.03,
              'end-start x/y/z %s m, max excursion %s m over %.0f s'
              % (np.round(d, 4), np.round(exc, 4), odom_[-1, 0] - odom_[0, 0]))
    else:
        check('FAST-LIO odometry', False, 'not running (%d samples)' % len(odom_))
    if a.truth and truth_:
        tz = float(np.mean([t[2] for t in truth_]))
        check('truth: base_link rests at spawn z', abs(tz - spawn_z) < 0.02, '%.3f m vs spawn_z %.3f' % (tz, spawn_z))

    bad = [r for r in results if not r[1]]
    print('\n%d checks, %d failed' % (len(results), len(bad)))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
