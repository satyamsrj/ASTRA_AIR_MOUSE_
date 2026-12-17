#!/usr/bin/env python3
"""Score replayed (or online) FAST-LIO odometry against Gazebo truth for one run.

    tools/lio_replay/score_lio.py <run bundle dir> <replay out_dir> [<replay out_dir> ...]
    tools/lio_replay/score_lio.py <run bundle dir> online      # the bundle's own lio stream

Truth is the bundle's groundtruth.npz (world ENU); FAST-LIO is camera_init
(cx = world_y + 9.5, cy = -world_x). A constant offset (median over the first 30 s airborne) is
removed, so the scores are drift and slides, not frame alignment. FAST-LIO's body is the LiDAR's
IMU, so truth (base_link) is first moved to that point with the flight's own EKF2_EV_POS_* and the
true yaw: a constant offset cannot remove a lever arm, which turns with the yaw (0.024 m on the
Mid-360, 0.10 m on the belly-mounted Airy / JT128 of 2026-10-23). Reported per source:
  med / p90 / max horizontal error (m), the max inside the wall-stub room (world x -2.6..0.5,
  y 2.0..4.6, where 4 of 6 recorded slides happened), "jumps" (error growing > 0.4 m within 5 s),
  and, for replays, flow-gate trips and back-face rejections from fast_lio.log.
"""
import glob, os, re, sys
import numpy as np

ROOM = (-2.6, 0.5, 2.0, 4.6)


def load_replay(d):
    import rosbag
    t, x, y = [], [], []
    for _, m, _ in rosbag.Bag(os.path.join(d, 'odom.bag')).read_messages(topics=['/replay/odometry']):
        t.append(m.header.stamp.to_sec()); x.append(m.pose.pose.position.x); y.append(m.pose.pose.position.y)
    return np.array(t), np.array(x), np.array(y)


def lever_arm(run):
    """FAST-LIO's body in base_link (FLU x, y), from the flight's EKF2_EV_POS_X/Y (FRD); 0 if unknown."""
    try:
        from pyulog import ULog
        p = ULog(sorted(glob.glob(os.path.join(run, 'raw', '*.ulg')))[0], []).initial_parameters
        return float(p.get('EKF2_EV_POS_X', 0.0)), -float(p.get('EKF2_EV_POS_Y', 0.0))
    except Exception:
        return 0.0, 0.0


def score(run, t, x, y):
    G = np.load(os.path.join(run, 'groundtruth.npz'))
    gt = G['gt']
    tg, wx, wy, wz = gt[:, 0] + 0.03, gt[:, 1], gt[:, 2], gt[:, 3]
    bx, by = lever_arm(run)
    if (bx or by) and 'att' in G.files:
        att = G['att']
        psi = np.interp(gt[:, 0], att[:, 0], np.unwrap(np.pi / 2 - att[:, 5]))   # ENU yaw
        wx = wx + np.cos(psi) * bx - np.sin(psi) * by
        wy = wy + np.sin(psi) * bx + np.cos(psi) * by
    air = wz > 0.8
    t0 = tg[air][0] if air.any() else tg[0]
    m = (t >= t0) & (t <= tg[air][-1] if air.any() else tg[-1])
    t, x, y = t[m], x[m], y[m]
    cx = np.interp(t, tg, wy + 9.5); cy = np.interp(t, tg, -wx)
    ex, ey = x - cx, y - cy
    first = t < t0 + 30
    ex -= np.median(ex[first]); ey -= np.median(ey[first])
    e = np.hypot(ex, ey)
    wxi, wyi = -cy, cx - 9.5
    room = (wxi > ROOM[0]) & (wxi < ROOM[1]) & (wyi > ROOM[2]) & (wyi < ROOM[3])
    jumps, k = 0, 0
    while k < len(t):
        w = (t > t[k]) & (t <= t[k] + 5.0)
        if w.any() and e[w].max() - e[k] > 0.4:
            jumps += 1
            k = np.searchsorted(t, t[k] + 5.0)
        else:
            k += 1
    return dict(n=len(t), med=np.median(e), p90=np.percentile(e, 90), max=e.max(),
                room_max=e[room].max() if room.any() else float('nan'), room_s=room.sum() / 10.0,
                jumps=jumps)


def log_counts(d):
    p = os.path.join(d, 'fast_lio.log')
    if not os.path.exists(p):
        return ''
    txt = open(p, errors='ignore').read()
    trips = len(re.findall(r'\[FLOWGATE\] t=[\d.]+ FAST-LIO and flow disagree', txt))
    bf = [int(v) for v in re.findall(r' bf=(\d+)', txt)]
    return 'gate trips %d, back-face rejections/scan mean %.1f' % (trips, np.mean(bf) if bf else 0.0)


def main():
    run = sys.argv[1]
    for src in sys.argv[2:]:
        if src == 'online':
            lio = np.load(os.path.join(run, 'streams.npz'), allow_pickle=True)['lio']
            r = score(run, lio[:, 0], lio[:, 1], lio[:, 2]); extra = 'online (as flown)'
        else:
            r = score(run, *load_replay(src))
            pf = os.path.join(src, 'params.txt')
            extra = (open(pf).read().strip().replace('\n', ' ') or 'defaults') + ' | ' + log_counts(src)
        print('%-22s n=%5d err med %.2f p90 %.2f max %.2f | room max %.2f (%.0f s) | jumps %d | %s' % (
            os.path.basename(src.rstrip('/')), r['n'], r['med'], r['p90'], r['max'], r['room_max'],
            r['room_s'], r['jumps'], extra))


if __name__ == '__main__':
    main()
