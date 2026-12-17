"""WS-2 step 1: which guard mechanism carries the near-wall command jerk (s1, s3 CSVs).
Components (all m/s^3, horizontal, 50 Hz resample, 0.2 s MA after each derivative like smooth_metrics):
  fuel   : d2(fuel_v)                         (reference: FUEL's own command)
  sent   : d2(sent_v) + d(sent_a) + Kp*d2(dp) (total sent command, crude PX4 model)
  dv_n/dv_t : d2 of (sent_v - fuel_v) along / across the wall normal  (vel cap, rear cap, FF vel limiter)
  brake  : d(brake accel)
  da     : d(sent_a - brake - d(fuel_v))      (accel ramp + FF cap + FF jerk limiter)
  dp_*   : Kp * d2(sent_p - fuel_p), split by row code PUSH / CLAMP / other (blend + cap_displacement)
"""
import sys, glob, numpy as np, pandas as pd
FS = 50.0; W = 11; KP = 0.6
B = np.array([-0.00475, 0.02329])
def ma(x):
    k = np.ones(W) / W
    xp = np.pad(x, ((W // 2, W // 2),) + ((0, 0),) * (x.ndim - 1), mode='edge')
    if x.ndim == 1:
        return np.convolve(xp, k, 'valid')
    return np.stack([np.convolve(xp[:, i], k, 'valid') for i in range(x.shape[1])], 1)
def d(x):
    return ma(np.gradient(x, 1 / FS, axis=0))
def load(f):
    df = pd.read_csv(f, low_memory=False)
    df = df[(df.decision == 'ACCEPT') & (df.gap_hold.fillna(0) == 0)].copy()
    df = df.dropna(subset=['fuel_vxc', 'sent_vxc', 'sent_axc', 'clr_dmin'])
    for c in ('clr_brake_ax', 'clr_brake_ay', 'clr_nx', 'clr_ny', 'fuel_yaw', 'sent_yaw'):
        df[c] = pd.to_numeric(df[c], errors='coerce').fillna(0.0)
    df = df.sort_values('ros_time').drop_duplicates('ros_time')
    return df
COMPS = ['fuel', 'sent', 'dv', 'dp', 'dv_n', 'dv_t', 'brake', 'da', 'dp_push', 'dp_clamp', 'dp_other']
def analyse(f):
    df = load(f)
    t = df.ros_time.values
    seg = np.concatenate([[0], np.cumsum(np.diff(t) > 0.1)])
    res = {k: [0.0, 0.0] for k in COMPS}   # [energy near wall, energy all]
    nn = [0, 0]; rowshare = {}
    for sid in np.unique(seg):
        s = df[seg == sid]
        if len(s) < 200:
            continue
        ts = s.ros_time.values
        tt = np.arange(ts[0], ts[-1], 1 / FS)
        I = lambda c: np.interp(tt, ts, s[c].astype(float).values)
        fv = np.stack([I('fuel_vxc'), I('fuel_vyc')], 1)
        sv = np.stack([I('sent_vxc'), I('sent_vyc')], 1)
        sa = np.stack([I('sent_axc'), I('sent_ayc')], 1)
        br = np.stack([I('clr_brake_ax'), I('clr_brake_ay')], 1)
        yaw_f = I('fuel_yaw'); yaw_s = I('sent_yaw')
        off = np.stack([np.cos(yaw_f) * B[0] - np.sin(yaw_f) * B[1], np.sin(yaw_f) * B[0] + np.cos(yaw_f) * B[1]], 1)
        dp = np.stack([I('sent_xc') - I('fuel_xc'), I('sent_yc') - I('fuel_yc')], 1) + off
        nb = np.stack([I('clr_nx'), I('clr_ny')], 1)
        nc = np.stack([np.cos(yaw_s) * nb[:, 0] - np.sin(yaw_s) * nb[:, 1], np.sin(yaw_s) * nb[:, 0] + np.cos(yaw_s) * nb[:, 1]], 1)
        nc /= np.maximum(np.linalg.norm(nc, axis=1), 1e-9)[:, None]
        dmin = I('clr_dmin')
        code = s.code.astype(str).values
        idx = np.clip(np.searchsorted(ts, tt), 0, len(ts) - 1)
        cd = code[idx]
        push = np.char.find(cd.astype(str), 'PUSH') >= 0
        clamp = np.char.find(cd.astype(str), 'CLAMP') >= 0 & ~push
        clamp = (np.char.find(cd.astype(str), 'CLEARANCE_CLAMP') >= 0) & ~push
        # widen the masks by 0.5 s so the derivative spikes at entry/exit stay with the mechanism
        def widen(m, k=25):
            return np.convolve(m.astype(float), np.ones(2 * k + 1), 'same') > 0
        pushw, clampw = widen(push), widen(clamp) & ~widen(push)
        dv = sv - fv
        dvn = (dv * nc).sum(1)
        dvt = dv - dvn[:, None] * nc
        # the normal changes from scan to scan; to avoid jerk from n flips, differentiate the
        # projections of dv on fixed world axes after splitting: use dv_n*n and dv_t vectors
        dvn_v = dvn[:, None] * nc
        J = {}
        J['fuel'] = d(d(ma(fv)))
        J['sent'] = d(d(ma(sv))) + d(ma(sa)) + KP * d(d(ma(dp)))
        J['dv_n'] = d(d(ma(dvn_v)))
        J['dv_t'] = d(d(ma(dvt)))
        J['brake'] = d(ma(br))
        J['dv'] = d(d(ma(dv)))
        J['dp'] = KP * d(d(ma(dp)))
        J['da'] = d(ma(sa - br) - d(ma(fv)))
        jdp = KP * d(d(ma(dp)))
        J['dp_push'] = jdp * pushw[:, None]
        J['dp_clamp'] = jdp * clampw[:, None]
        J['dp_other'] = jdp * (~pushw & ~clampw)[:, None]
        near = dmin < 0.85
        urg = np.interp(tt, ts, s.clr_brake_urgent.fillna(0).astype(float).values) > 0.5
        rcap = np.interp(tt, ts, s.clr_rear_cap.fillna(0).astype(float).values) > 0.5 if 'clr_rear_cap' in s else np.zeros(len(tt), bool)
        brk = np.linalg.norm(br, axis=1) > 0.02
        capn = dvn > 0.02           # sent less toward the wall than FUEL (cap / limiter restore)
        tmod = (np.linalg.norm(dvt, axis=1) > 0.02) | (dvn < -0.02)
        cats = [('PUSH', push), ('CLAMP', clamp), ('brake_urgent', urg & brk), ('brake', brk),
                ('rear_cap', rcap), ('vel_cap(normal)', capn), ('ff_limiter/tangential', tmod),
                ('unmodified', np.ones(len(tt), bool))]
        js = (J['sent'] ** 2).sum(1); jf = (J['fuel'] ** 2).sum(1)
        taken = np.zeros(len(tt), bool)
        for name, m in cats:
            m = m & ~taken; taken |= m
            a = rowshare.setdefault(name, [0, 0.0, 0.0, {}])
            a[0] += m.sum(); a[1] += js[m].sum(); a[2] += jf[m].sum()
            for kk in ('dv', 'brake', 'da', 'dp'):
                a[3][kk] = a[3].get(kk, 0.0) + (J[kk] ** 2).sum(1)[m].sum()
        for k in COMPS:
            e = (J[k] ** 2).sum(1)
            res[k][0] += e[near].sum(); res[k][1] += e.sum()
        nn[0] += near.sum(); nn[1] += len(tt)
    return res, nn, rowshare
files = sys.argv[1:]
tot = {k: [0.0, 0.0] for k in COMPS}; N = [0, 0]; RS = {}
for f in files:
    r, nn, rs = analyse(f)
    for k, v in rs.items():
        a = RS.setdefault(k, [0, 0.0, 0.0, {}]); a[0] += v[0]; a[1] += v[1]; a[2] += v[2]
        for kk, e in v[3].items(): a[3][kk] = a[3].get(kk, 0.0) + e
    for k in COMPS:
        tot[k][0] += r[k][0]; tot[k][1] += r[k][1]
    N[0] += nn[0]; N[1] += nn[1]
    print(f.split('_')[-1], 'near%%=%.0f' % (100 * nn[0] / nn[1]), ' '.join('%s=%.2f' % (k, np.sqrt(r[k][0] / max(nn[0], 1))) for k in COMPS))
print('ALL files=%d samples=%d near-wall=%.1f%%' % (len(files), N[1], 100 * N[0] / N[1]))
print('%-9s %10s %10s %12s' % ('comp', 'rms_near', 'rms_all', 'near_share%'))
for k in COMPS:
    print('%-9s %10.3f %10.3f %12.1f' % (k, np.sqrt(tot[k][0] / N[0]), np.sqrt(tot[k][1] / N[1]), 100 * tot[k][0] / max(tot[k][1], 1e-12)))
mods = ['dv', 'brake', 'da', 'dp_push', 'dp_clamp', 'dp_other']
sm = sum(tot[k][0] for k in mods)
print('guard-modification jerk energy near walls, share by mechanism:')
for k in sorted(mods, key=lambda k: -tot[k][0]):
    print('  %-9s %5.1f %%' % (k, 100 * tot[k][0] / sm))

ts_ = sum(v[1] for v in RS.values()); n_ = sum(v[0] for v in RS.values())
print('sent-command jerk energy by row type (priority order):')
print('  %-22s %7s %8s %9s %9s' % ('type', 'time%', 'Jshare%', 'rms_sent', 'rms_fuel'))
for k, v in RS.items():
    print('  %-22s %7.1f %8.1f %9.2f %9.2f   ' % (k, 100 * v[0] / n_, 100 * v[1] / ts_, np.sqrt(v[1] / max(v[0], 1)), np.sqrt(v[2] / max(v[0], 1))) + ' '.join('%s=%.2f' % (kk, np.sqrt(e / max(v[0], 1))) for kk, e in v[3].items()))
