import sys, numpy as np, pandas as pd
B = np.array([-0.00475, 0.02329])
for set_name, files in (('s3', sys.argv[1:5]), ('s1', sys.argv[5:])):
    ent = []; dur = []; steps_in = []; steps_out = []; steps_clamp = []; steps_none = []; nep = 0; T = 0
    entd = []; npush_rows = 0
    for f in files:
        df = pd.read_csv(f, low_memory=False)
        df = df[(df.decision == 'ACCEPT') & (df.gap_hold.fillna(0) == 0)].dropna(subset=['fuel_xc', 'sent_xc'])
        t = df.ros_time.values; T += t[-1] - t[0]
        yaw = pd.to_numeric(df.fuel_yaw, errors='coerce').fillna(0).values
        off = np.stack([np.cos(yaw) * B[0] - np.sin(yaw) * B[1], np.sin(yaw) * B[0] + np.cos(yaw) * B[1]], 1)
        dp = np.stack([df.sent_xc - df.fuel_xc, df.sent_yc - df.fuel_yc], 1) + off
        code = df.code.astype(str).values
        push = np.array(['PUSH' in c for c in code]); clamp = np.array(['CLEARANCE_CLAMP' in c for c in code])
        st = np.linalg.norm(np.diff(dp, axis=0), axis=1)
        ok = np.diff(t) < 0.05
        p1 = push[1:] & ok
        steps_in += list(st[p1 & push[:-1]]); steps_clamp += list(st[clamp[1:] & clamp[:-1] & ok]); steps_none += list(st[~push[1:] & ~clamp[1:] & ~push[:-1] & ~clamp[:-1] & ok])
        e = np.nonzero(push[1:] & ~push[:-1] & ok)[0]
        x = np.nonzero(~push[1:] & push[:-1] & ok)[0]
        ent += list(st[e]); steps_out += list(st[x]); nep += len(e)
        entd += list(pd.to_numeric(df.clr_dmin, errors='coerce').values[e + 1])
        # durations
        starts = e + 1
        for s0 in starts:
            ends = x[x >= s0]
            if len(ends): dur.append(t[ends[0] + 1] - t[s0])
    q = lambda a, p: np.nanpercentile(a, p) if len(a) else np.nan
    print(set_name, 'flight %.0f s, PUSH episodes %d (%.1f/min), duration p50 %.2f p90 %.2f s, dmin at entry p50 %.3f' % (T, nep, 60 * nep / T, q(dur, 50), q(dur, 90), q(entd, 50)))
    print('  dp step per command (m): entry p50 %.3f p90 %.3f | exit p50 %.3f p90 %.3f | inside PUSH p50 %.4f p90 %.4f p99 %.3f | inside CLAMP p50 %.4f p90 %.4f p99 %.3f | none p90 %.4f p99 %.4f' % (
        q(ent, 50), q(ent, 90), q(steps_out, 50), q(steps_out, 90), q(steps_in, 50), q(steps_in, 90), q(steps_in, 99), q(steps_clamp, 50), q(steps_clamp, 90), q(steps_clamp, 99), q(steps_none, 90), q(steps_none, 99)))
    print('  sum of squared dp steps: entry %.2f exit %.2f inPUSH %.2f inCLAMP %.2f none %.2f' % tuple(np.nansum(np.square(a)) for a in (ent, steps_out, steps_in, steps_clamp, steps_none)))
