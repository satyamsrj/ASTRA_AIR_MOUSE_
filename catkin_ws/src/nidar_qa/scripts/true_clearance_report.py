#!/usr/bin/env python3
"""Per-run TRUE wall clearance from ground truth (sim only), against the real prop circle.

Usage:
  true_clearance_report.py --run <run_id> --arena <key> [--run ... --arena ...]
  true_clearance_report.py --batch-log <batch.log> [--batch-log ...]   (lines "run N arena X end ...,<run_id>,...")
  options: --json out.json

Per run (airborne part only, ground truth at 50 Hz from logs/runs/<id>/groundtruth.npz):
  min_clear   minimum of (centre-to-wall distance - prop radius); <= 0 is a CONTACT
  contacts    contact episodes (clearance <= 0, merged within 1 s), total contact seconds
  near_s      seconds with clearance < 0.10 m (the P1 target margin)
  t_min       flight time of the minimum, position there, horizontal speed there
"""
import argparse
import json
import os
import re
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import arena_clearance as AC  # noqa: E402

RUNS = os.path.join(AC.REPO, 'logs', 'runs')
NEAR = 0.10


def episodes(t, mask, gap=1.0):
    eps = []
    for i in np.where(mask)[0]:
        if eps and t[i] - eps[-1][1] <= gap:
            eps[-1][1] = t[i]
        else:
            eps.append([t[i], t[i]])
    return eps


def analyse(rid, field, r):
    g = np.load(os.path.join(RUNS, rid, 'groundtruth.npz'))['gt']
    t, x, y, z = g[:, 0], g[:, 1], g[:, 2], g[:, 3]
    air = z > z[:20].mean() + 0.30
    if air.sum() < 50:
        return {'run': rid, 'err': 'no airborne ground truth'}
    i0, i1 = np.where(air)[0][[0, -1]]
    s = slice(i0, i1 + 1)
    t, x, y = t[s], x[s], y[s]
    v = np.hypot(g[s, 4], g[s, 5])
    c = field.dist(x, y) - r
    dt = np.median(np.diff(t))
    k = int(np.argmin(c))
    ce = episodes(t, c <= 0.0)
    return {
        'run': rid, 'arena': field.arena,
        'flight_s': round(float(t[-1] - t[0]), 1),
        'min_clear': round(float(c[k]), 3),
        't_min': round(float(t[k] - t[0]), 1),
        'xy_min': [round(float(x[k]), 2), round(float(y[k]), 2)],
        'v_min': round(float(v[k]), 2),
        'contacts': len(ce),
        'contact_s': round(float(sum(e[1] - e[0] + dt for e in ce)), 1),
        'contact_list': [[round(float(e[0] - t[0]), 1), round(float(e[1] - e[0] + dt), 2)] for e in ce][:12],
        'near_s': round(float((c < NEAR).sum() * dt), 1),
        'pct_near': round(100.0 * float((c < NEAR).mean()), 1),
        'clear_p5': round(float(np.percentile(c, 5)), 3),
    }


def parse_batch_log(path):
    out = []
    for ln in open(path):
        m = re.match(r'run \d+ arena (\S+) end .*?(\d{8}_\d{6})', ln)
        if m:
            out.append((m.group(2), m.group(1)))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--run', action='append', default=[])
    ap.add_argument('--arena', action='append', default=[])
    ap.add_argument('--batch-log', action='append', default=[])
    ap.add_argument('--json')
    a = ap.parse_args()
    pairs = list(zip(a.run, a.arena))
    for b in a.batch_log:
        pairs += parse_batch_log(b)
    r = AC.prop_radius()
    fields, res = {}, []
    for rid, ar in pairs:
        if ar not in fields:
            fields[ar] = AC.ArenaField(ar)
        try:
            d = analyse(rid, fields[ar], r)
        except Exception as e:  # missing / broken run folder
            d = {'run': rid, 'arena': ar, 'err': str(e)[:120]}
        res.append(d)
        if 'err' in d:
            print('%s %-12s ERR %s' % (rid, ar, d['err']))
        else:
            print('%s %-12s min_clear %+.3f m at %5.1f s (%.2f,%.2f) v %.2f | contacts %d (%.1f s) | <%.2f m: %.1f s (%.1f%%)'
                  % (rid, ar, d['min_clear'], d['t_min'], d['xy_min'][0], d['xy_min'][1], d['v_min'],
                     d['contacts'], d['contact_s'], NEAR, d['near_s'], d['pct_near']), flush=True)
    ok = [d for d in res if 'err' not in d]
    if ok:
        print('\nprop radius %.4f m | runs %d | runs with contact %d | total contact episodes %d | min clearance median %+.3f, worst %+.3f'
              % (r, len(ok), sum(d['contacts'] > 0 for d in ok), sum(d['contacts'] for d in ok),
                 float(np.median([d['min_clear'] for d in ok])), min(d['min_clear'] for d in ok)))
    if a.json:
        json.dump(res, open(a.json, 'w'), indent=1)


if __name__ == '__main__':
    main()
