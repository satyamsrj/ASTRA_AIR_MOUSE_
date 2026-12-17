#!/usr/bin/env python3
"""Summarise one replay_planner.sh run: FUEL planning time and per-process compute.

    tools/lio_replay/score_planner.py <out_dir> [<out_dir> ...]

From fuel.log: every "Total time: <s>" (one per exploration plan), "plan fail", the replan causes
and "Triggered". From proc.csv (1 Hz wall clock): CPU % of one core (mean / p90 / max) and peak RSS
per process, mean load per core, peak temperature.
"""
import csv, os, re, sys
import numpy as np


def pct(a, q):
    return float(np.percentile(a, q)) if len(a) else float('nan')


def score(d):
    log = open(os.path.join(d, 'fuel.log'), errors='replace').read()
    total = np.array([float(x) for x in re.findall(r'Total time: ([0-9.eE+-]+)', log)])
    out = ['== %s' % os.path.basename(os.path.normpath(d))]
    out.append('plans %d | planning time s: median %.2f p90 %.2f max %.2f | plan fail %d | '
               'replans: periodic %d, cluster covered %d, traj done %d, collision %d | triggered %d'
               % (len(total), pct(total, 50), pct(total, 90), total.max() if len(total) else float('nan'),
                  log.count('plan fail'), log.count('Replan: periodic'), log.count('Replan: cluster covered'),
                  log.count('Replan: traj fully executed'), log.count('Replan: collision'),
                  log.count('Triggered!')))
    rows = list(csv.DictReader(open(os.path.join(d, 'proc.csv'))))
    for n in ('fastlio_mapping', 'exploration_node', 'traj_server', 'rosbag'):
        c = np.array([float(r[n + '_cpu']) for r in rows if r.get(n + '_cpu')])
        m = [float(r[n + '_rss_mb']) for r in rows if r.get(n + '_rss_mb')]
        if len(c):
            out.append('  %-17s CPU %% of a core: mean %5.1f p90 %5.1f max %5.1f | RSS max %5.0f MB'
                       % (n, c.mean(), pct(c, 90), c.max(), max(m)))
    loads = [list(map(float, r['cores'].split())) for r in rows if r.get('cores')]
    if loads:
        w = min(map(len, loads))
        L = np.array([l[:w] for l in loads])
        out.append('  cores mean %%: %s | max core p90 %.0f%%' % (
            ' '.join('%.0f' % v for v in L.mean(0)), max(pct(L[:, k], 90) for k in range(w))))
    t = [float(r['temp_c']) for r in rows if r.get('temp_c') not in (None, '', 'nan')]
    out.append('  temp max %s | samples %d (%.0f s)' % ('%.1f C' % max(t) if t else 'n/a', len(rows), len(rows)))
    return '\n'.join(out)


if __name__ == '__main__':
    for d in sys.argv[1:]:
        print(score(d))
