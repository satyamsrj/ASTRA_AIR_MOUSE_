#!/usr/bin/env python3
"""Verify simulated arenas and drones against the competition rules (context/competition_specs.yaml).

Usage (from the repo root):
  python3 catkin_ws/src/nidar_config/scripts/verify_competition_specs.py            # every arena + vehicle
  python3 .../verify_competition_specs.py --arena arina_nidar                        # one arena entry
  python3 .../verify_competition_specs.py --model path/to/model.sdf                  # a new, unregistered arena
  python3 .../verify_competition_specs.py --vehicles-only / --arenas-only

Arena checks (measured from the Gazebo collision geometry, 2 cm raster):
  footprint (wall bounding box) <= 15 x 15 m; wall height above the floor >= 8 ft (2.438 m);
  every place >= 0.6 m wide must be reachable from the entry through passages >= 1.0 m (a 1 m disk
  flooded from the entry; calibrated: >= 1.00 m passes, <= 0.98 m fails, 0.99 m depends on alignment);
  walls axis-aligned (modular grid); entry defined in mission_config (entry = exit).
  Room size 2 x 2 m is NOT measured automatically: check it by eye (MANUAL).
Vehicle checks: sim model mass <= 10 kg; collision radius fits a 1 m corridor; sim prop guards (WARN
when the model has none, PASS when the profile states vehicle.prop_guard_radius); the declared real drone (real_drone in the spec file): AUW, custom airframe, guards, fit.
Exit code 1 if any FAIL. numpy only (no scipy in the dev container).
"""
import argparse
import collections
import math
import os
import re
import struct
import sys
import xml.etree.ElementTree as ET

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..', '..', '..', '..'))
SPEC = os.path.join(REPO, 'context', 'competition_specs.yaml')
MISSION = os.path.join(REPO, 'catkin_ws', 'src', 'nidar_config', 'config', 'mission_config.yaml')
MODELS = os.path.join(REPO, 'catkin_ws', 'src', 'nidar_sim', 'models')
VEHICLE_SDF_DIRS = [
    os.path.join(REPO, 'simulation', 'px4_1162_overlay', 'Tools', 'simulation', 'gazebo-classic',
                 'sitl_gazebo-classic', 'models'),
    os.path.join(REPO, 'simulation', 'PX4-Autopilot-v1.16.2', 'Tools', 'simulation', 'gazebo-classic',
                 'sitl_gazebo-classic', 'models'),
    os.path.join(REPO, 'simulation', 'PX4-Autopilot-v1.14.3', 'Tools', 'simulation', 'gazebo-classic',
                 'sitl_gazebo-classic', 'models'),
]
RES = 0.02
results = []


def report(item, check, status, detail):
    results.append((item, check, status, detail))


# ----------------------------------------------------------------------------------- geometry --
def read_stl(path):
    data = open(path, 'rb').read()
    if data[:5] == b'solid' and b'facet' in data[:1024]:
        v = [list(map(float, m.groups())) for m in
             re.finditer(rb'vertex\s+(\S+)\s+(\S+)\s+(\S+)', data)]
        return np.array(v, dtype=float).reshape(-1, 3, 3)
    n = struct.unpack('<I', data[80:84])[0]
    rec = np.frombuffer(data[84:84 + n * 50], dtype=np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]))
    return rec['v'].astype(float).reshape(-1, 3, 3)


def box_tris(sx, sy, sz):
    c = np.array([[x, y, z] for x in (-sx / 2, sx / 2) for y in (-sy / 2, sy / 2) for z in (-sz / 2, sz / 2)])
    f = [(0, 1, 3), (0, 3, 2), (4, 6, 7), (4, 7, 5), (0, 4, 5), (0, 5, 1),
         (2, 3, 7), (2, 7, 6), (0, 2, 6), (0, 6, 4), (1, 5, 7), (1, 7, 3)]
    return np.array([[c[i], c[j], c[k]] for i, j, k in f])


def pose_of(el):
    p = el.find('pose')
    if p is None or not (p.text or '').strip():
        return np.zeros(6)
    return np.array([float(x) for x in p.text.split()][:6])


def apply_pose(tris, p):
    roll, pitch, yaw = p[3:6]
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    R = np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                  [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                  [-sp, cp * sr, cp * cr]])
    return tris @ R.T + p[:3]


def resolve_uri(uri):
    if uri.startswith('model://'):
        return os.path.join(MODELS, uri[len('model://'):])
    return uri


def model_tris(sdf_path, model_pose):
    root = ET.parse(sdf_path).getroot()
    model = root.find('model') if root.tag == 'sdf' else root
    out = []
    mp = pose_of(model)
    for link in model.findall('link'):
        lp = pose_of(link)
        for col in link.findall('collision'):
            cp = pose_of(col)
            g = col.find('geometry')
            if g is None:
                continue
            if g.find('mesh') is not None:
                m = g.find('mesh')
                path = resolve_uri(m.find('uri').text.strip())
                sc = m.find('scale')
                s = np.array([float(x) for x in sc.text.split()]) if sc is not None else np.ones(3)
                t = read_stl(path) * s
            elif g.find('box') is not None:
                t = box_tris(*[float(x) for x in g.find('box').find('size').text.split()])
            else:
                continue                       # plane / others: the world ground
            for p in (cp, lp, mp, model_pose):
                t = apply_pose(t, p)
            out.append(t)
    return np.concatenate(out) if out else np.zeros((0, 3, 3))


def sample_tris(tris):
    """Points on every triangle, spaced <= RES."""
    pts = []
    e = np.maximum.reduce([np.linalg.norm(tris[:, 1] - tris[:, 0], axis=1),
                           np.linalg.norm(tris[:, 2] - tris[:, 1], axis=1),
                           np.linalg.norm(tris[:, 0] - tris[:, 2], axis=1)])
    k = np.maximum(1, np.ceil(e / (RES * 0.7))).astype(int)
    for kk in np.unique(k):
        T = tris[k == kk]
        i, j = np.meshgrid(np.arange(kk + 1), np.arange(kk + 1))
        m = (i + j) <= kk
        a, b = i[m] / kk, j[m] / kk
        P = T[:, None, 0] + a[None, :, None] * (T[:, None, 1] - T[:, None, 0]) + \
            b[None, :, None] * (T[:, None, 2] - T[:, None, 0])
        pts.append(P.reshape(-1, 3))
    return np.concatenate(pts)


def floor_z(tris):
    n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    area = 0.5 * np.linalg.norm(n, axis=1)
    nz = n[:, 2] / np.maximum(2 * area, 1e-12)
    zc = tris[:, :, 2].mean(axis=1)
    zmin = tris[:, :, 2].min()
    m = (nz > 0.9) & (zc < zmin + 0.5)
    if area[m].sum() < 50.0:                      # no slab in the mesh: the world ground plane
        return 0.0, 'world ground (z 0)'
    zb = np.round(zc[m], 2)
    vals, inv = np.unique(zb, return_inverse=True)
    best = vals[np.argmax(np.bincount(inv, weights=area[m]))]
    return float(best), 'mesh slab top'


def bfs(mask, seeds):
    H, W = mask.shape
    seen = np.zeros_like(mask, dtype=bool)
    dq = collections.deque()
    for s in seeds:
        if 0 <= s[0] < H and 0 <= s[1] < W and mask[s] and not seen[s]:
            seen[s] = True
            dq.append(s)
    while dq:
        r, c = dq.popleft()
        for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            rr, cc = r + dr, c + dc
            if 0 <= rr < H and 0 <= cc < W and mask[rr, cc] and not seen[rr, cc]:
                seen[rr, cc] = True
                dq.append((rr, cc))
    return seen


def erode(mask, r):
    """Binary erosion by a disk of radius r cells (outside the array counts as blocked)."""
    H, W = mask.shape
    pad = np.zeros((H + 2 * r, W + 2 * r), dtype=bool)
    pad[r:r + H, r:r + W] = mask
    out = mask.copy()
    for dy in range(-r, r + 1):
        dx = int(math.floor(math.sqrt(max(r * r - dy * dy, 0))))
        # a row of the disk: AND of the shifted rows from -dx..dx, via a run-length test
        row = pad[r + dy:r + dy + H, :]
        cs = np.concatenate([np.zeros((H, 1), dtype=np.int32), np.cumsum(row, axis=1, dtype=np.int32)], axis=1)
        lo = np.arange(W) + r - dx
        win = cs[:, lo + 2 * dx + 1] - cs[:, lo]
        out &= win == 2 * dx + 1
    return out


def dilate(mask, r):
    return ~erode(~mask, r)


def run_lengths(free):
    """Per cell: length (cells) of the free run it belongs to, along axis 1."""
    out = np.zeros(free.shape, dtype=np.int32)
    for r in range(free.shape[0]):
        row = free[r]
        d = np.diff(np.concatenate([[0], row.astype(np.int8), [0]]))
        st, en = np.where(d == 1)[0], np.where(d == -1)[0]
        for a, b in zip(st, en):
            out[r, a:b] = b - a
    return out


# ------------------------------------------------------------------------------------- arena --
def check_arena(name, sdf_path, model_pose, entry, spec):
    A = spec['arena']
    item = 'arena ' + name
    tris = model_tris(sdf_path, model_pose)
    if not len(tris):
        report(item, 'geometry', 'FAIL', 'no mesh/box collision geometry in ' + sdf_path)
        return
    fz, fsrc = floor_z(tris)
    P = sample_tris(tris)
    P = P[P[:, 2] > fz + 0.05]                    # drop the slab / floor itself
    hmin = A['min_height_clearance_m']
    band = (P[:, 2] > fz + 0.30) & (P[:, 2] < fz + 2.0)
    W = P[band]
    if not len(W):
        report(item, 'walls', 'FAIL', 'no wall geometry between 0.3 and 2.0 m above the floor')
        return
    x0, y0 = W[:, 0].min(), W[:, 1].min()
    x1, y1 = W[:, 0].max(), W[:, 1].max()
    fx, fy = A['max_footprint_m']
    dx, dy = x1 - x0, y1 - y0
    ok = dx <= fx + 0.01 and dy <= fy + 0.01
    report(item, 'footprint <= %.0f x %.0f m' % (fx, fy), 'PASS' if ok else 'FAIL',
           '%.2f x %.2f m (x %.2f..%.2f, y %.2f..%.2f)' % (dx, dy, x0, x1, y0, y1))

    # wall height: per 2 cm cell occupied in the flight band, the highest geometry above it
    ix = lambda v, o: np.floor((v - o) / RES).astype(int)
    H, Wd = ix(y1, y0) + 1, ix(x1, x0) + 1
    occ = np.zeros((H, Wd), dtype=bool)
    occ[ix(W[:, 1], y0), ix(W[:, 0], x0)] = True
    top = np.full((H, Wd), -np.inf)
    inb = (P[:, 0] >= x0) & (P[:, 0] <= x1) & (P[:, 1] >= y0) & (P[:, 1] <= y1)
    Q = P[inb]
    np.maximum.at(top, (ix(Q[:, 1], y0), ix(Q[:, 0], x0)), Q[:, 2])
    hw = top[occ] - fz
    p10, med, mx = np.percentile(hw, 10), np.median(hw), hw.max()
    low = float((hw < hmin - 0.005).mean())
    ok = p10 >= hmin - 0.005
    report(item, 'wall height >= 8 ft (%.3f m)' % hmin, 'PASS' if ok else 'FAIL',
           'above floor (%s, z %.3f): p10 %.3f m, median %.3f m, max %.3f m; %.0f%% of wall cells below 8 ft'
           % (fsrc, fz, p10, med, mx, 100 * low))
    # The real arena is covered by a net at about the clearance height: walls far above it give the
    # simulated LiDAR features the venue will not have (e.g. the 8 m copy of the tough arena).
    if med > hmin + 0.30:
        report(item, 'walls not taller than the netted venue', 'WARN',
               'median wall %.2f m vs ~%.2f m under the net: the sim LiDAR sees wall the real one will not' % (med, hmin))

    # corridor width: reachable free cells, min free run along x / y
    occd = occ.copy()                              # seal 2 cm sampling gaps
    occd[1:, :] |= occ[:-1, :]
    occd[:-1, :] |= occ[1:, :]
    occd[:, 1:] |= occ[:, :-1]
    occd[:, :-1] |= occ[:, 1:]
    free = ~occd
    seeds = []
    if entry and 'center' in entry:
        hd = math.radians(entry.get('approach_heading_deg', 90.0))
        ex = entry['center']['x'] + 0.6 * math.cos(hd)
        ey = entry['center']['y'] + 0.6 * math.sin(hd)
        seeds.append((ix(ey, y0), ix(ex, x0)))
    else:
        seeds.append((H // 2, Wd // 2))
    reach = bfs(free, seeds)
    if reach.sum() < 1000:
        report(item, 'corridor width >= 1 m', 'FAIL', 'could not flood the interior from the entry seed')
        return
    wmin_req = A['min_corridor_width_m']
    # Passage test: a disk of the required width (2 cm raster tolerance) flooded from the entry
    # must reach every place that is at least 0.6 m wide; a place it cannot reach is only
    # accessible through a passage narrower than the rule. Walls are fattened 1 cell by the seal.
    rpass = int(round((wmin_req / 2 - 0.01) / RES)) - 1
    rplace = int(round(0.30 / RES)) - 1
    e_pass = erode(free, rpass)
    reach_pass = bfs(e_pass, seeds) if e_pass[seeds[0]] else np.zeros_like(e_pass)
    if not reach_pass.any():
        report(item, 'corridor width >= %.1f m' % wmin_req, 'FAIL', 'the entry itself is narrower than %.1f m' % wmin_req)
        return
    covered = dilate(reach_pass, rpass + 1)
    places = erode(free, rplace) & reach
    miss = places & ~covered
    comps, seen = [], np.zeros_like(miss)
    for r, c in zip(*np.where(miss)):
        if seen[r, c]:
            continue
        comp = bfs(miss & ~seen, [(r, c)])
        seen |= comp
        a = comp.sum() * RES * RES
        if a >= 0.10:
            rr, cc = np.where(comp)
            comps.append((a, x0 + cc.mean() * RES, y0 + rr.mean() * RES))
    comps.sort(reverse=True)
    rx = run_lengths(free)
    ry = run_lengths(free.T).T
    wloc = np.minimum(rx, ry) * RES + 2 * RES      # + the seal cell on each side
    wr = wloc[reach & erode(free, 2)]
    # Calibrated on synthetic doors (2026-11-22): >= 1.00 m always passes, <= 0.98 m always fails,
    # 0.99 m depends on raster alignment.
    detail = 'reachable free area %.1f m2, of which %.1f m2 through passages >= %.1f m; axis width p5 %.2f m, median %.2f m' % (
        reach.sum() * RES * RES, covered[reach].sum() * RES * RES, wmin_req,
        np.percentile(wr, 5), np.median(wr))
    if comps:
        worst = ', '.join('%.1f m2 near (%.2f, %.2f)' % c for c in comps[:6])
        report(item, 'corridor width >= %.1f m' % wmin_req, 'FAIL',
               '%d places >= 0.6 m wide are only reachable through a passage < %.1f m: %s; %s' % (
                   len(comps), wmin_req, worst, detail))
    else:
        report(item, 'corridor width >= %.1f m' % wmin_req, 'PASS', detail)

    # modular grid: vertical wall faces axis-aligned
    n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    ar = 0.5 * np.linalg.norm(n, axis=1)
    nn = n / np.maximum(2 * ar[:, None], 1e-12)
    vert = np.abs(nn[:, 2]) < 0.1
    ang = np.degrees(np.arctan2(np.abs(nn[vert, 1]), np.abs(nn[vert, 0])))
    aligned = (ang < 5) | (ang > 85)
    fr = float((ar[vert] * aligned).sum() / max(ar[vert].sum(), 1e-9))
    report(item, 'walls axis-aligned (modular grid)', 'PASS' if fr >= 0.95 else 'WARN',
           '%.0f%% of vertical wall area within 5 deg of x/y' % (100 * fr))
    report(item, 'entry = exit defined', 'PASS' if entry and 'center' in entry else 'FAIL',
           ('entry %s wall, centre (%.2f, %.2f), width %.2f m' % (entry.get('wall'), entry['center']['x'],
            entry['center']['y'], entry.get('width', float('nan')))) if entry and 'center' in entry
           else 'no entry block in mission_config')
    report(item, 'room size 2 x 2 m', 'MANUAL', 'not measured automatically; check the layout by eye')
    report(item, 'net on top', 'INFO', 'sim has no net/ceiling geometry; real LiDAR may see the net')


def check_survivors(name, entry, cfg):
    """Sim survivor placements (2026-11-28 survivor_rca): >= min_grid_line_m from the scoring grid
    lines, footprint disc clear of the walls (survivors.placement_check; survivor_placement.py).
    FAIL for an arena's own survivor_placements; WARN when it falls back to the legacy global
    survivors.placements list (not laid out for that arena)."""
    import survivor_placement as SP
    sv = cfg.get('survivors') or {}
    if not sv.get('enabled', False):
        return
    own = entry.get('survivor_placements')
    pl = own or sv.get('placements') or []
    if not pl:
        return
    pc = dict(sv.get('placement_check') or {})
    pc.pop('enforce', None)
    try:
        fn = SP.arena_entry_dist_fn(name, entry)
    except Exception as exc:
        fn = None
        report('arena ' + name, 'survivor walls', 'UNKNOWN', '%s: %s' % (type(exc).__name__, exc))
    rows, problems = SP.check_placements(pl, float(sv.get('grid_origin_x', -7.0)),
                                         float(sv.get('grid_origin_y', -7.0)),
                                         float(sv.get('grid_size', 2.0)), pc, fn)
    p = dict(SP.DEFAULTS)
    p.update({k: float(v) for k, v in pc.items() if k in SP.DEFAULTS})
    walls = [r['wall_d'] for r in rows if r['wall_d'] is not None]
    detail = '%d survivors (%s list): min grid-line distance %.3f m, min footprint clearance %s' % (
        len(rows), 'own' if own else 'global', min(r['grid_d'] for r in rows),
        '%.3f m (r %.2f m)' % (min(walls) - p['footprint_radius_m'], p['footprint_radius_m'])
        if walls else 'n/a')
    check = 'survivors >= %.2f m off grid lines, %.2f m clear of walls' % (
        p['min_grid_line_m'], p['wall_margin_m'])
    if problems:
        report('arena ' + name, check, 'FAIL' if own else 'WARN', '; '.join(problems) + '; ' + detail)
    else:
        report('arena ' + name, check, 'PASS', detail)


# ----------------------------------------------------------------------------------- vehicles --
def sdf_mass(path, depth=0):
    """Sum of <mass> in the SDF plus every <include>d model:// (recursively). Returns (kg, note)."""
    try:
        root = ET.parse(path).getroot()
    except Exception as e:
        return None, str(e)
    m = sum(float(x.text) for x in root.iter('mass') if x.text and x.text.strip())
    parts, missing = [], []
    for inc in root.iter('include'):
        u = inc.find('uri')
        if u is None or not (u.text or '').startswith('model://'):
            continue
        name = u.text.strip()[len('model://'):].split('/')[0]
        sub = None
        for d in VEHICLE_SDF_DIRS + [MODELS]:
            for f in ('model.sdf', name + '.sdf'):
                if os.path.isfile(os.path.join(d, name, f)):
                    sub = os.path.join(d, name, f)
                    break
            if sub:
                break
        if sub is None or depth > 4:
            missing.append(name)
            continue
        mm, _ = sdf_mass(sub, depth + 1)
        m += mm or 0.0
        parts.append('%s %.2f' % (name, mm or 0.0))
    note = ('incl. ' + ', '.join(parts)) if parts else ''
    if missing:
        note += '; NOT FOUND (not counted): ' + ', '.join(missing)
    return m, note


def find_vehicle_sdf(name):
    for d in VEHICLE_SDF_DIRS:
        p = os.path.join(d, name, name + '.sdf')
        if os.path.isfile(p):
            return p
    return None


def check_vehicles(cfg, spec):
    D, A = spec['drone'], spec['arena']
    w = A['min_corridor_width_m']
    veh = [(cfg['vehicle']['model'], cfg['vehicle'])]
    for k, prof in (cfg.get('vehicle_profiles') or {}).items():
        veh.append((k, dict(cfg['vehicle'], **(prof.get('vehicle') or {}))))
    for name, v in veh:
        item = 'sim vehicle ' + name
        p = find_vehicle_sdf(name)
        if p:
            m, note = sdf_mass(p)
            report(item, 'model mass <= %.0f kg' % D['max_auw_kg'],
                   'PASS' if m is not None and m <= D['max_auw_kg'] else 'FAIL',
                   '%.2f kg summed from %s %s' % (m, os.path.relpath(p, REPO), note))
        else:
            report(item, 'model mass <= %.0f kg' % D['max_auw_kg'], 'UNKNOWN', 'vehicle SDF not found')
        r = float(v.get('collision_radius', float('nan')))
        side = (w - 2 * r) / 2
        report(item, 'fits a %.1f m corridor' % w, 'PASS' if side > 0.10 else ('WARN' if side > 0 else 'FAIL'),
               'collision radius %.3f m -> %.3f m each side in a %.1f m corridor' % (r, side, w))
        g = v.get('prop_guard_radius')      # a profile whose sim model carries guard collisions (2026-11-25)
        if g is not None:
            report(item, 'prop guards', 'PASS', 'guard collision cylinders r %.3f m in the sim model' % float(g))
        else:
            report(item, 'prop guards', 'WARN', 'no guard geometry in the sim model (rules require guards on the real drone)')
    R = spec.get('real_drone') or {}
    item = 'real drone'
    auw = R.get('auw_kg_max')
    report(item, 'AUW <= %.0f kg' % D['max_auw_kg'],
           'UNKNOWN' if auw is None else ('PASS' if auw <= D['max_auw_kg'] else 'FAIL'),
           'declared max %s kg' % auw)
    rtf = R.get('commercial_rtf_airframe')
    report(item, 'not a commercial RTF airframe',
           'UNKNOWN' if rtf is None else ('PASS' if not rtf else 'FAIL'), R.get('airframe', ''))
    g = R.get('prop_guards_fitted')
    report(item, 'prop guards fitted', 'UNKNOWN' if g is None else ('PASS' if g else 'FAIL'),
           'required by the rules' + ('' if g is not None else '; not yet declared in competition_specs.yaml'))
    go = R.get('guard_outer_radius_m')
    r = go if go is not None else R.get('prop_circle_radius_m')
    if r is not None:
        side = (w - 2 * r) / 2
        st = 'PASS' if side > 0.10 else ('WARN' if side > 0 else 'FAIL')
        if go is None:
            st = 'UNKNOWN' if st == 'PASS' else st
        report(item, 'fits a %.1f m corridor' % w, st,
               '%s radius %.4f m -> %.3f m each side%s' % ('guard outer' if go is not None else 'prop circle', r, side,
                                                         '' if go is not None else ' (guards will make this smaller)'))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--arena', action='append', help='arena key under arenas: in mission_config (repeatable)')
    ap.add_argument('--model', help='model.sdf of an arena not yet in mission_config')
    ap.add_argument('--arenas-only', action='store_true')
    ap.add_argument('--vehicles-only', action='store_true')
    a = ap.parse_args()
    spec = yaml.safe_load(open(SPEC))
    cfg = yaml.safe_load(open(MISSION))
    cfg = cfg.get('nidar', cfg)
    arenas = cfg.get('arenas') or {}
    if not a.vehicles_only:
        if a.model:
            check_arena(os.path.basename(os.path.dirname(os.path.abspath(a.model))), a.model, np.zeros(6), None, spec)
        else:
            for k in (a.arena or list(arenas)):
                e = arenas[k]
                mn = e.get('model_name', k)
                mp = e.get('model_pose') or {}
                pose = np.array([mp.get(q, 0.0) for q in ('x', 'y', 'z', 'roll', 'pitch', 'yaw')], dtype=float)
                check_arena(k, os.path.join(MODELS, mn, 'model.sdf'), pose, e.get('entry'), spec)
                check_survivors(k, e, cfg)
    if not a.arenas_only and not a.model:
        check_vehicles(cfg, spec)
    w = max(len(i) for i, _, _, _ in results)
    c = max(len(x) for _, x, _, _ in results)
    print('| item | check | result | measured |\n|---|---|---|---|')
    for i, ch, st, d in results:
        print('| %s | %s | **%s** | %s |' % (i, ch, st, d))
    bad = [r for r in results if r[2] == 'FAIL']
    print('\n%d checks: %d FAIL, %d UNKNOWN, %d WARN, %d MANUAL' % (
        len(results), len(bad), sum(r[2] == 'UNKNOWN' for r in results),
        sum(r[2] == 'WARN' for r in results), sum(r[2] == 'MANUAL' for r in results)))
    sys.exit(1 if bad else 0)


if __name__ == '__main__':
    main()
