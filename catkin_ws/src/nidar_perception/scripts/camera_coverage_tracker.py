#!/usr/bin/env python3
"""Camera coverage tracker: which mapped floor the survivor camera has actually framed.

Why (nidar_analysis/survivor_rca/report.md, 28 Nov 2026): the LiDAR maps 87-98 % of the arena but
the camera is never aimed at 21-36 % of it. FUEL plans for a 360 deg LiDAR, the nose follows the
path, and nothing tracked what the camera had seen. This node tracks it, on the same 2-D map the
mission uses, and proposes viewpoints that would frame what is still unseen.

Model (ported from survivor_rca/camera_coverage.py, same test that separated confirmed from missed
survivors there):
  * candidate cells: a 0.25 m lattice over the map frame; a cell is a candidate when its centre is
    known-free on the occupancy grid and no occupied cell lies within cell_clearance_m (the
    survivor placement rule keeps people >= 0.49 m from walls; the study used 0.45 m from the TRUE
    wall faces; mapped walls are thickened by 0.07 m median / 0.19 m p99 (run 20261127_213153),
    so the default on the map is 0.30 m);
  * reachable = in the same free-space component as the drone: lattice cells whose centre is
    free with no occupied cell within reach_clearance_m, joined to their 8 neighbours when the
    segment between the centres is free on the grid (a thin wall between two corridors does not
    connect them);
  * a cell is FRAMED on a tick when a person-sized target there -- a vertical segment
    target_z_min_m..target_z_max_m above the floor plus its two edges +-target_half_width_m at
    mid height, perpendicular to the view -- projects fully inside the image with margin_px,
    spans >= min_box_px vertically, lies <= max_range_m away horizontally (min_range_m, default
    0, is an optional extra gate; the framing itself rules out close cells), and the centre and
    both edges are in 2-D line of sight on the occupancy grid (unknown = blocking);
  * a cell counts as framed once it has been framed on >= min_ticks ticks (the detector needs
    three detections to confirm a survivor).

Inputs: the occupancy grid (default /map_2d, nav_msgs/OccupancyGrid, frame `world`), the camera
pose from TF (map frame <- camera_link: x optical axis, y left, z up, the frame
survivor_detector.py back-projects in), intrinsics from camera_info (fallback: the configured
FOV). Ticks run at tick_hz (5 Hz = detector rate).

Outputs, std_msgs/String JSON at publish_hz (no new message types):
  /camera_coverage/status {"t", "frame", "free_cells", "framed_cells", "framed_pct",
                           "reachable_unframed"}
  /camera_coverage/goals  {"t", "frame", "goals": [{"x", "y", "yaw", "gain", "tx", "ty"}, ...]}
Goal coordinates are in output_frame (default camera_init: x north, y west, the frame the mission
tree's routes, pose cache and wall map use); "frame" says which frame was actually used (the map
frame if the TF to output_frame is missing). yaw is the heading (rad, output frame) that faces
the target (tx, ty); gain = unframed cells the framed test passes from that pose with the
camera's mount pitch (from the base_link -> camera_link TF, so the simulation's 25 deg SDF chain
and the real drone's hardware.yaml mount are used as they are; config fallback), level body, at
the current camera height.

Everything below the ROS section is ROS-free and unit-tested (test/test_camera_coverage.py).
Cost is capped per tick (max_cells_per_tick = line-of-sight checks, nearest first) and per goal
pass (max_gain_evals, goal_budget_s).
"""
import json
import math
import threading
import time

import numpy as np

UNKNOWN, FREE, OCC = 2, 0, 1


# ------------------------------------------------------------------------------------ core
class Intrinsics(object):
    def __init__(self, fx, fy, cx, cy, width, height):
        self.fx, self.fy, self.cx, self.cy = float(fx), float(fy), float(cx), float(cy)
        self.w, self.h = int(width), int(height)

    @classmethod
    def from_fov(cls, width, height, hfov_rad):
        f = (width / 2.0) / math.tan(hfov_rad / 2.0)
        return cls(f, f, width / 2.0, height / 2.0, width, height)

    def __repr__(self):
        return 'Intrinsics(fx %.1f fy %.1f cx %.1f cy %.1f %dx%d)' % (
            self.fx, self.fy, self.cx, self.cy, self.w, self.h)


def camera_rotation(yaw, pitch_down, roll=0.0):
    """camera_link (x optical axis, y left, z up) -> map rotation for a level body:
    Rz(yaw) Ry(pitch) Rx(roll); ROS convention, positive pitch turns +x towards -z (lens down)."""
    cy_, sy = math.cos(yaw), math.sin(yaw)
    cp, sp = math.cos(pitch_down), math.sin(pitch_down)
    cr, sr = math.cos(roll), math.sin(roll)
    Rz = np.array([[cy_, -sy, 0.0], [sy, cy_, 0.0], [0.0, 0.0, 1.0]])
    Ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    Rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    return Rz.dot(Ry).dot(Rx)


def quat_to_R(x, y, z, w):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def project(R, c, P, K):
    """Map points P (N x 3) seen from a camera at c with camera_link->map rotation R ->
    (u, v, depth). Upright image: u grows to the right (-y), v grows down (-z). The sim image is
    rolled 180 deg; the framed test is symmetric about the image centre, so it does not care."""
    d = (P - c).dot(R)                      # rows = R^T (p - c), camera_link coordinates
    fwd = d[:, 0]
    with np.errstate(divide='ignore', invalid='ignore'):
        u = K.cx - K.fx * d[:, 1] / fwd
        v = K.cy - K.fy * d[:, 2] / fwd
    return u, v, fwd


class OccGrid(object):
    """2-D occupancy grid in its own frame. state: FREE / OCC / UNKNOWN (row = y, col = x)."""

    def __init__(self, state, res, ox, oy):
        self.state = np.asarray(state, dtype=np.uint8)
        self.block = self.state != FREE        # unknown counts as blocking
        self.res, self.ox, self.oy = float(res), float(ox), float(oy)
        self.h, self.w = self.state.shape

    @classmethod
    def from_values(cls, values, width, height, res, ox, oy, occ_thresh=50, free_thresh=25):
        v = np.asarray(values, dtype=np.int16).reshape(height, width)
        st = np.full(v.shape, UNKNOWN, np.uint8)
        st[(v >= 0) & (v <= free_thresh)] = FREE
        st[v >= occ_thresh] = OCC
        return cls(st, res, ox, oy)

    def ij(self, x, y):
        j = np.floor((np.asarray(x) - self.ox) / self.res).astype(np.int64)
        i = np.floor((np.asarray(y) - self.oy) / self.res).astype(np.int64)
        ok = (i >= 0) & (i < self.h) & (j >= 0) & (j < self.w)
        return i, j, ok

    def lookup(self, x, y, grid, outside):
        i, j, ok = self.ij(x, y)
        out = np.full(np.shape(i), outside, dtype=grid.dtype)
        out[ok] = grid[i[ok], j[ok]]
        return out

    def is_free(self, x, y):
        return self.lookup(x, y, self.state, UNKNOWN) == FREE

    def blocked(self, x, y):
        return self.lookup(x, y, self.block, True)

    def disk(self, radius):
        n = int(math.ceil(radius / self.res))
        di, dj = np.mgrid[-n:n + 1, -n:n + 1]
        keep = np.hypot(di, dj) * self.res <= radius + 1e-9
        return di[keep], dj[keep]

    def clear_of(self, x, y, radius, grid):
        """True where no `grid` cell lies within radius of (x, y); outside the map counts as hit."""
        x, y = np.asarray(x, float), np.asarray(y, float)
        if x.size == 0:
            return np.zeros(0, bool)
        di, dj = self.disk(radius)
        i, j, _ = self.ij(x, y)
        I = i[:, None] + di[None, :]
        J = j[:, None] + dj[None, :]
        ok = (I >= 0) & (I < self.h) & (J >= 0) & (J < self.w)
        hit = np.ones(I.shape, bool)
        hit[ok] = grid[I[ok], J[ok]]
        return ~hit.any(axis=1)


def los_free(grid, ax, ay, bx, by, step=0.05, skip_start=0.15):
    """2-D line of sight from (ax, ay) (scalars or arrays) to every (bx, by): no blocking cell
    (occupied or unknown) on the segment. The first skip_start metres are ignored (the drone's
    own cell is often unknown/inflated), the end point is included."""
    bx, by = np.asarray(bx, float), np.asarray(by, float)
    if bx.size == 0:
        return np.zeros(0, bool)
    ax = np.broadcast_to(np.asarray(ax, float), bx.shape)
    ay = np.broadcast_to(np.asarray(ay, float), bx.shape)
    L = np.hypot(bx - ax, by - ay)
    step = min(float(step), 0.5 * grid.res)   # never step over a one-cell wall
    n = int(math.ceil(float(L.max()) / step)) + 1
    s = np.linspace(0.0, 1.0, max(n, 2))[None, :]
    X = ax[:, None] + (bx - ax)[:, None] * s
    Y = ay[:, None] + (by - ay)[:, None] * s
    hit = grid.blocked(X, Y)
    hit &= (s * L[:, None]) >= skip_start
    return ~hit.any(axis=1)


DEFAULTS = dict(
    cell_size_m=0.25, cell_clearance_m=0.30, reach_clearance_m=0.20,
    target_z_min_m=0.10, target_z_max_m=1.03, target_half_width_m=0.25,
    margin_px=6, min_box_px=20, min_range_m=0.0, max_range_m=8.0, min_ticks=3,
    floor_z=0.0, los_step_m=0.05, los_skip_m=0.15, max_cells_per_tick=400,
    goal_max=10, goal_radius_min_m=1.9, goal_radius_max_m=3.0, goal_radii_count=3,
    goal_angles=12, goal_clearance_m=0.50, cluster_radius_m=1.0, max_clusters=15,
    max_vp_per_cluster=8, max_gain_evals=60,
)


def framed_cells(grid, R, c, X, Y, K, p, with_los=True, max_los=None):
    """Framed test for one camera pose over cells (X, Y) (floor positions, map frame).
    R: camera_link -> map rotation, c: camera position (map frame), K: Intrinsics,
    p: dict with the DEFAULTS keys. max_los: at most this many cells (the nearest) that pass the
    image test get the line-of-sight check; the rest count as not framed this time.
    Returns a bool mask."""
    X, Y = np.asarray(X, float), np.asarray(Y, float)
    n = X.size
    if n == 0:
        return np.zeros(0, bool)
    dx, dy = X - c[0], Y - c[1]
    r = np.hypot(dx, dy)
    ok = (r >= p['min_range_m']) & (r <= p['max_range_m'])
    idx = np.flatnonzero(ok)
    if idx.size == 0:
        return np.zeros(n, bool)
    x, y, rr = X[idx], Y[idx], np.maximum(r[idx], 1e-6)
    ux, uy = -dy[idx] / rr, dx[idx] / rr          # horizontal, perpendicular to the view line
    fz = p['floor_z']
    zb, zt = fz + p['target_z_min_m'], fz + p['target_z_max_m']
    zm = 0.5 * (zb + zt)
    hw = p['target_half_width_m']
    m = len(idx)
    P = np.empty((4 * m, 3))
    P[0:m, 0], P[0:m, 1], P[0:m, 2] = x, y, zb
    P[m:2 * m, 0], P[m:2 * m, 1], P[m:2 * m, 2] = x, y, zt
    P[2 * m:3 * m, 0], P[2 * m:3 * m, 1], P[2 * m:3 * m, 2] = x + ux * hw, y + uy * hw, zm
    P[3 * m:, 0], P[3 * m:, 1], P[3 * m:, 2] = x - ux * hw, y - uy * hw, zm
    u, v, f = project(R, np.asarray(c, float), P, K)
    mg = p['margin_px']
    with np.errstate(invalid='ignore'):
        inm = (f > 0.05) & (u >= mg) & (u < K.w - mg) & (v >= mg) & (v < K.h - mg)
    inm = inm.reshape(4, m).all(axis=0)
    vb, vt = v[0:m], v[m:2 * m]
    with np.errstate(invalid='ignore'):
        inm &= np.abs(vb - vt) >= p['min_box_px']
    sel = np.flatnonzero(inm)
    out = np.zeros(n, bool)
    if sel.size == 0:
        return out
    if max_los is not None and sel.size > int(max_los):
        sel = sel[np.argsort(rr[sel], kind='stable')[:int(max_los)]]
    if with_los:
        st, sk = p['los_step_m'], p['los_skip_m']
        xs, ys = x[sel], y[sel]
        exs, eys = ux[sel] * hw, uy[sel] * hw
        L = los_free(grid, c[0], c[1], xs, ys, st, sk)
        if L.any():
            s2 = np.flatnonzero(L)
            L2 = los_free(grid, c[0], c[1], xs[s2] + exs[s2], ys[s2] + eys[s2], st, sk) & \
                los_free(grid, c[0], c[1], xs[s2] - exs[s2], ys[s2] - eys[s2], st, sk)
            L[s2] = L2
        sel = sel[L]
    out[idx[sel]] = True
    return out


def candidate_cells(grid, cell, clearance):
    """Lattice cell centres ((k + 0.5) * cell in the map frame) that are known-free with no
    occupied cell within `clearance`. Returns (X, Y, keys) with integer lattice keys (kx, ky)."""
    x0 = math.floor(grid.ox / cell)
    x1 = math.ceil((grid.ox + grid.w * grid.res) / cell)
    y0 = math.floor(grid.oy / cell)
    y1 = math.ceil((grid.oy + grid.h * grid.res) / cell)
    KX, KY = np.meshgrid(np.arange(x0, x1), np.arange(y0, y1))
    KX, KY = KX.ravel(), KY.ravel()
    X, Y = (KX + 0.5) * cell, (KY + 0.5) * cell
    f = grid.is_free(X, Y)
    KX, KY, X, Y = KX[f], KY[f], X[f], Y[f]
    if clearance > 0 and X.size:
        c = grid.clear_of(X, Y, clearance, grid.state == OCC)
        KX, KY, X, Y = KX[c], KY[c], X[c], Y[c]
    return X, Y, np.stack([KX, KY], axis=1).astype(np.int64)


def _key1(k):
    return k[:, 0] * 1000003 + k[:, 1]


def lattice_labels(grid, cell, clearance):
    """Free-space components on the cell lattice. Nodes: lattice cells whose centre is free with
    no occupied grid cell within `clearance`; edges: 8-neighbours whose centre-to-centre segment
    crosses only free grid cells. Returns (sorted node keys as _key1, node X, node Y, labels)."""
    X, Y, keys = candidate_cells(grid, cell, clearance)
    k1 = _key1(keys)
    order = np.argsort(k1)
    k1, X, Y, keys = k1[order], X[order], Y[order], keys[order]
    n = k1.size
    parent = np.arange(n)

    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    if n:
        for da, db in ((1, 0), (0, 1), (1, 1), (1, -1)):
            nb = _key1(keys + np.array([da, db]))
            pos = np.clip(np.searchsorted(k1, nb), 0, n - 1)
            has = np.flatnonzero(k1[pos] == nb)
            if has.size == 0:
                continue
            j = pos[has]
            steps = int(math.ceil(math.hypot(da, db) * cell / (0.5 * grid.res))) + 1
            s = np.linspace(0.0, 1.0, steps)[None, :]
            SX = X[has, None] + (X[j] - X[has])[:, None] * s
            SY = Y[has, None] + (Y[j] - Y[has])[:, None] * s
            ok = ~grid.blocked(SX, SY).any(axis=1)
            for a, b in zip(has[ok], j[ok]):
                ra, rb = find(a), find(b)
                if ra != rb:
                    parent[ra] = rb
    labels = np.array([find(i) for i in range(n)], dtype=np.int64)
    return k1, X, Y, labels


def cluster(X, Y, radius, max_clusters):
    """Greedy leader clustering, one re-centring pass. Returns a list of index arrays,
    largest first."""
    rem = np.ones(X.size, bool)
    out = []
    while rem.any() and len(out) < 4 * max_clusters:
        i = int(np.flatnonzero(rem)[0])
        d = np.hypot(X - X[i], Y - Y[i])
        mem = rem & (d <= radius)
        mx, my = X[mem].mean(), Y[mem].mean()
        mem = rem & (np.hypot(X - mx, Y - my) <= radius)
        if not mem[i]:
            mem[i] = True
        out.append(np.flatnonzero(mem))
        rem &= ~mem
    out.sort(key=len, reverse=True)
    return out[:max_clusters]


class CoverageCore(object):
    """Framed-cell bookkeeping. Counts survive map updates: they are keyed by lattice cell."""

    def __init__(self, params=None):
        self.p = dict(DEFAULTS)
        if params:
            self.p.update(params)
        self.grid = None
        self.X = self.Y = np.zeros(0)
        self.keys = np.zeros((0, 2), np.int64)
        self.count = np.zeros(0, np.int32)
        self._mem_k = np.zeros(0, np.int64)    # every cell ever counted (sorted key) -> count
        self._mem_c = np.zeros(0, np.int32)
        self._nk = np.zeros(0, np.int64)          # free-space lattice nodes (reachability)
        self._nx = self._ny = np.zeros(0)
        self._nl = np.zeros(0, np.int64)
        self._cand_label = np.zeros(0, np.int64)

    # --- map
    def set_grid(self, grid):
        self._remember()
        self.grid = grid
        self.X, self.Y, self.keys = candidate_cells(grid, self.p['cell_size_m'], self.p['cell_clearance_m'])
        self.count = np.zeros(self.X.size, np.int32)
        self._nk, self._nx, self._ny, self._nl = lattice_labels(
            grid, self.p['cell_size_m'], min(self.p['reach_clearance_m'], self.p['cell_clearance_m']))
        pos = np.clip(np.searchsorted(self._nk, _key1(self.keys)), 0, max(self._nk.size - 1, 0))
        self._cand_label = np.where(self._nk[pos] == _key1(self.keys), self._nl[pos], -1) \
            if self._nk.size else np.full(self.X.size, -1, np.int64)
        if self._mem_k.size and self.X.size:
            k = _key1(self.keys)
            pos = np.searchsorted(self._mem_k, k)
            pos = np.clip(pos, 0, self._mem_k.size - 1)
            hit = self._mem_k[pos] == k
            self.count[hit] = self._mem_c[pos[hit]]

    def _remember(self):
        if self.X.size == 0:
            return
        k = _key1(self.keys)
        nz = self.count > 0
        allk = np.concatenate([self._mem_k, k[nz]])
        allc = np.concatenate([self._mem_c, self.count[nz]])
        if allk.size == 0:
            return
        order = np.lexsort((-allc, allk))          # per key, the highest count first
        allk, allc = allk[order], allc[order]
        first = np.ones(allk.size, bool)
        first[1:] = allk[1:] != allk[:-1]
        self._mem_k, self._mem_c = allk[first], allc[first]

    # --- per tick
    def tick(self, R, c, K):
        """Count one camera pose. Only cells not yet framed are tested; the image test runs on
        all of them in range, the line-of-sight check on at most max_cells_per_tick (nearest).
        Returns the number of cells tested."""
        if self.grid is None or self.X.size == 0:
            return 0
        need = self.count < self.p['min_ticks']
        r = np.hypot(self.X - c[0], self.Y - c[1])
        need &= (r >= self.p['min_range_m']) & (r <= self.p['max_range_m'])
        idx = np.flatnonzero(need)
        if idx.size == 0:
            return 0
        f = framed_cells(self.grid, R, c, self.X[idx], self.Y[idx], K, self.p,
                         max_los=int(self.p['max_cells_per_tick']))
        self.count[idx[f]] += 1
        return int(idx.size)

    # --- summaries
    def framed_mask(self):
        return self.count >= self.p['min_ticks']

    def status(self, drone_xy=None):
        n = int(self.X.size)
        fm = self.framed_mask()
        m = int(fm.sum())
        reach = self.reachable(drone_xy) if drone_xy is not None else np.ones(n, bool)
        return dict(free_cells=n, framed_cells=m,
                    framed_pct=round(100.0 * m / n, 2) if n else 0.0,
                    reachable_unframed=int((reach & ~fm).sum()))

    def reachable(self, drone_xy):
        if self.X.size == 0:
            return np.zeros(0, bool)
        # the drone's component = that of the free-space node nearest to it (its own lattice cell
        # may be unknown under the body or too close to a wall)
        if self._nk.size == 0:
            return np.zeros(self.X.size, bool)
        i = int(np.argmin(np.hypot(self._nx - drone_xy[0], self._ny - drone_xy[1])))
        return self._cand_label == self._nl[i]

    # --- viewpoints
    def goals(self, drone_xy, cam_z, pitch_down, K, budget_s=None):
        """Up to goal_max viewpoints (x, y, yaw, gain, tx, ty) in the map frame, sorted by gain."""
        p, g = self.p, self.grid
        if g is None or self.X.size == 0:
            return []
        t0 = time.time()
        reach = self.reachable(drone_xy)
        un = np.flatnonzero(reach & ~self.framed_mask())
        if un.size == 0:
            return []
        UX, UY = self.X[un], self.Y[un]
        cl = cluster(UX, UY, p['cluster_radius_m'], p['max_clusters'])
        nr = max(int(p['goal_radii_count']), 1)
        radii = np.linspace(p['goal_radius_min_m'], p['goal_radius_max_m'], nr)
        ang = np.linspace(0.0, 2 * math.pi, int(p['goal_angles']), endpoint=False)
        RA, AA = np.meshgrid(radii, ang)
        RA, AA = RA.ravel(), AA.ravel()
        blockgrid = g.block
        evals, out = 0, []
        for members in cl:
            if evals >= p['max_gain_evals'] or (budget_s and time.time() - t0 > budget_s):
                break
            mx, my = UX[members].mean(), UY[members].mean()
            k = members[np.argmin(np.hypot(UX[members] - mx, UY[members] - my))]
            tx, ty = float(UX[k]), float(UY[k])
            vx, vy = tx + RA * np.cos(AA), ty + RA * np.sin(AA)
            okv = g.is_free(vx, vy)
            if okv.any():
                okv[okv] = g.clear_of(vx[okv], vy[okv], p['goal_clearance_m'], blockgrid)
            if okv.any():
                okv[okv] = los_free(g, vx[okv], vy[okv], np.full(okv.sum(), tx), np.full(okv.sum(), ty),
                                    p['los_step_m'], p['los_skip_m'])
            cand = np.flatnonzero(okv)
            if cand.size == 0:
                continue
            if cand.size > p['max_vp_per_cluster']:
                cand = cand[np.linspace(0, cand.size - 1, int(p['max_vp_per_cluster'])).astype(int)]
            best = None
            for i in cand:
                if evals >= p['max_gain_evals'] or (budget_s and time.time() - t0 > budget_s):
                    break
                yaw = math.atan2(ty - vy[i], tx - vx[i])
                R = camera_rotation(yaw, pitch_down)
                c = (float(vx[i]), float(vy[i]), float(cam_z))
                near = np.flatnonzero(np.hypot(UX - c[0], UY - c[1]) <= p['max_range_m'])
                gain = int(framed_cells(g, R, c, UX[near], UY[near], K, p).sum()) if near.size else 0
                evals += 1
                if best is None or gain > best[3]:
                    best = (float(vx[i]), float(vy[i]), yaw, gain, tx, ty)
            if best is not None and best[3] > 0:
                out.append(best)
        out.sort(key=lambda b: -b[3])
        return out[:int(p['goal_max'])]


def transform_goals(goals, tx, ty, yaw):
    """2-D rigid transform (map frame -> output frame) of goal tuples."""
    c, s = math.cos(yaw), math.sin(yaw)
    res = []
    for (x, y, h, gain, gx, gy) in goals:
        res.append(dict(x=round(c * x - s * y + tx, 3), y=round(s * x + c * y + ty, 3),
                        yaw=round(math.atan2(math.sin(h + yaw), math.cos(h + yaw)), 4),
                        gain=int(gain),
                        tx=round(c * gx - s * gy + tx, 3), ty=round(s * gx + c * gy + ty, 3)))
    return res


# ------------------------------------------------------------------------------------ ROS
class TrackerNode(object):
    def __init__(self):
        import rospy
        import tf2_ros
        from nav_msgs.msg import OccupancyGrid
        from sensor_msgs.msg import CameraInfo
        from std_msgs.msg import String
        self.rospy = rospy

        def P(name, default):
            return rospy.get_param('~' + name, rospy.get_param('/nidar/camera_coverage/' + name, default))

        self.enabled = bool(P('enabled', True))
        params = {k: P(k, v) for k, v in DEFAULTS.items()}
        self.core = CoverageCore(params)
        self.map_topic = P('map_topic', '/map_2d')
        self.camera_frame = P('camera_frame', 'camera_link')
        self.output_frame = P('output_frame', 'camera_init')
        self.tick_hz = float(P('tick_hz', 5.0))
        self.publish_hz = float(P('publish_hz', 1.0))
        self.goal_period = float(P('goal_period_s', 2.0))
        self.goal_budget = float(P('goal_budget_s', 0.06))
        self.map_period = float(P('map_update_period_s', 5.0))
        self.log_period = float(P('log_period_s', 20.0))
        self.max_tf_age = float(P('max_tf_age_s', 0.5))
        self.min_cam_h = float(P('min_camera_height_m', 0.5))
        self.occ_thresh = int(P('occupied_threshold', 50))
        self.free_thresh = int(P('free_threshold', 25))
        self.cam_h_default = float(P('camera_height_m', 1.2))
        self.base_frame = P('base_frame', 'base_link')
        # Goal-pass camera pitch (deg, + = lens down). 'auto' (default): measured once from the
        # base_link -> camera_link TF (detector.launch's SDF chain in the simulation,
        # hw_static_tf.py from hardware.yaml on the real drone); until then the config value.
        pitch = P('goal_camera_pitch_deg', 'auto')
        self.pitch_from_tf = pitch in (None, '', 'auto')
        if self.pitch_from_tf:
            if rospy.has_param('/hardware/camera/mount/pitch'):
                pitch = float(rospy.get_param('/hardware/camera/mount/pitch'))   # + = down
            else:
                pitch = -float(rospy.get_param('/nidar/camera/mount/pitch_deg', -25.0))  # - = down
        self.pitch_down = math.radians(float(pitch))
        self.K = self._fallback_K()
        self._have_info = False
        self.lock = threading.Lock()
        self._map_msg, self._map_used_t = None, -1e9
        self._goals, self._goals_frame, self._goal_t = [], None, -1e9
        self._last_pub, self._last_log = -1e9, -1e9
        self._cam, self._cam_t = None, None
        self.stats = dict(ticks=0, tick_ms=[], goal_ms=0.0, map_ms=0.0)
        self.tfbuf = tf2_ros.Buffer(rospy.Duration(10.0))
        self.tfl = tf2_ros.TransformListener(self.tfbuf)
        self.pub_status = rospy.Publisher('/camera_coverage/status', String, queue_size=2, latch=True)
        self.pub_goals = rospy.Publisher('/camera_coverage/goals', String, queue_size=2, latch=True)
        self.String = String
        if not self.enabled:
            rospy.loginfo('[camera_coverage] disabled (~enabled false)')
            return
        # raw bytes; decoded only when used (every map_update_period_s), as mission_bt_node does
        self.OccupancyGrid = OccupancyGrid
        rospy.Subscriber(self.map_topic, rospy.AnyMsg, self._map_cb, queue_size=1, buff_size=2 ** 24)
        rospy.Subscriber(P('camera_info_topic', '/camera/camera_info'), CameraInfo, self._info_cb,
                         queue_size=1)
        rospy.Timer(rospy.Duration(1.0 / self.tick_hz), self._tick)
        rospy.loginfo('[camera_coverage] map %s, camera %s, output frame %s, pitch %.1f deg down, %r',
                      self.map_topic, self.camera_frame, self.output_frame,
                      math.degrees(self.pitch_down), self.K)

    def _fallback_K(self):
        rp = self.rospy
        if rp.has_param('/hardware/camera/width'):
            return Intrinsics.from_fov(int(rp.get_param('/hardware/camera/width')),
                                       int(rp.get_param('/hardware/camera/height')),
                                       math.radians(float(rp.get_param('/hardware/camera/horizontal_fov_deg', 81.0))))
        return Intrinsics.from_fov(int(rp.get_param('/nidar/camera/width', 640)),
                                   int(rp.get_param('/nidar/camera/height', 480)),
                                   float(rp.get_param('/nidar/camera/horizontal_fov_rad', 1.4137)))

    def _info_cb(self, m):
        if m.K[0] > 0 and m.width > 0:
            K = Intrinsics(m.K[0], m.K[4], m.K[2], m.K[5], m.width, m.height)
            with self.lock:
                if not self._have_info:
                    self.rospy.loginfo('[camera_coverage] intrinsics from camera_info: %r', K)
                self.K, self._have_info = K, True

    def _map_cb(self, m):
        with self.lock:
            self._map_msg = m

    def _update_map(self, now):
        raw = self._map_msg
        if raw is None or now - self._map_used_t < self.map_period:
            return
        self._map_used_t = now
        m = self.OccupancyGrid()
        m.deserialize_numpy(raw._buff, np)      # data -> numpy int8 array, no per-cell tuple
        q = m.info.origin.orientation
        if abs(q.z) > 1e-3 or abs(q.x) > 1e-3 or abs(q.y) > 1e-3:
            self.rospy.logwarn_throttle(60.0, '[camera_coverage] rotated map origin not supported')
            return
        t0 = time.time()
        data = np.frombuffer(m.data, np.int8) if isinstance(m.data, (bytes, bytearray)) \
            else np.asarray(m.data, dtype=np.int8)
        g = OccGrid.from_values(data, m.info.width, m.info.height, m.info.resolution,
                                m.info.origin.position.x, m.info.origin.position.y,
                                self.occ_thresh, self.free_thresh)
        self.map_frame = m.header.frame_id or 'world'
        self.core.set_grid(g)
        self.stats['map_ms'] = 1e3 * (time.time() - t0)

    def _pitch_from_tf(self):
        """Once: the camera's mount pitch from base_link -> camera_link (+ = lens down)."""
        try:
            tr = self.tfbuf.lookup_transform(self.base_frame, self.camera_frame, self.rospy.Time(0))
        except Exception:
            return
        q = tr.transform.rotation
        R = quat_to_R(q.x, q.y, q.z, q.w)
        self.pitch_down = math.asin(max(-1.0, min(1.0, -R[2, 0])))   # optical axis z = -sin(pitch)
        self.pitch_from_tf = False
        self.rospy.loginfo('[camera_coverage] camera pitch from TF %s -> %s: %.1f deg down',
                           self.base_frame, self.camera_frame, math.degrees(self.pitch_down))

    def _camera_pose(self):
        rp = self.rospy
        try:
            tr = self.tfbuf.lookup_transform(self.map_frame, self.camera_frame, rp.Time(0))
        except Exception as e:
            rp.logwarn_throttle(30.0, '[camera_coverage] no TF %s -> %s: %s', self.camera_frame,
                                self.map_frame, e)
            return None
        st = tr.header.stamp.to_sec()
        if st > 0 and rp.Time.now().to_sec() - st > self.max_tf_age:
            return None
        q, t = tr.transform.rotation, tr.transform.translation
        return quat_to_R(q.x, q.y, q.z, q.w), np.array([t.x, t.y, t.z])

    def _tick(self, _evt):
        rp = self.rospy
        now = rp.Time.now().to_sec()
        with self.lock:
            K = self.K
        self._update_map(now)
        if self.core.grid is None:
            return
        if self.pitch_from_tf:
            self._pitch_from_tf()
        pose = self._camera_pose()
        if pose is not None:
            R, c = pose
            self._cam = c
            if c[2] - self.core.p['floor_z'] >= self.min_cam_h:
                t0 = time.time()
                self.core.tick(R, c, K)
                ms = 1e3 * (time.time() - t0)
                self.stats['ticks'] += 1
                self.stats['tick_ms'].append(ms)
        if now - self._goal_t >= self.goal_period and self._cam is not None:
            self._goal_t = now
            t0 = time.time()
            cz = self._cam[2] if self._cam[2] - self.core.p['floor_z'] >= self.min_cam_h \
                else self.core.p['floor_z'] + self.cam_h_default
            self._goals = self.core.goals(self._cam[:2], cz, self.pitch_down, K, self.goal_budget)
            self.stats['goal_ms'] = 1e3 * (time.time() - t0)
        if now - self._last_pub >= 1.0 / self.publish_hz:
            self._last_pub = now
            self._publish(now)
        if now - self._last_log >= self.log_period:
            self._last_log = now
            self._log()

    def _out_tf(self):
        if self.output_frame in ('', self.map_frame):
            return self.map_frame, (0.0, 0.0, 0.0)
        try:
            tr = self.tfbuf.lookup_transform(self.output_frame, self.map_frame, self.rospy.Time(0))
        except Exception as e:
            self.rospy.logwarn_throttle(30.0, '[camera_coverage] no TF %s -> %s (%s); goals stay in %s',
                                        self.map_frame, self.output_frame, e, self.map_frame)
            return self.map_frame, (0.0, 0.0, 0.0)
        q, t = tr.transform.rotation, tr.transform.translation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return self.output_frame, (t.x, t.y, yaw)

    def _publish(self, now):
        frame, (tx, ty, yaw) = self._out_tf()
        st = self.core.status(self._cam[:2] if self._cam is not None else None)
        self._last_status = st
        st = dict(t=round(now, 3), frame=frame, **st)
        self.pub_status.publish(self.String(data=json.dumps(st)))
        g = dict(t=round(now, 3), frame=frame, goals=transform_goals(self._goals, tx, ty, yaw))
        self.pub_goals.publish(self.String(data=json.dumps(g)))

    def _log(self):
        st = getattr(self, '_last_status', None)
        if st is None:
            return
        tm = self.stats['tick_ms'][-200:]
        self.rospy.loginfo(
            '[camera_coverage] framed %.1f %% of %d free cells (%d framed), reachable unframed %d, '
            'goals %d (best gain %d) | tick %.1f ms avg %.1f max, goals %.0f ms, map %.0f ms',
            st['framed_pct'], st['free_cells'], st['framed_cells'], st['reachable_unframed'],
            len(self._goals), self._goals[0][3] if self._goals else 0,
            float(np.mean(tm)) if tm else 0.0, float(np.max(tm)) if tm else 0.0,
            self.stats['goal_ms'], self.stats['map_ms'])
        self.stats['tick_ms'] = tm[-50:]


def main():
    import rospy
    rospy.init_node('camera_coverage_tracker')
    TrackerNode()
    rospy.spin()


if __name__ == '__main__':
    main()
