"""Mission logic ported from mission_manager.py, free of ROS so it can be unit-tested.

Each piece names the EDM function it reproduces. Behaviour must stay identical: shadow mode
compares the tree's decisions against the EDM's live, and Phase 3 hands the vehicle over.
"""
import heapq
import math
from collections import deque


class Breadcrumbs(object):
    """EDM _record_breadcrumb + _home_waypoints."""

    def __init__(self, spacing, loop_radius):
        self.spacing = spacing
        self.loop_radius = loop_radius
        self.crumbs = []
        self.tags = []              # per crumb: the applied FAST-LIO drift shift when it was laid
        # 2026-11-27: every crumb ever laid, never loop-cut (the crumb graph in crumb_graph_route).
        self.history = []
        self.history_tags = []

    def record(self, x, y, tag=(0.0, 0.0)):
        p = (x, y)
        if self.crumbs:
            last = self.crumbs[-1]
            if math.hypot(p[0] - last[0], p[1] - last[1]) < self.spacing:
                return
        self.crumbs.append(p)
        self.tags.append(tag)
        self.history.append(p)
        self.history_tags.append(tag)
        # Loop closure: if this crumb is near an older one, drop the detour between them.
        for i in range(len(self.crumbs) - 3, -1, -1):
            q = self.crumbs[i]
            if math.hypot(p[0] - q[0], p[1] - q[1]) < self.loop_radius:
                if len(self.crumbs) - 2 - i > 0:
                    del self.crumbs[i + 1:-1]
                    del self.tags[i + 1:-1]
                break

    def home_tags(self):
        """Tags matching home_waypoints: the reversed trail's, then zeros for the door and pad."""
        return list(reversed(self.tags)) + [(0.0, 0.0)] * 4

    def home_waypoints(self, door_cx, door_cy):
        """Reversed trail, then just inside the door, the door line, just outside, the pad."""
        wps = list(reversed(self.crumbs))
        wps.append((door_cx + 0.5, door_cy))
        wps.append((door_cx, door_cy))
        wps.append((door_cx - 1.0, door_cy))
        wps.append((0.0, 0.0))
        return wps


def path_length(pts):
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))


def resample(pts, max_step):
    """Every input vertex kept (the corners), with evenly spaced points added on any segment
    longer than max_step so no gap exceeds it."""
    if not pts:
        return []
    out = [tuple(pts[0])]
    for a, b in zip(pts, pts[1:]):
        d = math.hypot(b[0] - a[0], b[1] - a[1])
        n = max(1, int(math.ceil(d / max_step - 1e-9)))
        for k in range(1, n + 1):
            f = float(k) / n
            out.append((a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1])))
    return out


def corner_indices(pts, min_turn_deg):
    """Interior points where the path turns by more than min_turn_deg."""
    out = []
    for k in range(1, len(pts) - 1):
        a = (pts[k][0] - pts[k - 1][0], pts[k][1] - pts[k - 1][1])
        b = (pts[k + 1][0] - pts[k][0], pts[k + 1][1] - pts[k][1])
        na, nb = math.hypot(*a), math.hypot(*b)
        if na < 1e-9 or nb < 1e-9:
            continue
        cosang = max(-1.0, min(1.0, (a[0] * b[0] + a[1] * b[1]) / (na * nb)))
        if math.degrees(math.acos(cosang)) > min_turn_deg:
            out.append(k)
    return out


def crumb_graph_route(points, tags, goal, link, tag_tol=0.05):
    """Shortest route over the crumb graph, from the newest crumb to the one nearest `goal`.

    Crumbs are compared where they really are, p - tag (truth = LIO - applied drift shift when
    the crumb was laid), and `goal` is given in that same unshifted frame. Edges join
    consecutive crumbs (flown) and two crumbs closer than `link` whose tags agree within
    tag_tol: with different tags their relative position carries the drift-shift difference,
    and two crumbs 0.5 m apart in raw LIO can be either side of a thin wall. Returns (raw points,
    their tags) for the tagged waypoint machinery, or None when there is no route."""
    n = len(points)
    if n < 2:
        return None
    q = [(p[0] - t[0], p[1] - t[1]) for p, t in zip(points, tags)]
    cell = {}
    for i, (x, y) in enumerate(q):
        cell.setdefault((int(math.floor(x / link)), int(math.floor(y / link))), []).append(i)

    def dist(i, j):
        return math.hypot(q[i][0] - q[j][0], q[i][1] - q[j][1])

    def neighbours(i):
        if i > 0:
            yield i - 1
        if i + 1 < n:
            yield i + 1
        cx, cy = int(math.floor(q[i][0] / link)), int(math.floor(q[i][1] / link))
        for gx in (cx - 1, cx, cx + 1):
            for gy in (cy - 1, cy, cy + 1):
                for j in cell.get((gx, gy), ()):
                    if j != i and abs(j - i) > 1 and dist(i, j) < link and math.hypot(
                            tags[i][0] - tags[j][0], tags[i][1] - tags[j][1]) < tag_tol:
                        yield j

    src = n - 1
    dst = min(range(n), key=lambda i: math.hypot(q[i][0] - goal[0], q[i][1] - goal[1]))
    best = {src: 0.0}
    prev = {}
    heap = [(0.0, src)]
    while heap:
        d, i = heapq.heappop(heap)
        if i == dst:
            break
        if d > best.get(i, float('inf')):
            continue
        for j in neighbours(i):
            nd = d + dist(i, j)
            if nd < best.get(j, float('inf')):
                best[j] = nd
                prev[j] = i
                heapq.heappush(heap, (nd, j))
    if dst not in best:
        return None
    idx = [dst]
    while idx[-1] != src:
        idx.append(prev[idx[-1]])
    idx.reverse()
    return [points[i] for i in idx], [tags[i] for i in idx]


class PlateauMonitor(object):
    """EDM coverage_cb: coverage-plateau completion test, updated per coverage message."""

    def __init__(self, window_s, growth_m2, min_pct):
        self.window_s = window_s
        self.growth_m2 = growth_m2
        self.min_pct = min_pct
        self.hist = deque()

    def reset(self):
        self.hist.clear()

    def update(self, t, data):
        """Feed one /sdf_map/coverage sample; True when the plateau test would fire."""
        if data is None or len(data) < 8:
            return False
        free, pct = data[3], data[7]
        self.hist.append((t, free, pct))
        # Keep the oldest sample still a full window back (see the EDM comment on 2 s steps).
        while len(self.hist) >= 2 and t - self.hist[1][0] >= self.window_s:
            self.hist.popleft()
        if len(self.hist) < 2 or t - self.hist[0][0] < self.window_s:
            return False
        growth = free - self.hist[0][1]
        return pct >= self.min_pct and growth < self.growth_m2


def command_owner(phase, fuel_recovering=False, relocalising=False, unsticking=False):
    """Who may drive /planning/pos_cmd (BT doc §7.3): FUEL while it explores, the mission
    otherwise, including while it holds the vehicle during a FUEL restart, a re-localisation or
    an un-stick back-off. The guard enforces it once the tree announces it on /mission/cmd_owner."""
    held = fuel_recovering or relocalising or unsticking
    return 'planner' if phase == 'EXPLORATION' and not held else 'mission'


def climb_reached(pose_z, pad_z, cruise_z_ci):
    """EDM TAKEOFF: climb >= cruise - 0.20 m."""
    return pose_z - (pad_z if pad_z is not None else 0.0) >= cruise_z_ci - 0.20


def door_crossed(pose_x, entry_line_x, confirm_depth):
    """EDM ENTRY_SEARCH: the authoritative geometric entry test."""
    return entry_line_x is not None and pose_x > entry_line_x + confirm_depth


class ReturnPath(object):
    """EDM run_return waypoint sequencing (acceptance and deadline only; no commands)."""

    def __init__(self, waypoints, accept, deadline, accepts=None):
        self.wps = waypoints
        self.accept = accept
        self.accepts = accepts          # per-waypoint acceptance radius (None: `accept` for all)
        self.deadline = deadline
        self.i = 0

    def update(self, now, x, y):
        """Advance past reached waypoints; return 'done', 'timeout' or 'running'."""
        if now > self.deadline:
            return 'timeout'
        while self.i < len(self.wps):
            tx, ty = self.wps[self.i]
            acc = self.accept if self.accepts is None else self.accepts[self.i]
            if math.hypot(tx - x, ty - y) < acc:
                self.i += 1
            else:
                break
        return 'done' if self.i >= len(self.wps) else 'running'


class TickGuard(object):
    """Counts consecutive tree-tick exceptions; failed() is True once, at the max_fails-th in a row
    while armed, which is when the node asks for AUTO.LAND."""

    def __init__(self, max_fails):
        self.max_fails = max_fails
        self.fails = 0
        self.fired = False

    def ok(self):
        self.fails = 0

    def failed(self, armed):
        self.fails += 1
        if armed and self.fails >= self.max_fails and not self.fired:
            self.fired = True
            return True
        return False
