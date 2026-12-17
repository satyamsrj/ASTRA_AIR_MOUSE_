"""Mission logic ported from mission_manager.py, free of ROS so it can be unit-tested.

Each piece names the EDM function it reproduces. Behaviour must stay identical: shadow mode
compares the tree's decisions against the EDM's live, and Phase 3 hands the vehicle over.
"""
import math
from collections import deque


class Breadcrumbs(object):
    """EDM _record_breadcrumb + _home_waypoints."""

    def __init__(self, spacing, loop_radius):
        self.spacing = spacing
        self.loop_radius = loop_radius
        self.crumbs = []
        self.tags = []              # per crumb: the applied FAST-LIO drift shift when it was laid

    def record(self, x, y, tag=(0.0, 0.0)):
        p = (x, y)
        if self.crumbs:
            last = self.crumbs[-1]
            if math.hypot(p[0] - last[0], p[1] - last[1]) < self.spacing:
                return
        self.crumbs.append(p)
        self.tags.append(tag)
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

    def __init__(self, waypoints, accept, deadline):
        self.wps = waypoints
        self.accept = accept
        self.deadline = deadline
        self.i = 0

    def update(self, now, x, y):
        """Advance past reached waypoints; return 'done', 'timeout' or 'running'."""
        if now > self.deadline:
            return 'timeout'
        while self.i < len(self.wps):
            tx, ty = self.wps[self.i]
            if math.hypot(tx - x, ty - y) < self.accept:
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
