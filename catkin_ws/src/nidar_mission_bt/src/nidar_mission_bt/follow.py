"""Moving reference with velocity feed-forward along a waypoint polyline (2026-11-27, RETURN
speed fix 2). ROS-free.

Why: the RETURN leg sent a position-only setpoint (Motion.toward, zero feed-forward). PX4 is a
pure P loop on position (MPC_XY_P 0.6) and flight_envelope_guard caps the setpoint step at
0.5 m, so the top speed was 0.30 m/s and, with the guard trimming the target near walls, the
measured average 0.13-0.17 m/s (returns of 120-250 s, some at the 240 s deadline).

RouteFollower keeps an arc-length reference s_ref on the polyline and, each tick:
  * projects the vehicle on the polyline (forward search from the last projection in a small
    window: never more than back_m backwards, never across to a far segment);
  * v_target = min(speed, sqrt(vc^2 + 2 a (s_corner - s_ref)), sqrt(2 a (s_end - s_ref))) for
    the next corner ahead of s_ref (vc = corner_speed) and the end of the polyline;
  * v_ref rises towards v_target at <= accel (it drops to v_target at once: the braking curves
    are themselves accel-limited, so that only matters at a discontinuity such as a rebuild);
  * s_ref += v_ref dt, clamped to [s_vehicle, s_vehicle + max_lead] and to s_max (the caller's
    gate: not past a corner that has not been accepted yet) and s_end; v_ref never winds up
    above the rate the reference actually moved;
  * feed-forward v_ff = v_ref, scaled down linearly from lead 0.7 max_lead to 0 at max_lead, so
    a vehicle held back (the guard) is never pushed by a feed-forward that keeps going (while
    held v_ref is not wound up and falls to max(corner_speed, half the vehicle's progress), so
    a restart does not ramp from 0 and the lead can come back down);
  * v_ff is also braked on the VEHICLE's distance to the end, to zero at the final acceptance
    radius (stop_m) + 5 cm, so the hand-off to AlignOverPad carries no feed-forward.

trim_to_pose(): a plan computed from an older pose starts at the projection of the vehicle on
its first max_s metres, so the route does not turn back to where the request was sent.
Output: the polyline point at s_ref and v_ff along the unit tangent there.
"""
import math

MAX_SPEED_MPS = 0.5     # FUEL's max_vel; the follower never commands more
STOP_MARGIN_M = 0.05    # feed-forward is zero this far outside the final acceptance radius


class RouteFollower(object):
    def __init__(self, speed_mps, accel_mps2, corner_speed_mps, max_lead_m, back_m=0.3):
        self.speed = max(0.0, min(float(speed_mps), MAX_SPEED_MPS))
        self.accel = max(1e-3, float(accel_mps2))
        self.vc = max(0.0, min(float(corner_speed_mps), self.speed))
        self.lead_max = max(0.05, float(max_lead_m))
        self.back = float(back_m)
        self.pts, self.cum = [], []
        self.s_ref = self.s_veh = self.v_ref = self.v_ff = 0.0
        self._fresh = True

    # ---- geometry -------------------------------------------------------------------------
    def build(self, pts, keep_speed=True):
        """New polyline (list of (x, y)); the reference restarts at its first point. Zero-length
        segments are dropped. Returns the arc length of every input point (same order)."""
        out, cum, s_of = [], [], []
        for p in pts:
            p = (float(p[0]), float(p[1]))
            if out and math.hypot(p[0] - out[-1][0], p[1] - out[-1][1]) < 1e-9:
                s_of.append(cum[-1])
                continue
            cum.append(cum[-1] + math.hypot(p[0] - out[-1][0], p[1] - out[-1][1]) if out else 0.0)
            out.append(p)
            s_of.append(cum[-1])
        self.pts, self.cum = out, cum
        self.s_ref = self.s_veh = 0.0
        if not keep_speed:
            self.v_ref = 0.0
        self._fresh = True
        return s_of

    @property
    def s_end(self):
        return self.cum[-1] if self.cum else 0.0

    def _seg(self, s):
        """Index k of the segment [k, k+1] holding s (the next one at an interior vertex)."""
        n = len(self.pts)
        if n < 2:
            return 0
        lo, hi = 0, n - 2
        while lo < hi:
            mid = (lo + hi + 1) // 2
            if self.cum[mid] <= s:
                lo = mid
            else:
                hi = mid - 1
        return lo

    def point(self, s):
        if not self.pts:
            return None
        if len(self.pts) == 1:
            return self.pts[0]
        s = max(0.0, min(s, self.s_end))
        k = self._seg(s)
        a, b = self.pts[k], self.pts[k + 1]
        L = self.cum[k + 1] - self.cum[k]
        t = (s - self.cum[k]) / L if L > 0 else 0.0
        return (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)

    def tangent(self, s):
        if len(self.pts) < 2:
            return (0.0, 0.0)
        k = self._seg(max(0.0, min(s, self.s_end)))
        a, b = self.pts[k], self.pts[k + 1]
        L = self.cum[k + 1] - self.cum[k]
        return ((b[0] - a[0]) / L, (b[1] - a[1]) / L) if L > 0 else (0.0, 0.0)

    def project(self, pos, s_lo, s_hi):
        """Arc length in [s_lo, s_hi] of the polyline point closest to pos."""
        if len(self.pts) < 2:
            return 0.0
        s_lo, s_hi = max(0.0, s_lo), min(self.s_end, s_hi)
        best, best_d = s_lo, float('inf')
        for k in range(self._seg(s_lo), len(self.pts) - 1):
            c0, c1 = self.cum[k], self.cum[k + 1]
            if c0 > s_hi:
                break
            L = c1 - c0
            if L <= 0:
                continue
            a, b = self.pts[k], self.pts[k + 1]
            t = ((pos[0] - a[0]) * (b[0] - a[0]) + (pos[1] - a[1]) * (b[1] - a[1])) / (L * L)
            t = max((s_lo - c0) / L, min((s_hi - c0) / L, t))
            t = max(0.0, min(1.0, t))
            d = math.hypot(a[0] + (b[0] - a[0]) * t - pos[0], a[1] + (b[1] - a[1]) * t - pos[1])
            if d < best_d - 1e-12:
                best, best_d = c0 + t * L, d
        return best

    # ---- one tick ---------------------------------------------------------------------------
    def step(self, pos, dt, corners_s=(), s_max=None, stop_m=0.0):
        """pos: vehicle (x, y). dt: seconds since the last step (<= 0: no advance). corners_s:
        arc lengths where the speed must be down to corner_speed. s_max: the reference is not
        moved past this (default the end). stop_m: the feed-forward is braked to zero by the
        time the VEHICLE is stop_m + STOP_MARGIN_M from the end (the last waypoint's acceptance
        radius: the hand-off then gets no residual feed-forward); the position reference still
        runs on to the end. Returns ((x, y), (vx, vy))."""
        if not self.pts:
            return None, (0.0, 0.0)
        L = self.lead_max
        win = max(1.0, L + 0.5)
        self.s_veh = self.project(pos, self.s_veh - self.back, self.s_veh + win)
        s_end = self.s_end
        s_cap = s_end if s_max is None else max(0.0, min(s_end, s_max))
        s0 = self.s_ref
        # Speed profile at the current reference.
        v_t = self.speed
        for sc in sorted(corners_s):
            if sc > s0 + 1e-6:
                v_t = min(v_t, math.sqrt(self.vc ** 2 + 2.0 * self.accel * (sc - s0)))
                break
        v_t = min(v_t, math.sqrt(2.0 * self.accel * max(0.0, s_end - s0)))
        if self._fresh:
            self.v_ref = min(self.v_ref, v_t)
            self._fresh = False
        v_prev = self.v_ref
        if dt > 0:
            self.v_ref = min(v_t, self.v_ref + self.accel * dt)
            s_new = s0 + self.v_ref * dt
        else:
            self.v_ref = min(self.v_ref, v_t)
            s_new = s0
        s_want = s_new
        s_new = min(s_new, s_cap)
        capped = s_new < s_want - 1e-12
        # Lead limit: along the line, and in the plane (a vehicle pushed off the line).
        s_lead = min(s_new, self.s_veh + L)
        if s_lead > s0:
            q = self.point(s_lead)
            if math.hypot(q[0] - pos[0], q[1] - pos[1]) > L:
                s_lead = s0
        held = s_lead < s_new - 1e-12
        s_new = max(s_lead, min(self.s_veh, s_cap))
        s_new = max(0.0, min(s_new, s_end))
        if dt > 0 and s_new < s0 + self.v_ref * dt - 1e-12:
            if held and not capped:
                # Held back by the lead limit (the guard holding the vehicle): the lead scale
                # below zeroes the feed-forward. v_ref is not wound up, and drops to below the
                # vehicle's own progress (half of it), but not under corner_speed: a restart
                # does not ramp from 0, and the reference moving slower than the vehicle's
                # P-only speed (KP * max_lead) lets the lead come down so the feed-forward
                # returns (keeping v_ref at full speed would pin the lead at max_lead).
                rate = max(0.0, (s_new - s0) / dt)
                self.v_ref = min(self.v_ref, v_prev, max(self.vc, 0.5 * rate))
            else:
                # Stopped by the corner gate / the end: v_ref follows the reference's real rate.
                self.v_ref = min(self.v_ref, max(0.0, (s_new - s0) / dt))
        self.s_ref = s_new
        q = self.point(s_new)
        lead = max(s_new - self.s_veh, math.hypot(q[0] - pos[0], q[1] - pos[1]))
        scale = max(0.0, min(1.0, 1.0 - (lead - 0.7 * L) / (0.3 * L)))
        self.v_ff = self.v_ref * scale if s_new < s_end - 1e-9 else 0.0
        # Brake the feed-forward on the vehicle's own distance to the end.
        self.v_ff = min(self.v_ff, math.sqrt(2.0 * self.accel * max(
            0.0, s_end - stop_m - STOP_MARGIN_M - self.s_veh)))
        tx, ty = self.tangent(s_new)
        return q, (self.v_ff * tx, self.v_ff * ty)


def trim_to_pose(pts, pos, max_s=1.5):
    """pts (list of (x, y)) started at the projection of pos onto the first max_s metres of the
    polyline (the points before it dropped). Unchanged when the projection is the first point."""
    pts = [(float(p[0]), float(p[1])) for p in pts]
    if len(pts) < 2:
        return pts
    f = RouteFollower(0.0, 1.0, 0.0, 1.0)
    s_of = f.build(pts)
    s = f.project(pos, 0.0, max_s)
    if s <= 1e-9:
        return pts
    start = f.point(s)
    rest = [p for p, sp in zip(pts, s_of) if sp > s + 1e-9]
    return [start] + rest if rest else [start]
