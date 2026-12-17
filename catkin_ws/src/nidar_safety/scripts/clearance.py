"""Body-frame clearance geometry for flight_envelope_guard.py (pure numpy, no ROS).

Works on the current LiDAR scan in the vehicle body frame, so it needs neither the FUEL map
nor localisation (PLANNING_DOCS/wall_strike_fix_proposal_2026-11-12.md, P2). All geometry is
2-D: the scan is cropped to a thin horizontal slab around the sensor first.

Frame: body x forward, y left, metres. The vehicle is at the origin; a command is the
horizontal displacement (cx, cy) from the vehicle to the setpoint, in that frame.
"""
import math

import numpy as np

CODE_CLAMP = 'CLEARANCE_CLAMP'
CODE_PUSH = 'CLEARANCE_PUSH'


def crop_scan(xyz, body_half_m=0.12, z_min_m=-0.30, z_max_m=0.15, r_min_m=0.20, r_max_m=2.0):
    """(N,3) body-frame points -> (M,2) xy of the obstacles that matter for horizontal motion.

    Keeps z_min_m < z < z_max_m (LiDAR body frame, z up; the band is asymmetric because the
    rotors sit ~0.20 m below the sensor) and r_min_m <= range <= r_max_m, and drops the vehicle's own body box
    (|x| and |y| < body_half_m: props, landing gear, mounts). Defaults: body box 0.12 m (the
    old 0.30 left the guard blind exactly where contacts happen, 0.16-0.25 m) and r_min 0.20 m,
    FAST-LIO's own blind radius.
    """
    xyz = np.asarray(xyz, dtype=np.float64).reshape(-1, 3)
    if xyz.shape[0] == 0:
        return np.zeros((0, 2))
    ok = np.isfinite(xyz).all(axis=1)
    xyz = xyz[ok]
    r = np.hypot(xyz[:, 0], xyz[:, 1])
    keep = (xyz[:, 2] > z_min_m) & (xyz[:, 2] < z_max_m) & (r >= r_min_m) & (r <= r_max_m)
    keep &= ~((np.abs(xyz[:, 0]) < body_half_m) & (np.abs(xyz[:, 1]) < body_half_m))
    return xyz[keep, :2]


def effective_z_min(z_min_m, height_above_pad_m, low_alt_m=0.60, floor_margin_m=0.10):
    """Raise z_min near the floor so floor returns are never kept.

    Below low_alt_m above the pad/takeoff height, z_min = max(z_min, -(height - floor_margin)).
    height_above_pad_m None (unknown) leaves z_min unchanged.
    """
    if height_above_pad_m is None or height_above_pad_m >= low_alt_m:
        return z_min_m
    return max(z_min_m, -(height_above_pad_m - floor_margin_m))


def nearest_obstacle(pts, spread_m=0.05):
    """(d_min, n_away) for the vehicle at the origin.

    n_away is the unit vector pointing away from the nearest points (all points within
    spread_m of the minimum are averaged, so a flat wall gives its normal rather than the
    direction of one noisy return). (inf, None) for an empty scan.
    """
    if pts.shape[0] == 0:
        return float('inf'), None
    d = np.hypot(pts[:, 0], pts[:, 1])
    d_min = float(d.min())
    near = pts[d <= d_min + spread_m]
    u = near / np.maximum(np.hypot(near[:, 0], near[:, 1]), 1e-9)[:, None]
    m = -u.mean(axis=0)
    nm = float(np.hypot(m[0], m[1]))
    if nm < 1e-6:                       # surrounded symmetrically: no preferred direction
        m = -u[0]
        nm = float(np.hypot(m[0], m[1]))
    return d_min, (m[0] / nm, m[1] / nm)


def clamp_segment(pts, cmd_xy, r_hard, step_m=0.05, max_samples=200):
    """Shorten the segment origin -> cmd_xy to its last sample that is >= r_hard from every point.

    Returns ((x, y), clamped). Assumes the origin itself is already clear (see apply_clearance).
    """
    cx, cy = float(cmd_xy[0]), float(cmd_xy[1])
    length = float(np.hypot(cx, cy))
    if pts.shape[0] == 0 or length < 1e-9:
        return (cx, cy), False
    # Only points within |cmd| + r_hard of the vehicle can be within r_hard of the segment.
    pts = pts[(pts * pts).sum(axis=1) <= (length + r_hard) ** 2]
    if pts.shape[0] == 0:
        return (cx, cy), False
    n = min(max(int(np.ceil(length / step_m)), 1), max_samples)
    t = np.linspace(0.0, 1.0, n + 1)
    s = np.stack([t * cx, t * cy], axis=1)                       # (n+1, 2)
    d2 = ((s[:, None, :] - pts[None, :, :]) ** 2).sum(axis=2).min(axis=1)
    bad = np.nonzero(d2 < r_hard * r_hard)[0]
    if bad.size == 0:
        return (cx, cy), False
    k = max(int(bad[0]) - 1, 0)
    return (float(s[k, 0]), float(s[k, 1])), True


def cap_velocity(vel_xy, d_min, n_away, r_hard, r_slow, gain):
    """Cap the velocity component toward the obstacle at max(0, gain * (d_min - r_hard)).

    Only below r_slow; motion away from or along the wall is untouched. Returns (vx, vy).
    """
    vx, vy = float(vel_xy[0]), float(vel_xy[1])
    if n_away is None or d_min >= r_slow:
        return vx, vy
    toward = -(vx * n_away[0] + vy * n_away[1])
    cap = max(0.0, gain * (d_min - r_hard))
    if toward <= cap:
        return vx, vy
    excess = toward - cap
    return vx + excess * n_away[0], vy + excess * n_away[1]


def sector_obstacles(pts, r_slow, n_sectors=12, spread_m=0.05):
    """Per-angular-sector nearest obstacle within r_slow: list of (d, n_away).

    Corners have two walls; the velocity/accel caps must see both, not just the nearest.
    Computed once per scan. Empty list when nothing is within r_slow.
    """
    if pts.shape[0] == 0:
        return []
    d = np.hypot(pts[:, 0], pts[:, 1])
    m = d < r_slow
    if not m.any():
        return []
    p, d = pts[m], d[m]
    k = (np.floor((np.arctan2(p[:, 1], p[:, 0]) + np.pi) / (2 * np.pi) * n_sectors)
         .astype(int) % n_sectors)
    out = []
    for s in np.unique(k):
        sel = k == s
        dn, n = nearest_obstacle(p[sel], spread_m)
        out.append((dn, n))
    return out


def cap_velocity_sectors(vel_xy, sectors, r_hard, r_slow, gain):
    """cap_velocity applied for every sector obstacle (each only limits its own toward part)."""
    v = (float(vel_xy[0]), float(vel_xy[1]))
    for d, n in sectors:
        v = cap_velocity(v, d, n, r_hard, r_slow, gain)
    return v


def cap_accel_sectors(acc_xy, sectors, r_slow, r_hard=None):
    a = (float(acc_xy[0]), float(acc_xy[1]))
    for d, n in sectors:
        a = cap_accel(a, d, n, r_slow, r_hard)
    return a


def cap_accel(acc_xy, d_min, n_away, r_slow, r_hard=None):
    """Limit the acceleration component toward the obstacle below r_slow (where the velocity cap
    can be active); along-wall and away components pass. Returns (ax, ay).

    r_hard None: the toward component is zeroed (on/off at r_slow, the 12 Nov behaviour).
    2026-11-17 smooth B: with r_hard given it is scaled by (d - r_hard) / (r_slow - r_hard),
    clipped to 0..1, so it fades out between r_slow and r_hard instead of being cut at r_slow
    (zero at and inside r_hard, as before)."""
    ax, ay = float(acc_xy[0]), float(acc_xy[1])
    if n_away is None or d_min >= r_slow:
        return ax, ay
    toward = -(ax * n_away[0] + ay * n_away[1])
    if toward <= 0.0:
        return ax, ay
    if r_hard is not None and r_slow > r_hard:
        keep = min(1.0, max(0.0, (d_min - r_hard) / (r_slow - r_hard)))
        toward *= (1.0 - keep)
    return ax + toward * n_away[0], ay + toward * n_away[1]


def apply_clearance(pts, cmd_xy, vel_xy, r_hard=0.32, r_slow=0.60, gain=1.2, step_m=0.05,
                    near=None, sectors=None, release_m=0.0, latched=False, cap_shape=None,
                    walls=None):
    """Apply the clearance rules to one command.

    pts: (M,2) cropped scan (crop_scan). cmd_xy: displacement vehicle -> setpoint, body frame.
    vel_xy: feed-forward velocity, body frame.
    near: optional precomputed nearest_obstacle(pts) (the guard caches it once per scan).
    sectors: optional sector_obstacles(...) for the velocity cap (default: just the nearest).
    release_m / latched: hysteresis of the PUSH only. After a call that returned CODE_PUSH
    (latched=True) the push keeps acting until d_min >= r_hard + release_m (a release at exactly
    r_hard lets the planner re-accelerate into the wall: push chatter). The clamp and the velocity
    cap always use r_hard, so a 0.95 m door (jambs ~0.415 m) stays passable.
    Returns (cmd_xy, vel_xy, code) with code None / CODE_CLAMP / CODE_PUSH.
    2026-11-20 WS-2 (both None = the behaviour above, unchanged):
    cap_shape: (knee_m, blend_m, soft_mps) -> the velocity cap is cap_velocity_sectors_smooth
      (C1 in distance, toward-wall component only).
    walls: list of (d, n_away) wall sectors (raw, d < slow_m, wall_normal_sectors) -> PUSH and
      CLAMP change only the wall-normal components of the command (push_normal / limit_normal);
      the segment check clamp_segment stays as a backstop and, if it still cuts, the old result
      is used.
    """
    d_min, n = near if near is not None else nearest_obstacle(pts)
    r_push = r_hard + release_m if (latched and release_m > 0.0) else r_hard
    code = None
    if d_min < r_push:
        # Already inside the hard radius: move away from the nearest points until clear.
        # Keep the planner's command and only add the outward component it is missing, so FUEL
        # can still steer away from the wall (replacing it with a pure push = "hover here").
        push = r_push - d_min
        cx, cy = float(cmd_xy[0]), float(cmd_xy[1])
        add = max(0.0, push - (cx * n[0] + cy * n[1]))
        cmd = (cx + add * n[0], cy + add * n[1])
        # The origin is already inside r_hard, so clamp against the current clearance instead:
        # the segment may not approach any point closer than it already is.
        r_cur = max(d_min - 0.005, 0.0)
        done = False
        if walls is not None:
            # WS-2: normal components only (keep FUEL's along-wall part, also in corners).
            c2 = push_normal(cmd, [(d_min, n)] + list(walls), r_push, r_hard)
            _, cut = clamp_segment(pts, c2, r_cur, step_m)
            if not cut and c2[0] * n[0] + c2[1] * n[1] >= push - 1e-9:
                cmd, done = c2, True
        if not done:
            cmd, _ = clamp_segment(pts, cmd, r_cur, step_m)
            if cmd[0] * n[0] + cmd[1] * n[1] < push - 1e-9:
                # Corner: the clamp cut the outward part. Fall back to the pure push, clamped.
                cmd, _ = clamp_segment(pts, (n[0] * push, n[1] * push), r_cur, step_m)
        code = CODE_PUSH
    else:
        cmd, clamped = clamp_segment(pts, cmd_xy, r_hard, step_m)
        if clamped:
            code = CODE_CLAMP
            if walls is not None:
                # WS-2: remove only the toward-wall excess, keep the along-wall part; the segment
                # check stays the backstop (it shortens the normal-limited command if needed).
                c2 = limit_normal(cmd_xy, walls, r_hard)
                cmd, _ = clamp_segment(pts, c2, r_hard, step_m)
    if sectors is None:
        sectors = [(d_min, n)]
    if cap_shape is not None:
        vel = cap_velocity_sectors_smooth(vel_xy, sectors, r_hard, r_slow, gain, *cap_shape)
    else:
        vel = cap_velocity_sectors(vel_xy, sectors, r_hard, r_slow, gain)
    return cmd, vel, code


def toward_speed(vel_xy, n_away):
    """Speed component toward an obstacle (>= 0); n_away is the unit vector pointing away from it."""
    if n_away is None:
        return 0.0
    return max(0.0, -(float(vel_xy[0]) * n_away[0] + float(vel_xy[1]) * n_away[1]))


def max_toward_speed(vel_xy, sectors):
    """Largest speed toward any sector obstacle (diag clr_vn)."""
    return max([toward_speed(vel_xy, n) for _, n in sectors], default=0.0)


def predict_sectors(sectors, vel_xy, lookahead_s):
    """Sector distances moved to where the vehicle will be in lookahead_s at the measured speed:
    d - v_toward * lookahead_s (never below 0). The velocity cap evaluated on these starts
    braking earlier, which absorbs the scan age and the PX4 velocity-loop lag."""
    if lookahead_s <= 0.0 or vel_xy is None:
        return list(sectors)
    return [(max(0.0, d - toward_speed(vel_xy, n) * lookahead_s), n) for d, n in sectors]


def brake_accel(acc_xy, vel_xy, sectors, r_hard, a_max, v_dead=0.05, eps=0.05):
    """Extra acceleration (ax, ay) pointing away from the walls the vehicle is closing on.

    Per sector obstacle (d, n_away) with measured toward speed v_n > v_dead the deceleration
    needed to stop at r_hard is a = v_n^2 / (2 * max(d - r_hard, eps)). The planner's own
    acceleration already counts if it points away (cap_accel_sectors first removed its toward
    part); only the missing part is added. The sum is capped at a_max (own cap, separate from
    the feed-forward cap). vel_xy None or inside the dead band: (0, 0).
    """
    if vel_xy is None:
        return 0.0, 0.0
    bx = by = 0.0
    for d, n in sectors:
        if n is None:
            continue
        vn = toward_speed(vel_xy, n)
        if vn <= v_dead:
            continue
        a_req = vn * vn / (2.0 * max(d - r_hard, eps))
        have = max(0.0, float(acc_xy[0]) * n[0] + float(acc_xy[1]) * n[1])
        add = a_req - have
        if add > 0.0:
            bx += add * n[0]
            by += add * n[1]
    nb = math.hypot(bx, by)
    if nb > a_max > 0.0:
        bx, by = bx * a_max / nb, by * a_max / nb
    elif a_max <= 0.0:
        return 0.0, 0.0
    return bx, by


# ---------------------------------------------------------------------------------------------
# 2026-11-17 smooth B: smoothing of the clearance layer (PLANNING_DOCS/jerky_motion_diagnosis_
# 2026-11-17.md causes 2 and 3). hard_m / slow_m and the push are unchanged; every function below
# is only used when its yaml parameter enables it (the defaults keep the 12 Nov behaviour).
# ---------------------------------------------------------------------------------------------

def brake_accel_smooth(acc_xy, vel_xy, sectors, r_hard, a_max, a_on, a_full, t_lag=0.15,
                       v_dead=0.15, dead_s_m=0.15, cos0=0.0, cos1=0.0, urgent_ttc=0.35,
                       eps=0.005, in_stop_s=0.0, margins=None, t_min=0.0):
    """2026-11-17 smooth B. Bounded, continuous braking accel. Returns (bx, by, urgent).

    Per sector obstacle (d, n_away), toward speed v_n, s = d - r_hard:
    * a_req = v_n^2 / (2 * max(s - v_n * t_lag, eps)) is the constant deceleration that stops
      the vehicle at r_hard after t_lag of latency (brake filter + PX4); continuous in v_n and d,
      bounded by a_max (a slow creep close to r_hard asks little; a fast one the cap).
      Inside r_hard (s <= 0) the ramp below is skipped: any closing speed gets a_req in full.
    * Brake = a_req * clip((a_req - a_on) / (a_full - a_on), 0, 1), capped at a_max. Zero while the
      vehicle is comfortably inside its stopping envelope (a_req < a_on), exactly a_req once
      a_req >= a_full: if the vehicle has not slowed by then it is braked to stop at r_hard. The
      old law braked a_req from any speed above v_dead (on/off chatter at v_dead) and jumped to
      the cap close to r_hard.
    * Dead band v_dead, and a_on / a_full with it, shrink linearly to 0 over the last dead_s_m
      before r_hard: close to r_hard the brake is exactly a_req, so a slow creep cannot coast
      into the hard zone (with the thresholds fixed it would: a_req of a 0.14 m/s creep stays
      below a_on all the way in).
    * Direction weight: walls oblique to the direction of motion count less; with
      c = v_n / |v|, w = clip((c - cos0) / (cos1 - cos0), 0, 1) (cos1 <= cos0: always 1). A wall
      reached within urgent_ttc (s / v_n) always gets w = 1.
    * urgent = some sector is braking with s <= 0 or s / v_n < urgent_ttc: the caller must not
      rate-limit / low-pass the output then (a genuine stop is never delayed).
    The planner's own accel away from the wall counts (only the missing part is added); the sum
    is capped at a_max, as in brake_accel.
    2026-11-20 WS-2 in_stop_s > 0: inside hard_m the brake is at least v_n / in_stop_s, so a slow
    creep (a_req = v_n^2 / 2 eps is tiny at mm/s) is stopped within ~in_stop_s instead of drifting
    on into the hard zone. 0 = off (the law above unchanged).
    2026-11-20 WS-2 margins: optional per-sector list m_i (aligned with sectors) of the fit margin
    by which entry i was moved closer (d = true distance - m_i). Outside the true hard_m such an
    entry brakes max(a1, a2): a1 = v_n^2 / 2 max(s - v_n t_lag, 0.4 m_i) stops at hard_m + m_i
    (ramped like above while s > dead_s_m), with a distance floor instead of eps so it is the
    same continuous formula on both sides of the shifted target (no emergency bang-bang between
    the two walls of a corridor narrower than 2 (hard_m + m_i)); a2 is the exact stop at the true
    hard_m. Its dead band uses the true distance. Inside the true hard_m: the law above.
    2026-11-21 jerk fix, t_min > 0: the stopping distance in a_req is floored at v_n * t_min as
    well as eps, so a_req <= v_n / (2 t_min). With only the 5 mm eps, a_req is singular at the
    hard line (v_n^2 / 0.01: a 0.15 m/s creep 1.5 cm from hard_m asks 2.25 m/s^2, capped at
    a_max), and on the urgent path those near-singular values reach PX4's acceleration
    feed-forward unfiltered. A fast approach still gets a_max (v_n >= 2 a_max t_min). A creep
    is stopped over v_n * t_min instead of ~eps. This is the same scale as in_stop_s inside
    hard_m (v_n / in_stop_s), which is unchanged. 0 = off (the law above, exactly).
    """
    if vel_xy is None or a_max <= 0.0:
        return 0.0, 0.0, False
    t_min = max(0.0, float(t_min))
    vx, vy = float(vel_xy[0]), float(vel_xy[1])
    speed = math.hypot(vx, vy)
    bx = by = 0.0
    urgent = False
    for i, (d, n) in enumerate(sectors):
        if n is None:
            continue
        vn = toward_speed((vx, vy), n)
        s = d - r_hard
        m_i = float(margins[i]) if margins is not None and i < len(margins) else 0.0
        if m_i > 0.0 and s + m_i > 0.0:
            # Fit-margin entry (d = true distance - m_i), vehicle outside the true hard_m.
            st = s + m_i
            # dead band of the TRUE distance: measured-speed noise near the shifted target does
            # not flip the brake (in a corridor narrower than 2 (hard_m + m) both walls are there)
            vd = v_dead * (1.0 if dead_s_m <= 0.0 else min(1.0, st / dead_s_m))
            if vn <= vd or vn <= 0.0:
                continue
            # stop at hard_m + m_i, with a floor eps_m on the distance instead of eps: the same
            # formula on both sides of the shifted target (continuous, no emergency bang-bang
            # inside the margin band) ...
            eps_m = max(eps, 0.4 * m_i, vn * t_min)
            a1 = vn * vn / (2.0 * max(s - vn * t_lag, eps_m))
            if s > dead_s_m and a_full > a_on:
                a1 *= min(1.0, max(0.0, (a1 - a_on) / (a_full - a_on)))
            # ... and never less than the exact stop at the true hard_m
            a2 = vn * vn / (2.0 * max(st - vn * t_lag, eps, vn * t_min))
            a = min(a_max, max(a1, a2))
            if a <= 0.0:
                continue
            near = (s > 0.0 and s / vn < urgent_ttc) or st / vn < urgent_ttc
            if not near and cos1 > cos0 and speed > 1e-6:
                c = vn / speed
                a *= min(1.0, max(0.0, (c - cos0) / (cos1 - cos0)))
                if a <= 0.0:
                    continue
            have = max(0.0, float(acc_xy[0]) * n[0] + float(acc_xy[1]) * n[1])
            add = a - have
            if add > 0.0:
                bx += add * n[0]
                by += add * n[1]
                urgent = urgent or near
            continue
        if m_i > 0.0:
            s = s + m_i                 # inside the true hard_m: the normal law on the true distance
        ks = 1.0 if dead_s_m <= 0.0 else min(1.0, max(0.0, s) / dead_s_m)
        vd, on, full = v_dead * ks, a_on * ks, a_full * ks
        if vn <= vd or vn <= 0.0:
            continue
        se = max(s - vn * t_lag, eps, vn * t_min)
        a_req = vn * vn / (2.0 * se)
        if s <= 0.0 and in_stop_s > 0.0:
            a_req = max(a_req, vn / in_stop_s)
        if s <= 0.0:
            w = 1.0                     # inside hard_m: any closing speed is braked in full
        elif full > on:
            w = min(1.0, max(0.0, (a_req - on) / (full - on)))
        else:
            w = 1.0 if a_req >= on else 0.0
        if dead_s_m > 0.0 and s < dead_s_m:
            w = 1.0                     # last dead_s_m: brake exactly a_req (no creep through)
        a = min(a_max, a_req * w)
        if a <= 0.0:
            continue
        near = s <= 0.0 or s / vn < urgent_ttc
        if not near and cos1 > cos0 and speed > 1e-6:
            c = vn / speed
            a *= min(1.0, max(0.0, (c - cos0) / (cos1 - cos0)))
            if a <= 0.0:
                continue
        have = max(0.0, float(acc_xy[0]) * n[0] + float(acc_xy[1]) * n[1])
        add = a - have
        if add > 0.0:
            bx += add * n[0]
            by += add * n[1]
            urgent = urgent or near
    nb = math.hypot(bx, by)
    if nb > a_max:
        bx, by = bx * a_max / nb, by * a_max / nb
    return bx, by, urgent


class VectorSmoother(object):
    """2026-11-17 smooth B. First-order low-pass (tau_s) then a rate limit on a 2-D vector:
    magnitude growth at most rate_on per second, shrink / turn at most rate_off per second.
    tau_s <= 0: no low-pass; rate <= 0: that limit is off. reset(v) makes the output v at once
    (urgent brake, push, landing)."""

    def __init__(self, tau_s=0.0, rate_on=0.0, rate_off=0.0):
        self.tau_s, self.rate_on, self.rate_off = tau_s, rate_on, rate_off
        self.lp = (0.0, 0.0)
        self.out = (0.0, 0.0)

    def reset(self, v=(0.0, 0.0)):
        self.lp = self.out = (float(v[0]), float(v[1]))
        return self.out

    def step(self, target, dt):
        dt = max(0.0, float(dt))
        tx, ty = float(target[0]), float(target[1])
        if self.tau_s > 0.0:
            k = dt / (self.tau_s + dt) if dt > 0.0 else 0.0
            self.lp = (self.lp[0] + (tx - self.lp[0]) * k, self.lp[1] + (ty - self.lp[1]) * k)
        else:
            self.lp = (tx, ty)
        dx, dy = self.lp[0] - self.out[0], self.lp[1] - self.out[1]
        grow = math.hypot(*self.lp) > math.hypot(*self.out)
        rate = self.rate_on if grow else self.rate_off
        dn = math.hypot(dx, dy)
        if rate > 0.0 and dn > rate * dt:
            k = rate * dt / dn
            dx, dy = dx * k, dy * k
        self.out = (self.out[0] + dx, self.out[1] + dy)
        return self.out


def limit_toward(v_out, v_ref, sectors):
    """2026-11-17 smooth B. Protective-change override for a rate limiter's output: if v_out
    (the smoothed value) is more toward any sector wall (d, n_away) than v_ref (the guard's
    command), v_ref itself is returned; otherwise v_out. So only changes INTO walls, releases
    and changes away from walls are smoothed, and every protective change (slowing toward a
    wall, the velocity cap engaging, brake onset) passes at once. Returning v_ref (rather than
    projecting onto each sector normal in turn) never over-corrects and never adds sideways
    motion nobody commanded. Returns (x, y)."""
    x, y = float(v_out[0]), float(v_out[1])
    rx, ry = float(v_ref[0]), float(v_ref[1])
    for _, n in sectors:
        if n is None:
            continue
        if -(x * n[0] + y * n[1]) > -(rx * n[0] + ry * n[1]) + 1e-12:
            return rx, ry
    return x, y


def cap_displacement_sectors(cmd_xy, vel_in, sectors, r_hard, r_slow, gain, lead_s,
                             cap_shape=None):
    """2026-11-17 smooth B. Position counterpart of cap_velocity_sectors: for every sector whose
    velocity cap binds (toward speed of vel_in > gain * (d - r_hard), d < r_slow), the toward-wall
    part of the vehicle -> setpoint displacement is limited to max(0, cap) * lead_s, so PX4's
    position term (MPC_XY_P x error) does not push toward the wall against the capped velocity
    feed-forward. Along-wall and away parts are untouched. Returns (x, y).
    2026-11-20 WS-2: cap_shape (knee_m, blend_m, soft_mps) uses the C1 limit cap_speed and the
    soft-limited speed `out` (the one cap_velocity_smooth sends) instead of gain * (d - r_hard),
    and the allowed toward displacement is out * lead_s + (t - out * lead_s) * (out / toward)^4:
    continuous, equal to the full displacement t while nothing is limited."""
    x, y = float(cmd_xy[0]), float(cmd_xy[1])
    for d, n in sectors:
        if n is None or d >= r_slow:
            continue
        if cap_shape is not None:
            knee_m, blend_m, soft_mps = cap_shape
            cap = cap_speed(d, r_hard, r_slow, gain, knee_m, blend_m)
            tw = toward_speed(vel_in, n)
            out = soft_limit(tw, cap, soft_mps)
            if out >= tw:
                continue
            # continuous in the speed ratio r = out / tw: the whole displacement while the cap
            # does not bind (r = 1), down to out * lead_s once it binds hard (r -> 0); the old
            # switch to cap * lead_s jumped by up to the full lead distance.
            r = out / tw if tw > 1e-9 else 0.0
            t = -(x * n[0] + y * n[1])
            base = out * lead_s
            allow = base + max(0.0, t - base) * r ** 4
        else:
            cap = max(0.0, gain * (d - r_hard))
            if toward_speed(vel_in, n) <= cap:
                continue
            allow = cap * lead_s
        t = -(x * n[0] + y * n[1])
        if t > allow:
            x += (t - allow) * n[0]
            y += (t - allow) * n[1]
    return x, y



def stop_distance(v, a_stop, t_lat):
    """2026-11-22 stop fix. Distance to stop from speed v (>= 0): v t_lat + v^2 / (2 a_stop)
    (no quadratic term for a_stop <= 0)."""
    v = max(0.0, float(v))
    return v * max(0.0, t_lat) + (v * v / (2.0 * a_stop) if a_stop > 0.0 else 0.0)


def cap_displacement_stop(cmd_xy, sectors, vel_meas, vel_ff, r_hard, r_slow, a_stop, t_lat,
                          margin_m=0.0, passes=3):
    """2026-11-22 stop fix. Stopping-distance limit on the vehicle -> setpoint displacement, for
    EVERY wall sector (d, n_away) with d < r_slow, whatever the feed-forward says: the part toward
    that wall is at most max(0, d - r_hard - margin_m - stop_distance(v)), v = the larger of the
    measured (vel_meas, None = unknown) and feed-forward (vel_ff) speeds toward it. With v = 0 the
    setpoint may still reach hard_m (same as clamp_segment); the faster the vehicle closes, the
    earlier the setpoint stops, so PX4's position term starts braking before hard_m.
    Along-wall and away parts are untouched; a few passes settle corners. Returns (x, y)."""
    x, y = float(cmd_xy[0]), float(cmd_xy[1])
    lim = []
    for d, n in sectors:
        if n is None or not d < r_slow:
            continue
        v = toward_speed(vel_ff, n) if vel_ff is not None else 0.0
        if vel_meas is not None:
            v = max(v, toward_speed(vel_meas, n))
        lim.append((n, max(0.0, d - r_hard - margin_m - stop_distance(v, a_stop, t_lat))))
    for _ in range(passes):
        moved = False
        for n, allow in lim:
            t = -(x * n[0] + y * n[1])
            if t > allow + 1e-12:
                x += (t - allow) * n[0]
                y += (t - allow) * n[1]
                moved = True
        if not moved:
            break
    return x, y


def push_velocity(vel_xy, walls, r_push, gain, damp, v_max, vel_meas=None):
    """2026-11-22 stop fix. Velocity feed-forward on a PUSH: along the normal n of every wall
    (d, n_away) with d < r_push the outward component is raised to at least
    min(v_max, gain (r_push - d) + damp x measured speed toward that wall); FUEL's along-wall
    part and any larger outward part stay. Returns (x, y)."""
    x, y = float(vel_xy[0]), float(vel_xy[1])
    for d, n in walls:
        if n is None or not d < r_push:
            continue
        vt = toward_speed(vel_meas, n) if vel_meas is not None else 0.0
        need = min(max(0.0, v_max), gain * (r_push - d) + max(0.0, damp) * vt)
        out = x * n[0] + y * n[1]
        if out < need:
            x += (need - out) * n[0]
            y += (need - out) * n[1]
    return x, y


# --- 2026-11-28 strike fix F3: push / brake closed on the scanned distance ---------------------
# (run 20261128_191917). In all 5 maze strikes the guard saw
# the wall and pushed, but push damping and brake used PX4's EKF velocity, which drifted
# 0.1-0.34 m/s AWAY from the wall; PX4 tracked that biased velocity to the pushed setpoint and
# the true motion stayed toward the wall while the scanned distance kept falling below hard_m.

class ClosureTracker(object):
    """Short history of the scanned distance per wall, keyed by the wall normal in the WORLD
    frame (yaw-independent), and a least-squares closing-rate estimate.

    update(t, walls_w) once per NEW scan with that scan's walls (d, n_away_world); several
    entries of one wall (sectors + nearest point) go to one track as their minimum. A track
    whose distance jumps by more than jump_m between scans (another wall took the sector) is
    restarted; a track not seen for lost_s is dropped (sector lost) with its escalation.
    closing_rate(n) = -d(dist)/dt (m/s, > 0 = closing) of the track matching n, None unless it
    has >= min_n samples spanning >= 0.6 window_s (a fresh / restarted track is not trusted).
    Each track also carries 'esc', the F3 escalation (m/s) kept by the guard.
    """

    def __init__(self, window_s=0.5, min_n=4, match_cos=0.866, jump_m=0.08, lost_s=0.35,
                 max_tracks=6):
        self.window_s, self.min_n, self.match_cos = window_s, min_n, match_cos
        self.jump_m, self.lost_s, self.max_tracks = jump_m, lost_s, max_tracks
        self.tracks = []
        self.last_t = None

    def reset(self):
        self.tracks = []
        self.last_t = None

    def _match(self, n):
        best, best_dot = None, self.match_cos
        for i, tr in enumerate(self.tracks):
            dot = tr['n'][0] * n[0] + tr['n'][1] * n[1]
            if dot >= best_dot:
                best, best_dot = i, dot
        return best

    def update(self, t, walls_w):
        """Add one scan. walls_w: iterable of (d, n_away_world); n None entries are ignored."""
        t = float(t)
        if self.last_t is not None and t <= self.last_t:
            return                                   # same scan again (dedupe by stamp)
        self.last_t = t
        seen = set()
        walls = sorted(((float(d), n) for d, n in walls_w
                        if n is not None and math.isfinite(float(d))), key=lambda w: w[0])
        for d, n in walls:
            i = self._match(n)
            if i is not None and i in seen:
                continue                             # nearer entry of the same wall already in
            if i is None:
                self.tracks.append({'n': (float(n[0]), float(n[1])), 'samples': [(t, d)],
                                    't_last': t, 'esc': 0.0})
                seen.add(len(self.tracks) - 1)
                continue
            tr = self.tracks[i]
            if abs(d - tr['samples'][-1][1]) > self.jump_m:
                tr['samples'] = [(t, d)]             # sector identity change: restart history
                tr['esc'] = 0.0
            else:
                tr['samples'].append((t, d))
            tr['n'] = (float(n[0]), float(n[1]))
            tr['t_last'] = t
            seen.add(i)
        keep = []
        for tr in self.tracks:
            if t - tr['t_last'] > self.lost_s:
                continue                             # sector lost: drop (escalation with it)
            last_sm = tr['samples'][-1]
            tr['samples'] = [sm for sm in tr['samples']
                             if t - sm[0] <= self.window_s + 1e-9] or [last_sm]   # never empty
            keep.append(tr)
        keep.sort(key=lambda tr: tr['samples'][-1][1])
        self.tracks = keep[:self.max_tracks]

    def track_for(self, n):
        i = None if n is None else self._match(n)
        return None if i is None else self.tracks[i]

    def rate_of(self, tr):
        """Closing rate (m/s, > 0 = distance falling) of a track, or None if not trusted."""
        if tr is None:
            return None
        sm = tr['samples']
        if len(sm) < self.min_n or sm[-1][0] - sm[0][0] < 0.6 * self.window_s:
            return None
        ts = np.array([s[0] for s in sm])
        ds = np.array([s[1] for s in sm])
        tc = ts - ts.mean()
        den = float(np.dot(tc, tc))
        if den <= 0.0:
            return None
        return -float(np.dot(tc, ds - ds.mean())) / den

    def closing_rate(self, n):
        return self.rate_of(self.track_for(n))


def push_velocity_scan(vel_xy, walls, r_push, gain, damp, v_max, vel_meas, v_close, esc,
                       v_max_scan):
    """2026-11-28 F3: push_velocity with, per wall (aligned lists), the inward speed
    max(measured toward speed, v_close) (v_close None = measured only) and an escalation esc
    (m/s) added on top of the min(v_max, ...) need; that total is capped at
    max(v_max, v_max_scan). With every v_close None and esc 0 this is push_velocity exactly."""
    x, y = float(vel_xy[0]), float(vel_xy[1])
    items = [(d, n, vc, e) for (d, n), vc, e in zip(walls, v_close, esc)
             if n is not None and d < r_push]
    # Opposing walls (n_i . n_j < -0.5, both inside r_push): the escalation only acts for the
    # nearer wall of such a pair, and that wall is applied last so the shared axis is resolved
    # from its need (no last-wall-wins push toward the nearer wall).
    opp_far = set()
    for i, (di, ni, _, _) in enumerate(items):
        for j, (dj, nj, _, _) in enumerate(items):
            if i != j and dj < di and ni[0] * nj[0] + ni[1] * nj[1] < -0.5:
                opp_far.add(i)
    order = list(range(len(items)))
    if opp_far:
        order.sort(key=lambda k: -items[k][0])       # stable: nearest wall last
    for k in order:
        d, n, vc, e = items[k]
        vt = toward_speed(vel_meas, n) if vel_meas is not None else 0.0
        if vc is not None and vc > vt:
            vt = vc
        need = min(max(0.0, v_max), gain * (r_push - d) + max(0.0, damp) * vt)
        if e > 0.0 and k not in opp_far:
            # fades to 0 at r_push (no step when the escalation is released / the wall leaves)
            e = e * min(1.0, (r_push - d) / 0.05)
            need = min(max(v_max, v_max_scan), need + e)
        out = x * n[0] + y * n[1]
        if out < need:
            x += (need - out) * n[0]
            y += (need - out) * n[1]
    return x, y


def raise_toward_speed(vel_xy, walls, v_close):
    """2026-11-28 F3: velocity whose toward speed along each wall normal (aligned v_close) is at
    least v_close (None entries skipped): the brake's inward speed max(measured, scanned); a
    measured outward component is replaced (the scan says it closes). vel_xy None = (0, 0)."""
    x, y = (0.0, 0.0) if vel_xy is None else (float(vel_xy[0]), float(vel_xy[1]))
    for (d, n), vc in zip(walls, v_close):
        if n is None or vc is None:
            continue
        vt = -(x * n[0] + y * n[1])                  # signed: < 0 = moving away (EKF bias)
        if vc > vt:
            x -= (vc - vt) * n[0]
            y -= (vc - vt) * n[1]
    return x, y


def filter_sectors(cur, prev, r_slow, hyst_m=0.0, alpha_up=0.3, rise_mps=0.5, dt=0.1,
                   match_cos=0.866):
    """2026-11-17 smooth B. Scan-to-scan filter of the sector obstacles used by the velocity cap.

    cur: this scan's sector_obstacles (computed out to r_slow + hyst_m). prev: the previous
    filtered list already moved into the current body frame (transform_sectors), or None.
    A current sector matched to a previous one (normals within acos(match_cos)):
    * closer than before: taken at once (an approaching wall is never delayed);
    * farther: rises by alpha_up of the difference, at most rise_mps * dt (scan noise and a
      wall that just left no longer make the cap flicker; the cap releases at a bounded rate);
    * normal: half-way between the old and new normal.
    Hysteresis: a sector at r_slow..r_slow + hyst_m is kept only if it was already engaged
    (matched); new ones need d < r_slow. Returns the filtered list of (d, n_away).
    """
    out = []
    for d, n in cur:
        if n is None:
            continue
        best, best_dot = None, match_cos
        for dp, np_ in (prev or []):
            dot = n[0] * np_[0] + n[1] * np_[1]
            if dot >= best_dot:
                best, best_dot = (dp, np_), dot
        if best is None:
            if d < r_slow:
                out.append((d, n))
            continue
        dp, np_ = best
        if d > r_slow + hyst_m:
            continue
        if d <= dp:
            df = d
        else:
            df = dp + min(alpha_up * (d - dp), rise_mps * max(dt, 0.0))
        mx, my = 0.5 * (n[0] + np_[0]), 0.5 * (n[1] + np_[1])
        nm = math.hypot(mx, my)
        nf = (mx / nm, my / nm) if nm > 1e-6 else n
        out.append((df, nf))
    return out


def transform_sectors(sectors, from_pose, to_pose, as_lines=False):
    """Move sector obstacles (d, n_away) taken at from_pose=(x, y, yaw) into the body frame at
    to_pose (the obstacle point is -n_away * d). Returns a list of (d, n_away).
    2026-11-20 WS-2 as_lines: each entry is a wall line instead (wall_normal_sectors): its normal
    turns with the yaw change only and its distance changes by the motion along the normal (a
    point model would tilt a wall's normal while the vehicle flies along it)."""
    if not sectors:
        return []
    if as_lines:
        fx, fy, fyaw = from_pose
        tx, ty, tyaw = to_pose
        cf, sf = math.cos(fyaw), math.sin(fyaw)
        ct, st = math.cos(tyaw), math.sin(tyaw)
        out = []
        for d, n in sectors:
            nwx, nwy = cf * n[0] - sf * n[1], sf * n[0] + cf * n[1]
            wx, wy = fx - nwx * d, fy - nwy * d                     # a point on the wall line
            dn = (tx - wx) * nwx + (ty - wy) * nwy
            if dn > 1e-6:
                out.append((dn, (ct * nwx + st * nwy, -st * nwx + ct * nwy)))
        return out
    pts = np.array([[-n[0] * d, -n[1] * d] for d, n in sectors])
    q = transform_points(pts, from_pose, to_pose)
    out = []
    for p in q:
        d = float(math.hypot(p[0], p[1]))
        if d > 1e-6:
            out.append((d, (-p[0] / d, -p[1] / d)))
    return out


def transform_points(pts, from_pose, to_pose):
    """Re-express body-frame points taken at from_pose=(x, y, yaw) in the body frame at to_pose.

    Both poses are in one common frame (camera_init), yaw about +z. (M,2) in, (M,2) out.
    """
    pts = np.asarray(pts, dtype=np.float64).reshape(-1, 2)
    if pts.shape[0] == 0:
        return pts
    fx, fy, fyaw = from_pose
    tx, ty, tyaw = to_pose
    cf, sf = math.cos(fyaw), math.sin(fyaw)
    wx = fx + cf * pts[:, 0] - sf * pts[:, 1]
    wy = fy + sf * pts[:, 0] + cf * pts[:, 1]
    ct, st = math.cos(tyaw), math.sin(tyaw)
    dx, dy = wx - tx, wy - ty
    return np.stack([ct * dx + st * dy, -st * dx + ct * dy], axis=1)


def _sector_index(pts, n_sectors):
    return (np.floor((np.arctan2(pts[:, 1], pts[:, 0]) + np.pi) / (2 * np.pi) * n_sectors)
            .astype(int) % n_sectors)


def merge_memory(live_pts, memory, now_s, pose, memory_s, body_half_m=0.12, n_sectors=12,
                 live_min_pts=3, per_sector=50):
    """Live scan plus remembered points, only where the live scan has no coverage.

    memory: list of (stamp_s, pts_body, (x, y, yaw)) older than the live scan, kept for memory_s.
    Their points are moved into the current body frame (pose) and the own-body box is dropped.
    A remembered point is used only in an angular sector (n_sectors, as sector_obstacles) where
    the live scan has fewer than live_min_pts points -- the rear hole -- so memory never
    contradicts a live view (door jambs, moving past a corner). At most per_sector remembered
    points per sector (even stride). memory_s <= 0 returns the live scan unchanged.
    """
    if memory_s <= 0.0 or not memory or pose is None:
        return live_pts
    parts = []
    for t, p, ps in memory:
        if now_s - t > memory_s or p.shape[0] == 0 or ps is None:
            continue
        parts.append(transform_points(p, ps, pose))
    if not parts:
        return live_pts
    old = np.concatenate(parts, axis=0)
    old = old[~((np.abs(old[:, 0]) < body_half_m) & (np.abs(old[:, 1]) < body_half_m))]
    if old.shape[0] == 0:
        return live_pts
    live_cnt = (np.bincount(_sector_index(live_pts, n_sectors), minlength=n_sectors)
                if live_pts.shape[0] else np.zeros(n_sectors, dtype=int))
    k = _sector_index(old, n_sectors)
    keep = []
    for sct in range(n_sectors):
        if live_cnt[sct] >= live_min_pts:
            continue
        idx = np.nonzero(k == sct)[0]
        if idx.size > per_sector:
            idx = idx[np.linspace(0, idx.size - 1, per_sector).astype(int)]
        keep.append(idx)
    if not keep:
        return live_pts
    return np.concatenate([live_pts, old[np.concatenate(keep)]], axis=0)


def scan_is_fresh(age_s, stale_s):
    return age_s is not None and 0.0 <= age_s <= stale_s


# ---------------------------------------------------------------------------------------------
# 2026-11-18 rear: rear blind spot of the 20 deg nose-down Mid-360.
# Behind the vehicle the lowest ray is ~+13 deg, so a wall directly behind returns in-band
# (z < 0.15 m) points only within ~0.45 m of the sensor; 0.45-0.85 m behind is invisible to the
# guard (run 20261117_184516: strike at t~494 s flying backwards, the guard read 0.72-0.79 m).
# Three layers, all neutral-able from the yaml:
#   1. crop_scan_rear: in a rear cone (|bearing| >= rear_cone) the band top is rear_z_max_m (0.30)
#      instead of z_max (0.15): the arena walls are vertical, so their upper part implies the
#      part at rotor height. Live data, no pose dependence.
#   2. RearMemory: a short-lived world-frame (camera_init) obstacle memory of in-band points,
#      used only in rear-cone bins the live scan has no in-band points in.
#   3. rear_cap_sectors: a commanded velocity more than ~110 deg off the heading into a sector
#      with no in-band data (live or memory) is capped (virtual cap sector), unless the memory
#      shows that sector's wall beyond slow_m.
# ---------------------------------------------------------------------------------------------

def crop_scan_rear(xyz, rear_cone_rad, rear_z_max_m, body_half_m=0.12, z_min_m=-0.30,
                   z_max_m=0.15, r_min_m=0.20, r_max_m=2.0):
    """2026-11-18 rear. crop_scan with the band top raised to rear_z_max_m for points whose
    bearing |atan2(y, x)| >= rear_cone_rad (behind the vehicle). rear_z_max_m <= z_max_m (or
    rear_cone_rad > pi) is exactly crop_scan."""
    if rear_z_max_m <= z_max_m or rear_cone_rad > math.pi:
        return crop_scan(xyz, body_half_m, z_min_m, z_max_m, r_min_m, r_max_m)
    xyz = np.asarray(xyz, dtype=np.float64).reshape(-1, 3)
    if xyz.shape[0] == 0:
        return np.zeros((0, 2))
    xyz = xyz[np.isfinite(xyz).all(axis=1)]
    x, y, z = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    r = np.hypot(x, y)
    # |bearing| >= cone  <=>  x <= r cos(cone)  (no atan2 per point)
    rear = x <= r * math.cos(rear_cone_rad)
    top = np.where(rear, rear_z_max_m, z_max_m)
    keep = (z > z_min_m) & (z < top) & (r >= r_min_m) & (r <= r_max_m)
    keep &= ~((np.abs(x) < body_half_m) & (np.abs(y) < body_half_m))
    return xyz[keep, :2]


def _world_to_body(xy, pose):
    x0, y0, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = xy[:, 0] - x0, xy[:, 1] - y0
    return np.stack([c * dx + s * dy, -s * dx + c * dy], axis=1)


def _body_to_world(pts, pose):
    x0, y0, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return np.stack([x0 + c * pts[:, 0] - s * pts[:, 1], y0 + s * pts[:, 0] + c * pts[:, 1]],
                    axis=1)


def _bin_index(pts, n_bins):
    return _sector_index(pts, n_bins)


class RearMemory(object):
    """2026-11-18 rear. World-frame (camera_init) 2D obstacle memory for the rear blind cone.

    update(live_pts, pose, now_s) once per scan with the cropped in-band body-frame points and the
    LIO pose (x, y, yaw):
      * voxels older than keep_s or farther than radius_m from the vehicle are dropped;
      * a voxel is cleared when the live scan sees THROUGH it: its clear_bins bearing bin holds
        live points, the nearest of them farther than the voxel + clear_margin_m;
      * the live points (within radius_m) are inserted, one representative point per voxel_m
        cell (the measured point, not the cell centre), stamped now;
      * at most max_voxels are kept (newest first).
    points_body(pose, live_pts) returns the remembered points in the current body frame that lie
    in the rear cone (|bearing| >= cone_rad) AND in a use_bins bin where the live scan has fewer
    than live_min_pts points -- memory never overrides a live view. The caller resets() on a
    pose jump. Pure numpy, no KD-tree: sort/unique on int64 cell keys."""

    def __init__(self, voxel_m=0.05, keep_s=20.0, radius_m=2.0, max_voxels=4000,
                 clear_margin_m=0.10, clear_bins=180, cone_deg=110.0, use_bins=36,
                 live_min_pts=1, body_half_m=0.12):
        self.voxel_m = float(voxel_m)
        self.keep_s = float(keep_s)
        self.radius_m = float(radius_m)
        self.max_voxels = int(max_voxels)
        self.clear_margin_m = float(clear_margin_m)
        self.clear_bins = int(clear_bins)
        self.cone_rad = math.radians(float(cone_deg))
        self.use_bins = int(use_bins)
        self.live_min_pts = int(live_min_pts)
        self.body_half_m = float(body_half_m)
        self.reset()

    def reset(self):
        self.keys = np.zeros(0, dtype=np.int64)
        self.xy = np.zeros((0, 2))
        self.t = np.zeros(0)
        self.n_cleared = 0

    def size(self):
        return int(self.keys.shape[0])

    def _keys(self, xy):
        ij = np.floor(xy / self.voxel_m).astype(np.int64)
        return (ij[:, 0] << 32) + (ij[:, 1] & 0xffffffff)

    def update(self, live_pts, pose, now_s):
        if pose is None or self.keep_s <= 0.0:
            self.reset()
            return 0
        live = np.asarray(live_pts, dtype=np.float64).reshape(-1, 2)
        if self.keys.shape[0]:
            body = _world_to_body(self.xy, pose)
            rv = np.hypot(body[:, 0], body[:, 1])
            keep = ((now_s - self.t) <= self.keep_s) & (self.t <= now_s + 0.5) & \
                   (rv <= self.radius_m)
            if live.shape[0] and keep.any():
                # Seen through: the live scan has points in the voxel's bearing bin, all of
                # them farther than the voxel (+ margin) -> that cell is free now.
                nb = self.clear_bins
                rmin = np.full(nb, np.inf)
                np.minimum.at(rmin, _bin_index(live, nb), np.hypot(live[:, 0], live[:, 1]))
                through = rmin[_bin_index(body, nb)] > rv + self.clear_margin_m
                through &= np.isfinite(rmin[_bin_index(body, nb)])
                self.n_cleared = int((keep & through).sum())
                keep &= ~through
            self.keys, self.xy, self.t = self.keys[keep], self.xy[keep], self.t[keep]
        if live.shape[0]:
            lr = np.hypot(live[:, 0], live[:, 1])
            w = _body_to_world(live[lr <= self.radius_m], pose)
            if w.shape[0]:
                k = self._keys(w)
                keys = np.concatenate([self.keys, k])
                xy = np.concatenate([self.xy, w], axis=0)
                t = np.concatenate([self.t, np.full(k.shape[0], float(now_s))])
                # one entry per cell, the newest (stable sort: later = live points win ties)
                order = np.lexsort((-t, keys))
                ks = keys[order]
                first = np.ones(ks.shape[0], dtype=bool)
                first[1:] = ks[1:] != ks[:-1]
                sel = order[first]
                self.keys, self.xy, self.t = keys[sel], xy[sel], t[sel]
        if self.keys.shape[0] > self.max_voxels:
            sel = np.argsort(-self.t, kind='stable')[:self.max_voxels]
            self.keys, self.xy, self.t = self.keys[sel], self.xy[sel], self.t[sel]
        return self.size()

    def points_body(self, pose, live_pts, now_s=None):
        """Remembered points (body frame at pose) for the rear-cone bins the live scan cannot
        see. (M,2); empty without memory or pose."""
        if pose is None or self.keys.shape[0] == 0:
            return np.zeros((0, 2))
        xy, t = self.xy, self.t
        if now_s is not None:
            ok = (now_s - t) <= self.keep_s
            xy = xy[ok]
        if xy.shape[0] == 0:
            return np.zeros((0, 2))
        b = _world_to_body(xy, pose)
        r = np.hypot(b[:, 0], b[:, 1])
        keep = (b[:, 0] <= r * math.cos(self.cone_rad)) & (r <= self.radius_m)
        keep &= ~((np.abs(b[:, 0]) < self.body_half_m) & (np.abs(b[:, 1]) < self.body_half_m))
        b = b[keep]
        if b.shape[0] == 0:
            return b
        live = np.asarray(live_pts, dtype=np.float64).reshape(-1, 2)
        if live.shape[0]:
            cnt = np.bincount(_bin_index(live, self.use_bins), minlength=self.use_bins)
            b = b[cnt[_bin_index(b, self.use_bins)] < self.live_min_pts]
        return b


def rear_cap_sectors(vel_xy, live_pts, mem_pts, r_hard, r_slow, gain, v_cap, cos_back,
                     n_sectors=12, live_min_pts=3):
    """2026-11-18 rear. Backward-motion limit as a virtual cap sector.

    vel_xy: commanded body-frame velocity. If its direction is more than acos(cos_back) off the
    heading (+x), faster than v_cap, and the n_sectors sector it points into has fewer than
    live_min_pts live in-band points (blind) and the memory does not show that sector's nearest
    point beyond r_slow, returns [(d_v, -u)] with d_v = r_hard + v_cap / gain, so that
    cap_velocity_sectors / cap_displacement_sectors limit the speed component along u to v_cap.
    Otherwise []. It is a speed cap only: never fed to the clamp, push or brake; motion with no
    component along u (e.g. away from a visible wall) is untouched."""
    if v_cap <= 0.0 or gain <= 0.0:
        return []
    vx, vy = float(vel_xy[0]), float(vel_xy[1])
    sp = math.hypot(vx, vy)
    if sp <= v_cap or sp < 1e-6:
        return []
    ux, uy = vx / sp, vy / sp
    if ux > cos_back:
        return []
    u = np.array([[ux, uy]])
    sct = int(_sector_index(u, n_sectors)[0])
    live = np.asarray(live_pts, dtype=np.float64).reshape(-1, 2)
    if live.shape[0] and int((_sector_index(live, n_sectors) == sct).sum()) >= live_min_pts:
        return []
    mem = np.asarray(mem_pts, dtype=np.float64).reshape(-1, 2)
    if mem.shape[0]:
        m = mem[_sector_index(mem, n_sectors) == sct]
        if m.shape[0] and float(np.hypot(m[:, 0], m[:, 1]).min()) >= r_slow:
            return []
    return [(r_hard + v_cap / gain, (-ux, -uy))]


# ---------------------------------------------------------------------------------------------
# 2026-11-20 WS-2 (PLANNING_DOCS/autonomy_fix_plan_2026-11-20.md): change the guard mechanism, not
# its margins (hard_m / slow_m untouched). Every function below is used only when the guard's
# clearance_ws2_enable flag (and the item's own key) is on; the old functions are unchanged.
# ---------------------------------------------------------------------------------------------

def wall_normal_sectors(pts, r_slow, n_sectors=12, spread_m=0.05, fit_r=0.25, max_rms=0.03,
                        min_extent=0.05, support_m=0.08, dup_cos=0.985, dup_m=0.03,
                        with_fitted=False):
    """Drop-in replacement for sector_obstacles with wall normals instead of radial directions.

    A flat wall fills several 30 deg sectors. In the oblique ones the nearest point is at the
    sector edge, so sector_obstacles gives (distance to that point, radial direction): the
    velocity cap and the brake then limit motion ALONG the wall and push sideways. Here, per
    sector, the points within fit_r of that sector's nearest point are fitted with a line
    (principal axes). If the fit is a clean line (rms across <= max_rms, extent >= min_extent)
    and the foot of the perpendicular from the vehicle onto it has a scan point within support_m
    (the wall really reaches the spot closest to the vehicle), the entry becomes
    (perpendicular distance, wall normal). Otherwise (wall end, door jamb, pillar, corner, sparse
    points) the sector_obstacles entry is kept, so an edge is still limited along its radial
    direction. The perpendicular distance is never above the sector's own distance. Entries of
    the same wall (normals within acos(dup_cos), distances within dup_m) are kept once, nearest
    first, so the brake does not count one wall several times (only fitted entries are merged).
    With scan noise the distance is min(perpendicular distance, the sector's nearest point).
    Returns [(d, n_away)]; with_fitted=True: [(d, n_away, fitted)] (fitted = line-fit wall entry,
    False = radial entry kept from sector_obstacles), for the 2026-11-20 fit margin."""
    base = sector_obstacles(pts, r_slow, n_sectors, spread_m)
    if not base or fit_r <= 0.0:
        return [(d, n, False) for d, n in base] if with_fitted else base
    d_all = np.hypot(pts[:, 0], pts[:, 1])
    m = d_all < r_slow
    p_in, d_in = pts[m], d_all[m]
    k = _sector_index(p_in, n_sectors)
    near_r = pts[d_all < r_slow + fit_r]
    out = []
    for sct in np.unique(k):
        sel = k == sct
        j = int(np.argmin(d_in[sel]))
        p0 = p_in[sel][j]
        d0, n0 = nearest_obstacle(p_in[sel], spread_m)
        entry = (d0, n0)
        q = near_r[((near_r - p0) ** 2).sum(axis=1) <= fit_r * fit_r]
        if q.shape[0] >= 5:
            mu = q.mean(axis=0)
            cov = np.cov((q - mu).T)
            w, v = np.linalg.eigh(cov)              # ascending
            if (math.sqrt(max(w[0], 0.0)) <= max_rms
                    and math.sqrt(max(w[1], 0.0)) >= min_extent):
                nf = v[:, 0]
                if float(nf @ (-mu)) < 0.0:
                    nf = -nf
                d_line = -float(mu @ nf)
                if 0.0 < d_line <= d0 + 2.0 * max_rms:
                    foot = -d_line * nf
                    if float(((pts - foot) ** 2).sum(axis=1).min()) <= support_m * support_m:
                        # never farther than the sector's own nearest point (scan noise)
                        entry = (min(d_line, d0), (float(nf[0]), float(nf[1])), True)
        out.append(entry if len(entry) == 3 else (entry[0], entry[1], False))
    out.sort(key=lambda e: e[0])
    kept = []
    for d, n, fitted in out:
        if fitted and any(fk and n[0] * nk[0] + n[1] * nk[1] >= dup_cos and abs(d - dk) <= dup_m
                          for dk, nk, fk in kept):
            continue                    # the same wall, already kept (nearer)
        kept.append((d, n, fitted))
    return kept if with_fitted else [(d, n) for d, n, _ in kept]


def cap_speed(d, r_hard, r_slow, gain, knee_m=0.05, blend_m=0.20):
    """C1 toward-wall speed limit as a function of the wall distance d.

    s = d - r_hard, S = r_slow - r_hard:
      s <= 0                 0
      0 < s < knee_m         gain * s^2 / (2 knee_m)            (no corner at hard_m)
      knee_m <= s            gain * (s - knee_m / 2)            (old slope; <= the old gain * s)
      s > S - blend_m        + gain * (s - s_b)^2 / (S - s)     (s_b = S - blend_m; rises to
                                                                 infinity at slow_m)
      s >= S                 inf (no limit)
    Value and slope are continuous everywhere below slow_m, and the limit grows without bound as
    d -> slow_m, so a command of any finite speed is released (soft_limit below) before slow_m:
    no step and no corner when a wall enters or leaves the slow zone. Below r_slow - blend_m the
    limit is never above the old gain * (d - r_hard). knee_m <= 0 / blend_m <= 0 turn the knee /
    the outer rise off (blend_m <= 0 gives the old on/off at slow_m)."""
    s = d - r_hard
    big_s = r_slow - r_hard
    if s >= big_s:
        return float('inf')
    if s <= 0.0:
        return 0.0
    if knee_m > 0.0 and s < knee_m:
        cap = gain * s * s / (2.0 * knee_m)
    else:
        cap = gain * (s - (knee_m / 2.0 if knee_m > 0.0 else 0.0))
    if blend_m > 0.0:
        s_b = big_s - blend_m
        if s > s_b:
            cap += gain * (s - s_b) ** 2 / max(big_s - s, 1e-9)
    return max(0.0, cap)


def soft_limit(v, cap, w=0.05):
    """C1 soft minimum of v and cap: v for v <= cap - w, cap for v >= cap + w, and the quadratic
    v - (v - cap + w)^2 / (4 w) in between. Never above cap, never above v, monotone in v. w <= 0
    or cap infinite: plain min(v, cap)."""
    if not math.isfinite(cap):
        return v
    if w <= 0.0:
        return min(v, cap)
    if v <= cap - w:
        return v
    if v >= cap + w:
        return cap
    e = v - cap + w
    return v - e * e / (4.0 * w)


def cap_velocity_smooth(vel_xy, d, n_away, r_hard, r_slow, gain, knee_m=0.05, blend_m=0.20,
                        soft_mps=0.05):
    """WS-2 velocity cap for one wall: only the component toward the wall (along -n_away) is
    limited, to soft_limit(toward, cap_speed(d)); the along-wall and away components pass
    unchanged. Continuous (C1) in d and in the commanded speed. Returns (vx, vy)."""
    vx, vy = float(vel_xy[0]), float(vel_xy[1])
    if n_away is None:
        return vx, vy
    toward = -(vx * n_away[0] + vy * n_away[1])
    if toward <= 0.0:
        return vx, vy
    cap = cap_speed(d, r_hard, r_slow, gain, knee_m, blend_m)
    out = soft_limit(toward, cap, soft_mps)
    if out >= toward:
        return vx, vy
    ex = toward - out
    return vx + ex * n_away[0], vy + ex * n_away[1]


def cap_velocity_sectors_smooth(vel_xy, sectors, r_hard, r_slow, gain, knee_m=0.05,
                                blend_m=0.20, soft_mps=0.05):
    """cap_velocity_smooth for every sector obstacle (each limits only its own toward part)."""
    v = (float(vel_xy[0]), float(vel_xy[1]))
    for d, n in sectors:
        v = cap_velocity_smooth(v, d, n, r_hard, r_slow, gain, knee_m, blend_m, soft_mps)
    return v


def limit_normal(cmd_xy, walls, r_hard, passes=3):
    """WS-2 normal-only position limit (CLAMP): for every wall (d, n_away) the displacement
    toward it is limited to d - r_hard (>= 0) by removing only the excess along -n_away; the
    along-wall part of the command is kept. Repeated `passes` times for corners. Returns (x, y)."""
    x, y = float(cmd_xy[0]), float(cmd_xy[1])
    for _ in range(max(1, passes)):
        moved = False
        for d, n in walls:
            if n is None:
                continue
            allow = max(0.0, d - r_hard)
            t = -(x * n[0] + y * n[1])
            if t > allow + 1e-9:
                x += (t - allow) * n[0]
                y += (t - allow) * n[1]
                moved = True
        if not moved:
            break
    return x, y


def squeeze_limit(acc_xy, walls, r_squeeze, r_hard=0.40, vel_xy=None, v_err=0.15, t_h=0.25,
                  passes=3):
    """2026-12-04 squeeze fix (run 20261204_070157): the brake away from one wall must not drive
    the vehicle into another. In that run the brake from a wall-stub corner 0.30 m away (measured
    EKF closing speed 0.2 m/s, truth ~0) pushed up to 1.17 m/s^2 for 0.5 s into the opposite wall
    of a 0.83 m gap, 0.38 m away.

    For every wall B (d, n_away) closer than r_squeeze, the acceleration toward B is capped at
        c_B = max(k_B * |a|, max(0, u_B - v_err) / t_h),   k_B = clip((d - r_hard) / (r_squeeze - r_hard), 0, 1)
    |a| the brake magnitude before the limit, u_B = measured speed AWAY from B (vel_xy . n_away):
    - k_B: the closer B is to its own hard line, the less of the brake may point at it (0 at hard_m);
    - u_B: braking toward B is still allowed to cancel a measured motion away from B, minus the
      velocity error budget v_err, within t_h, so a genuine fast approach to the other wall keeps
      (most of) its brake while a false closing speed below v_err cannot push into B.
    Only the excess toward B is removed (along -n_away); parts along or away from B are kept, and
    the projection is repeated `passes` times for corners. r_squeeze <= r_hard: unchanged.
    Returns (ax, ay, removed) with removed = |a_in - a_out|."""
    x0, y0 = float(acc_xy[0]), float(acc_xy[1])
    if r_squeeze <= r_hard:
        return x0, y0, 0.0
    mag = math.hypot(x0, y0)
    if mag <= 0.0:
        return x0, y0, 0.0
    caps = []
    for d, n in walls:
        if n is None or not d < r_squeeze:
            continue
        k = min(1.0, max(0.0, (d - r_hard) / (r_squeeze - r_hard)))
        u = 0.0 if vel_xy is None else max(0.0, float(vel_xy[0]) * n[0] + float(vel_xy[1]) * n[1])
        c_v = max(0.0, u - v_err) / t_h if t_h > 0.0 else 0.0
        caps.append((n, max(k * mag, c_v)))
    x, y = x0, y0
    for _ in range(max(1, passes)):
        moved = False
        for n, cap in caps:
            t = -(x * n[0] + y * n[1])          # acceleration toward this wall
            if t > cap + 1e-12:
                x += (t - cap) * n[0]
                y += (t - cap) * n[1]
                moved = True
        if not moved:
            break
    return x, y, math.hypot(x - x0, y - y0)


def push_normal(cmd_xy, walls, r_push, r_hard, passes=3):
    """WS-2 normal-only PUSH: every wall (d, n_away) closer than r_push gets an outward
    displacement of at least r_push - d along n_away; every other wall keeps the CLAMP rule
    (toward displacement <= d - r_hard). Only normal components are changed, the along-wall part
    of the planner's command is kept. Returns (x, y)."""
    x, y = float(cmd_xy[0]), float(cmd_xy[1])
    for _ in range(max(1, passes)):
        moved = False
        for d, n in walls:
            if n is None:
                continue
            out = x * n[0] + y * n[1]
            if d < r_push:
                need = r_push - d
                if out < need - 1e-9:
                    x += (need - out) * n[0]
                    y += (need - out) * n[1]
                    moved = True
            else:
                allow = max(0.0, d - r_hard)
                if -out > allow + 1e-9:
                    x += (-out - allow) * n[0]
                    y += (-out - allow) * n[1]
                    moved = True
        if not moved:
            break
    return x, y


def unseen_dirs(pts, n_sectors=12, min_pts=3):
    """WS-2 (Opus MAJOR-5). Unit centre directions (body frame) of the n_sectors bins with fewer
    than min_pts points in pts (the cropped in-band scan plus its memories): no recent LiDAR
    return there (rear blind spot, or nothing within the crop range). Returns a list of (x, y)."""
    pts = np.asarray(pts, dtype=np.float64).reshape(-1, 2)
    cnt = (np.bincount(_sector_index(pts, n_sectors), minlength=n_sectors)
           if pts.shape[0] else np.zeros(n_sectors, dtype=int))
    out = []
    for k in range(n_sectors):
        if cnt[k] < min_pts:
            a = -math.pi + (k + 0.5) * 2.0 * math.pi / n_sectors
            out.append((math.cos(a), math.sin(a)))
    return out


def restrict_deviation(dev_xy, wall_normals, unseen, passes=3):
    """WS-2 (Opus MAJOR-5). dev_xy: how far smoothing moved the setpoint away from the position
    the clearance rules produced. Removes every component of it toward a wall (n_away in
    wall_normals: dev . n_away must be >= 0) and toward an unseen bin (u in unseen:
    dev . u must be <= 0), by projection; if a few passes do not satisfy every constraint (tight
    combinations), the deviation is dropped altogether. Returns (x, y)."""
    x, y = float(dev_xy[0]), float(dev_xy[1])
    cons = [(-n[0], -n[1]) for n in wall_normals if n is not None] + list(unseen)
    if not cons or (abs(x) < 1e-12 and abs(y) < 1e-12):
        return x, y
    for _ in range(max(1, passes)):
        moved = False
        for ux, uy in cons:
            t = x * ux + y * uy
            if t > 1e-12:
                x -= t * ux
                y -= t * uy
                moved = True
        if not moved:
            return x, y
    if any(x * ux + y * uy > 1e-9 for ux, uy in cons):
        return 0.0, 0.0
    return x, y


def blend_protective(o_prev, o_tgt, k, normals, rate_max=0.0):
    """WS-2 position-offset blend. o = o_prev + (o_tgt - o_prev) * k (first-order low-pass), with
    the step limited to rate_max (> 0, metres per call), then every wall normal n_away in normals
    on which the target is further out than the blend gets the target's component back at once
    (protective changes are never delayed; only releases toward a wall and along-wall changes are
    smoothed). Returns (x, y)."""
    dx = (o_tgt[0] - o_prev[0]) * k
    dy = (o_tgt[1] - o_prev[1]) * k
    dn = math.hypot(dx, dy)
    if rate_max > 0.0 and dn > rate_max:
        dx, dy = dx * rate_max / dn, dy * rate_max / dn
    x, y = o_prev[0] + dx, o_prev[1] + dy
    for n in normals:
        if n is None:
            continue
        gap = (o_tgt[0] - x) * n[0] + (o_tgt[1] - y) * n[1]
        if gap > 0.0:
            x += gap * n[0]
            y += gap * n[1]
    return x, y
