"""Motion setpoints, ported line for line from mission_manager.py (the EDM).

ROS-free: every function returns a plain dict (camera_init position, velocity, yaw,
trajectory_id) that the node turns into a quadrotor_msgs/PositionCommand on /planning/pos_cmd,
which flight_envelope_guard validates before MAVROS. Ported functions are named after their EDM
originals; the comments there explain the design (absolute door-centreline command, lead limits,
corridor clamp) and are not repeated here.
"""
import math


class Motion(object):
    def __init__(self, p, entry):
        """p: MissionParams. entry: dict of the EDM's entry tuning (align_tolerance, ...)."""
        self.p = p
        self.e = entry
        self.setpoint_xy = None
        self.entry_yaw = None
        self.approach_fwd = None
        self.approach_advancing = False
        self.door_x = p.entry_line_camera_x          # EDM door_camera_x
        self.door_y = p.door_camera_y                # EDM door_camera_y

    # EDM pose_cb: an estimator reset re-seeds the setpoint at the vehicle.
    def on_jump(self, px, py):
        self.setpoint_xy = [px, py]

    def _cmd(self, x, y, yaw, traj, vx=0.0, vy=0.0):
        return {'x': x, 'y': y, 'z': self.p.cruise_z_camera_init, 'vx': vx, 'vy': vy,
                'yaw': yaw, 'traj': traj}

    def approach_errors(self, pose, yaw_now):
        """EDM _approach_errors: body-frame (forward, lateral) error to the door centre."""
        if self.door_x is None or self.door_y is None:
            return None, None
        ex = self.door_x - pose[0]
        ey = self.door_y - pose[1]
        yaw = self.entry_yaw if self.entry_yaw is not None else yaw_now
        c, sn = math.cos(yaw), math.sin(yaw)
        return ex * c + ey * sn, -ex * sn + ey * c

    def position_cmd(self, pose, yaw_now, v_fwd, v_lat, dt):
        """EDM create_position_cmd."""
        px, py = pose[0], pose[1]
        if self.setpoint_xy is None:
            self.setpoint_xy = [px, py]
        cos_y, sin_y = math.cos(yaw_now), math.sin(yaw_now)
        vx = v_fwd * cos_y - v_lat * sin_y
        vy = v_fwd * sin_y + v_lat * cos_y
        self.setpoint_xy[0] += vx * dt
        self.setpoint_xy[1] += vy * dt
        lead_limit = 1.0
        ex, ey = self.setpoint_xy[0] - px, self.setpoint_xy[1] - py
        lead = math.hypot(ex, ey)
        if lead > lead_limit:
            scale = lead_limit / lead
            self.setpoint_xy[0] = px + ex * scale
            self.setpoint_xy[1] = py + ey * scale
        if self.door_y is not None and self.entry_yaw is not None:
            c, sn = math.cos(self.entry_yaw), math.sin(self.entry_yaw)
            rx = self.setpoint_xy[0] - (self.door_x if self.door_x is not None
                                        else self.setpoint_xy[0])
            ry = self.setpoint_xy[1] - self.door_y
            lat = -rx * sn + ry * c
            hw = self.e['corridor_half_width']
            if abs(lat) > hw:
                corr = (abs(lat) - hw) * (1.0 if lat > 0 else -1.0)
                self.setpoint_xy[0] += corr * sn
                self.setpoint_xy[1] -= corr * c
        yaw = yaw_now if self.entry_yaw is None else self.entry_yaw
        return self._cmd(self.setpoint_xy[0], self.setpoint_xy[1], yaw, 1, vx, vy)

    def approach_cmd(self, pose, yaw_now, advance, dt):
        """EDM create_approach_cmd: door centreline commanded absolutely, forward advanced."""
        px, py = pose[0], pose[1]
        yaw = self.entry_yaw if self.entry_yaw is not None else yaw_now
        c, sn = math.cos(yaw), math.sin(yaw)
        dx, dy = px - self.door_x, py - self.door_y
        fwd_now = dx * c + dy * sn
        if advance:
            base = fwd_now if self.approach_fwd is None else max(self.approach_fwd, fwd_now)
            self.approach_fwd = min(base + self.e['search_forward_speed'] * dt,
                                    fwd_now + self.e['approach_lead'])
            self.approach_fwd = min(self.approach_fwd,
                                    self.p.entry_confirm_depth + self.e['approach_stop_margin'])
        else:
            self.approach_fwd = fwd_now
        sx = self.door_x + self.approach_fwd * c
        sy = self.door_y + self.approach_fwd * sn
        self.setpoint_xy = [sx, sy]
        return self._cmd(sx, sy, yaw, 1)

    def entry_step(self, pose, yaw_now, detected_gap, dt):
        """EDM ENTRY_SEARCH command block: lateral error (configured door, refined by the LiDAR
        gap within detector_refine_limit), align-before-advance hysteresis, approach command.
        Returns (cmd, lat_err, note)."""
        note = None
        fwd_err, lat_err = self.approach_errors(pose, yaw_now)
        if detected_gap is not None:
            gx, gy = detected_gap
            dx, dy = gx - pose[0], gy - pose[1]
            yaw = self.entry_yaw if self.entry_yaw is not None else yaw_now
            c, sn = math.cos(yaw), math.sin(yaw)
            perceived_lat = -dx * sn + dy * c
            if lat_err is None:
                lat_err = perceived_lat
            else:
                corr = perceived_lat - lat_err
                lim = self.e['detector_refine_limit']
                if abs(corr) > lim:
                    note = ('gap detection %.2f m disagrees with the configured door centre by '
                            '%.2f m; refinement clamped to %.2f m' % (perceived_lat, corr, lim))
                    corr = math.copysign(lim, corr)
                lat_err = lat_err + corr
        if lat_err is None:
            return self.position_cmd(pose, yaw_now, 0.0, 0.0, dt), None, 'no door reference; holding'
        thresh = self.e['align_release'] if self.approach_advancing else self.e['align_tolerance']
        advance = abs(lat_err) <= thresh
        self.approach_advancing = advance
        return self.approach_cmd(pose, yaw_now, advance, dt), lat_err, note

    def hold_at(self, point, yaw, traj=5):
        """Fixed-point hold (FUEL recovery): the same absolute x, y, z every tick, zero velocity
        feed-forward, only the yaw may change. Deliberately not position_cmd(0, 0): that keeps
        the old integrated setpoint and lead-limits it towards wherever it was left (entry), so
        the vehicle would creep away from where FUEL left it."""
        self.setpoint_xy = [point[0], point[1]]
        return {'x': point[0], 'y': point[1], 'z': point[2], 'vx': 0.0, 'vy': 0.0, 'yaw': yaw,
                'traj': traj}

    def toward(self, pose, yaw_now, target, lead_limit, traj, keep_yaw=False):
        """EDM run_return (lead 1.0, traj 3) / run_descend (lead 0.6, traj 4) setpoint.
        keep_yaw (2026-11-28): command yaw_now as given instead of the entry yaw (un-stick
        back-off, camera sweep: no turn while translating in a narrow corridor)."""
        ex, ey = target[0] - pose[0], target[1] - pose[1]
        d = math.hypot(ex, ey)
        if d > lead_limit:
            ex, ey = ex * lead_limit / d, ey * lead_limit / d
        self.setpoint_xy = [pose[0] + ex, pose[1] + ey]
        yaw = self.entry_yaw if self.entry_yaw is not None and not keep_yaw else yaw_now
        return self._cmd(self.setpoint_xy[0], self.setpoint_xy[1], yaw, traj), d

    def along(self, point, vel, yaw_now, traj=3, keep_yaw=False):
        """2026-11-27 RETURN speed fix: a reference point on the route with velocity feed-forward
        (follow.RouteFollower), same yaw rule (and keep_yaw) and trajectory id as toward()."""
        self.setpoint_xy = [point[0], point[1]]
        yaw = self.entry_yaw if self.entry_yaw is not None and not keep_yaw else yaw_now
        return self._cmd(point[0], point[1], yaw, traj, vel[0], vel[1])
