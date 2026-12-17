#!/usr/bin/env python3
import rospy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
import threading

from mavros_msgs.msg import State
from mavros_msgs.srv import ParamSet
from mavros_msgs.msg import ParamValue
from std_msgs.msg import Bool, Int32
from sensor_msgs.msg import Range
from tf.transformations import euler_from_quaternion, quaternion_from_euler
import math
from collections import deque


class CutHeight(object):
    """Height PX4 lands on after the vision cut: the TFmini range, not FAST-LIO's z.

    Trial run 20261023_085615: FAST-LIO's TFmini pin (laserMapping.cpp rangeCb) held its z as the
    vehicle sank (a short range reads as "obstacle under the vehicle"), then stepped 0.7 m when the
    floor reappeared, just after the cut. PX4's height went 1.3 m below truth; the vehicle climbed
    to 6.2 m, then fell. FAST-LIO is the estimate already judged wrong when the cut is made, so
    after it the relay sends the tilt-corrected range, offset into the vision frame by the median
    (z_vision - range height) of the window_s before the cut (a median, so a few seconds of a bad
    pin just before the cut do not move it). FAST-LIO's z is ignored from the cut on (it stepped
    0.7 m 0.2 s after it there): the output starts at the last z sent before the cut.
    The range is the median over med_s (single-sample glitches: 0.15 m read at 6 m in that run) and
    the output moves at most rate m/s (an obstacle under the vehicle is a 0.4-0.6 m step; descent
    is 0.4 m/s). Offline on the 7 logged cut landings (max error vs truth): 0.06-0.67 m, old
    FAST-LIO z 0.14-0.90 m, raw range 0.13-1.13 m; largest step 0.28 m."""

    def __init__(self, window_s=15.0, stale_s=0.3, med_s=0.3, rate=1.0,
                 rmin=0.10, rmax=12.0, min_samples=20):
        self.window_s, self.stale_s = window_s, stale_s
        self.med_s, self.rate = med_s, rate
        self.rmin, self.rmax, self.min_samples = rmin, rmax, min_samples
        self.hist = deque()           # (t, z_vision - range height), before the cut
        self.ranges = deque()         # (t, range), valid readings within med_s
        self.offset = self.cut_t = self.last = self.last_t = self.pre_z = None

    def on_range(self, t, r):
        if r is not None and math.isfinite(r) and self.rmin <= r <= self.rmax:
            self.ranges.append((t, r))
        while self.ranges and t - self.ranges[0][0] > self.med_s:
            self.ranges.popleft()

    def range_height(self, t, roll, pitch):
        if not self.ranges or t - self.ranges[-1][0] > self.stale_s:
            return None
        v = sorted(r for _, r in self.ranges)
        return v[len(v) // 2] * math.cos(roll) * math.cos(pitch)

    def update(self, t, z_vision, roll, pitch, cut):
        """z to send to PX4 (vision frame, up)."""
        h = self.range_height(t, roll, pitch)
        if not cut:
            self.pre_z, self.last_t = z_vision, t
            if h is not None:
                self.hist.append((t, z_vision - h))
            while self.hist and t - self.hist[0][0] > self.window_s:
                self.hist.popleft()
            return z_vision
        if self.cut_t is None:
            self.cut_t = t
            if len(self.hist) >= self.min_samples:
                d = sorted(v for _, v in self.hist)
                self.offset = d[len(d) // 2]
                self.last = self.pre_z if self.pre_z is not None else z_vision
                self.last_t = self.last_t if self.last_t is not None else t
        if self.offset is None:           # no calibration (cut right after takeoff): as before
            return z_vision
        if h is None:                     # range invalid or stale: hold
            self.last_t = t
            return self.last
        step = self.rate * max(0.0, t - self.last_t)
        self.last = min(max(h + self.offset, self.last - step), self.last + step)
        self.last_t = t
        return self.last


class VisionGate(object):
    """Accept/reject FAST-LIO samples before they reach PX4.

    Reference = the last ACCEPTED sample. A rejected sample never becomes the reference (it used to,
    so a jump was only delayed one sample). To survive a genuine FAST-LIO re-localisation, a run of
    rejected samples that agree with EACH OTHER (step <= reloc_xy/reloc_z, speed <= speed_reject)
    for reloc_n samples spanning >= reloc_s seconds is accepted as the new reference.
    fault: rejects have persisted for more than fault_s seconds (cleared by the next accepted sample)."""

    def __init__(self, xy_jump=2.5, speed=6.0, z_step=1.0, x_min=-3.5, x_max=18.5, y_min=-10.0,
                 y_max=10.0, reloc_n=5, reloc_s=0.3, reloc_xy=0.3, reloc_z=0.3, fault_s=1.0):
        self.xy_jump, self.speed, self.z_step = xy_jump, speed, z_step
        self.x_min, self.x_max, self.y_min, self.y_max = x_min, x_max, y_min, y_max
        self.reloc_n, self.reloc_s, self.reloc_xy, self.reloc_z = reloc_n, reloc_s, reloc_xy, reloc_z
        self.fault_s = fault_s
        self.ref = None               # (x, y, z, t) last accepted
        self.cand = None              # (x, y, z, t) last rejected sample of the current run
        self.cand_n = 0
        self.cand_t0 = None
        self.reject_since = None
        self.fault = False
        self.relocalised = False      # last check() accepted via the consistency rule

    def _reject(self, t):
        if self.reject_since is None:
            self.reject_since = t
        if t - self.reject_since > self.fault_s:
            self.fault = True

    def _accept(self, x, y, z, t):
        self.ref = (x, y, z, t)
        self.cand, self.cand_n, self.cand_t0 = None, 0, None
        self.reject_since, self.fault = None, False

    def check(self, t, raw_x, raw_y, x, y, z):
        """(ok, reason). reason is '' when ok (or 'relocalised')."""
        self.relocalised = False
        if not (self.x_min <= raw_x <= self.x_max and self.y_min <= raw_y <= self.y_max):
            self._reject(t)
            return False, "raw (%.1f, %.1f) outside arena sanity envelope" % (raw_x, raw_y)
        if self.ref is None:
            self._accept(x, y, z, t)
            return True, ''
        rx, ry, rz, rt = self.ref
        dt = max(1e-3, t - rt)
        jump = math.hypot(x - rx, y - ry)
        reason = ''
        if jump > self.xy_jump:
            reason = "planar jump %.2fm exceeds %.2fm" % (jump, self.xy_jump)
        elif jump / dt > self.speed:
            reason = "speed %.2fm/s exceeds %.2fm/s" % (jump / dt, self.speed)
        elif abs(z - rz) > self.z_step:
            reason = "z step %.2fm exceeds %.2fm" % (abs(z - rz), self.z_step)
        if not reason:
            self._accept(x, y, z, t)
            return True, ''
        # Rejected: the reference stays. Track whether the rejected samples agree with each other.
        if self.cand is not None:
            cx, cy, cz, ct = self.cand
            cdt = max(1e-3, t - ct)
            step = math.hypot(x - cx, y - cy)
            consistent = (step <= self.reloc_xy and abs(z - cz) <= self.reloc_z
                          and step / cdt <= self.speed)
        else:
            consistent = False
        if consistent:
            self.cand_n += 1
        else:
            self.cand_n, self.cand_t0 = 1, t
        self.cand = (x, y, z, t)
        if self.cand_n >= self.reloc_n and t - self.cand_t0 >= self.reloc_s:
            self._accept(x, y, z, t)
            self.relocalised = True
            return True, 'relocalised'
        self._reject(t)
        return False, reason


cut_height = CutHeight()

is_armed = False
origin_initialized = False
origin_x = 0.0
origin_y = 0.0
origin_z = 0.0
vision_gate = VisionGate()
rejected_count = 0
healthy_streak = 0
# Set by the mission when FAST-LIO has diverged from the optical flow. From then on PX4 must stop
# steering by FAST-LIO's x/y, but keep its height: FAST-LIO's published z is the TFmini reading,
# obstacle-gated in laserMapping.cpp rangeCb (an object under the beam is offset out for up to 2 s). So on the cut
# EKF2_EV_CTRL goes 11 -> 10 (VPOS|YAW): x/y then come from the optical flow (EKF2_OF_CTRL 1)
# while the height reference never changes. Cutting the whole pose (check B, 20261018_150011)
# dropped EKF2 onto baro height. Latched for the rest of the flight.
vision_cut = False
EV_CTRL_CUT = 10                  # EKF2_EV_CTRL bits: HPOS=1 VPOS=2 VEL=4 YAW=8
EV_CTRL_FULL = 11                 # HPOS|VPOS|YAW: what every flight must take off with
fcu_connected = False
pub_ev_ctrl = None                # /localization/ev_ctrl, latched: last value PX4 confirmed


def _set_ev_ctrl():
    """Retry EKF2_EV_CTRL -> VPOS|YAW until PX4 confirms it (runs off the callback thread)."""
    for attempt in range(10):
        try:
            rospy.wait_for_service('/mavros/param/set', timeout=2.0)
            r = rospy.ServiceProxy('/mavros/param/set', ParamSet)(
                param_id='EKF2_EV_CTRL', value=ParamValue(integer=EV_CTRL_CUT, real=0.0))
            if r.success and int(r.value.integer) == EV_CTRL_CUT:
                rospy.logwarn("[relay] EKF2_EV_CTRL=%d: PX4 now takes height + yaw from FAST-LIO "
                              "(TFmini-gated) and x/y from the optical flow", EV_CTRL_CUT)
                if pub_ev_ctrl is not None:
                    pub_ev_ctrl.publish(Int32(data=EV_CTRL_CUT))
                return
            rospy.logerr("[relay] EKF2_EV_CTRL set not confirmed (%s); retrying", r)
        except Exception as e:
            rospy.logerr("[relay] EKF2_EV_CTRL set failed (%s); retrying", e)
        rospy.sleep(0.5)
    rospy.logerr("[relay] EKF2_EV_CTRL could not be changed: PX4 still fuses FAST-LIO x/y")


# The mission's height band tripped (/localization/height_fault): the vision height is wrong, so the
# relay sends the TFmini-based CutHeight in its place, as it does after a vision cut. PX4 keeps vision
# as its height reference. Don't switch EKF2_HGT_REF to range in flight: on PX4 1.16.2 the vision and
# baro heights then only adjust their own bias, so when the range consistency check stops range fusion
# nothing constrains height (runs 20261106_184153 and E5_try: true 3.5-5 m, EKF under 1 m). Latched
# for the rest of the flight. Start-up still restores 3 and 0 (_ev_ctrl_guard), for a saved older value.
height_fault = False
HGT_REF_VISION = 3                # EKF2_HGT_REF: vision
RNG_CTRL_OFF = 0                  # EKF2_RNG_CTRL: range fusion off


def height_fault_callback(msg):
    global height_fault
    if msg.data and not height_fault:
        height_fault = True
        rospy.logwarn("[relay] /localization/height_fault: vision height now comes from the TFmini "
                      "range; PX4's height reference stays vision")


def vision_cut_callback(msg):
    global vision_cut
    if msg.data and not vision_cut:
        vision_cut = True
        rospy.logwarn("[relay] /mission/vision_cut: dropping FAST-LIO x/y from PX4; height now from "
                      "the TFmini range (offset %s m), yaw from FAST-LIO" % (
                          'n/a' if len(cut_height.hist) < cut_height.min_samples else
                          '%.2f' % sorted(v for _, v in cut_height.hist)[len(cut_height.hist) // 2]))
        threading.Thread(target=_set_ev_ctrl, daemon=True).start()




def _ev_ctrl_guard():
    """Keep EKF2_EV_CTRL at 11 while the vehicle is on the ground (Jetson guide 6.1 item 3).

    The vision cut writes 10 into PX4 in flight, and a real flight controller SAVES parameters:
    the next flight would take off with FAST-LIO's x/y switched off. SITL reloads its airframe
    every run, so the simulation never showed this. Checked at start and every 10 s while
    disarmed; never touched while armed (the cut owns it then), nor after a cut in this session
    (the relay's own x/y handling stays latched until the stack restarts). The value PX4 reports
    is published latched on /localization/ev_ctrl for the mission commander's pre-flight check.
    """
    from mavros_msgs.srv import ParamGet
    period = 2.0
    while not rospy.is_shutdown():
        rospy.sleep(period)
        if not fcu_connected or is_armed or vision_cut or height_fault:
            continue
        try:
            rospy.wait_for_service('/mavros/param/get', timeout=2.0)
            r = rospy.ServiceProxy('/mavros/param/get', ParamGet)(param_id='EKF2_EV_CTRL')
            if not r.success:
                continue        # MAVROS is still loading the parameter list
            value = int(r.value.integer)
            if value != EV_CTRL_FULL:
                rospy.logwarn("[relay] EKF2_EV_CTRL=%d on the ground (saved by a vision cut?): "
                              "restoring %d", value, EV_CTRL_FULL)
                s = rospy.ServiceProxy('/mavros/param/set', ParamSet)(
                    param_id='EKF2_EV_CTRL', value=ParamValue(integer=EV_CTRL_FULL, real=0.0))
                if s.success:
                    value = int(s.value.integer)
            # Height source: a previous flight may have left PX4 on the rangefinder (height fault).
            for param_id, want in (('EKF2_HGT_REF', HGT_REF_VISION),
                                   ('EKF2_RNG_CTRL', RNG_CTRL_OFF)):
                r = rospy.ServiceProxy('/mavros/param/get', ParamGet)(param_id=param_id)
                if r.success and int(r.value.integer) != want:
                    rospy.logwarn("[relay] %s=%d on the ground (saved by a height fault?): "
                                  "restoring %d", param_id, int(r.value.integer), want)
                    rospy.ServiceProxy('/mavros/param/set', ParamSet)(
                        param_id=param_id, value=ParamValue(integer=want, real=0.0))
            if is_armed or vision_cut or height_fault:
                continue        # armed meanwhile: the in-flight value is the cut logic's to report
            pub_ev_ctrl.publish(Int32(data=value))
            period = 10.0
        except Exception as e:
            rospy.logwarn_throttle(30.0, "[relay] EKF2_EV_CTRL check failed (%s); retrying" % e)


def state_callback(msg):
    global is_armed, fcu_connected
    is_armed = msg.armed
    fcu_connected = msg.connected


def odometry_callback(msg):
    global origin_initialized, origin_x, origin_y, origin_z
    global rejected_count, healthy_streak

    pose_msg = PoseStamped()
    # Update stamp to current ROS time to eliminate latency rejection in PX4 EKF2
    pose_msg.header.stamp = rospy.Time.now()
    pose_msg.header.frame_id = "map"

    pose_msg.pose = msg.pose.pose

    # Anchor external vision to a local origin to avoid large absolute frame offsets.
    if use_relative_origin and not origin_initialized:
        origin_x = msg.pose.pose.position.x
        origin_y = msg.pose.pose.position.y
        origin_z = msg.pose.pose.position.z
        origin_initialized = True
        rospy.loginfo("[relay_odometry] Vision origin initialized at x=%.2f y=%.2f z=%.2f", origin_x, origin_y, origin_z)

    if use_relative_origin and origin_initialized:
        pose_msg.pose.position.x = msg.pose.pose.position.x - origin_x
        pose_msg.pose.position.y = msg.pose.pose.position.y - origin_y
        pose_msg.pose.position.z = msg.pose.pose.position.z - origin_z

    x = pose_msg.pose.position.x
    y = pose_msg.pose.position.y

    # Absolute sanity envelope, checked against the RAW (pre relative-origin) FAST-LIO position
    # (always in the fixed camera_init/arena frame). Bounds come from ~arena_x/y_min/max (see
    # VisionGate). x max was 16.5 for an older box; the current arenas reach 17.0, and run Me_5
    # lost vision for 5 s that way, climbed to a true 2.6 m and crashed. The gate itself is at
    # the jump/speed/z-step check below (it needs the TFmini-corrected z).
    raw_x = msg.pose.pose.position.x
    raw_y = msg.pose.pose.position.y

    # Clamp vision-z fed to EKF to prevent sudden estimator altitude jumps.
    z = pose_msg.pose.position.z
    if z < vision_z_min:
        z = vision_z_min
    elif z > vision_z_max:
        z = vision_z_max

    if vision_gate.ref is not None and abs(z - vision_gate.ref[2]) > vision_z_jump_warn:
        rospy.logwarn_throttle(1.0, "[relay_odometry] Large vision-z jump detected: %.2f -> %.2f", vision_gate.ref[2], z)

    roll, pitch, _ = euler_from_quaternion([msg.pose.pose.orientation.x, msg.pose.pose.orientation.y,
                                            msg.pose.pose.orientation.z, msg.pose.pose.orientation.w])
    z = cut_height.update(rospy.Time.now().to_sec(), z, roll, pitch, vision_cut or height_fault)
    pose_msg.pose.position.z = z

    now = rospy.Time.now().to_sec()
    ok, reason = vision_gate.check(now, raw_x, raw_y, x, y, z)
    if not ok:
        rospy.logwarn_throttle(1.0, "[relay_odometry] Rejecting vision sample: %s", reason)
        rejected_count += 1
        healthy_streak = 0
        pub_rejected.publish(Int32(data=rejected_count))
        pub_health.publish(Bool(data=(rejected_count < rejection_threshold and not vision_gate.fault)))
        if vision_gate.fault:
            rospy.logerr_throttle(2.0, "[relay_odometry] VISION FAULT: samples rejected for >%.1fs "
                                  "(last: %s)", vision_gate.fault_s, reason)
        return
    if vision_gate.relocalised:
        rospy.logwarn("[relay_odometry] FAST-LIO re-localisation accepted: %d consistent samples, "
                      "new reference (%.2f, %.2f, %.2f)", vision_gate.reloc_n, x, y, z)

    healthy_streak += 1
    if healthy_streak >= 5:
        rejected_count = 0
    elif rejected_count > 0:
        rejected_count -= 1

    pub_rejected.publish(Int32(data=rejected_count))
    pub_health.publish(Bool(data=(rejected_count < rejection_threshold and not vision_gate.fault)))

    # Level roll/pitch when on ground to eliminate Preflight Fail: Attitude failure (roll)
    if not is_armed:
        q_raw = [
            msg.pose.pose.orientation.x,
            msg.pose.pose.orientation.y,
            msg.pose.pose.orientation.z,
            msg.pose.pose.orientation.w
        ]
        _, _, yaw = euler_from_quaternion(q_raw)
        q_clean = quaternion_from_euler(0.0, 0.0, yaw)
        pose_msg.pose.orientation.x = q_clean[0]
        pose_msg.pose.orientation.y = q_clean[1]
        pose_msg.pose.orientation.z = q_clean[2]
        pose_msg.pose.orientation.w = q_clean[3]

    # After the cut PX4 fuses only height and yaw, but PX4 1.14 (ev_height_control.cpp) then
    # rotates the WHOLE vision position by the EKF-vs-vision attitude difference before taking its
    # z: with x/y ~13 m from the origin, a 3 deg roll/pitch mismatch is ~0.7 m of false height.
    # Run 20261022_194130: PX4 believed it climbed 0.4 m while it fell 1.2 m to the floor, then
    # flipped (fd_roll, termination). x/y are unused after the cut, so send 0 and the rotation
    # leaves the height alone.
    if vision_cut:
        pose_msg.pose.position.x = 0.0
        pose_msg.pose.position.y = 0.0

    pub.publish(pose_msg)

def arena_envelope(margin=2.5):
    """Sanity envelope for the RAW FAST-LIO position (camera_init = the launch pad, x along the
    spawn heading), derived from mission_config.yaml: the active arena's world bounds and the pad
    itself, rotated into camera_init, plus `margin` on every side. Returns None if unavailable.

    27 Nov 2026: the old fixed y +/-10 m assumed the pad at the middle of the south wall. With the
    maze15 pad in the SW corner the east of the maze is up to 14.4 m from the pad, every sample there
    was rejected, PX4 lost vision and the BT failsafe-landed mid-maze (run 20261127_180041)."""
    try:
        import os
        import yaml
        path = os.environ.get('NIDAR_MISSION_CONFIG')
        if not path:
            import rospkg
            path = os.path.join(rospkg.RosPack().get_path('nidar_config'), 'config', 'mission_config.yaml')
        cfg = yaml.safe_load(open(path))['nidar']
        b = cfg['arenas'][cfg['arena']['active']]['bounds']
        pad = cfg['launch_pad']
        px, py = float(pad['center']['x']), float(pad['center']['y'])
        yaw = float(pad.get('spawn_yaw', math.pi / 2.0))
        c, s_ = math.cos(yaw), math.sin(yaw)
        pts = [(0.0, 0.0)]   # the pad itself (camera_init origin)
        for wx in (float(b['x_min']), float(b['x_max'])):
            for wy in (float(b['y_min']), float(b['y_max'])):
                dx, dy = wx - px, wy - py
                pts.append((c * dx + s_ * dy, -s_ * dx + c * dy))
        xs, ys = [p[0] for p in pts], [p[1] for p in pts]
        return (min(xs) - margin, max(xs) + margin, min(ys) - margin, max(ys) + margin, path)
    except Exception as e:  # noqa: BLE001 -- fall back to the fixed defaults, loudly
        rospy.logwarn('[relay_odometry] arena envelope from mission_config.yaml unavailable (%s); '
                      'using the fixed defaults', e)
        return None


if __name__ == '__main__':
    rospy.init_node('odometry_relay_node', anonymous=True)
    use_relative_origin = rospy.get_param('~use_relative_origin', False)
    vision_z_min = rospy.get_param('~vision_z_min', -5.0)
    vision_z_max = rospy.get_param('~vision_z_max', 10.0)
    vision_z_jump_warn = rospy.get_param('~vision_z_jump_warn', 0.6)
    vision_xy_jump_reject = rospy.get_param('~vision_xy_jump_reject', 2.5)
    vision_speed_reject = rospy.get_param('~vision_speed_reject', 6.0)
    vision_z_step_reject = rospy.get_param('~vision_z_step_reject', 1.0)
    rejection_threshold = rospy.get_param('~rejection_threshold', 15)
    # Arena sanity envelope on the raw FAST-LIO position: derived from the active arena and the pad
    # in mission_config.yaml (+ ~arena_margin), unless ~arena_x/y_min/max are set explicitly; the old
    # fixed values (-3.5..18.5, -10..10) only if the config cannot be read. Plus the gate's
    # re-localisation / fault timing.
    env = arena_envelope(float(rospy.get_param('~arena_margin', 2.5)))
    if env is None:
        env = (-3.5, 18.5, -10.0, 10.0, 'fixed defaults')
    rospy.loginfo('[relay_odometry] vision sanity envelope (camera_init): x %.2f..%.2f, y %.2f..%.2f (%s)',
                  env[0], env[1], env[2], env[3], env[4])
    vision_gate = VisionGate(
        xy_jump=vision_xy_jump_reject, speed=vision_speed_reject, z_step=vision_z_step_reject,
        x_min=rospy.get_param('~arena_x_min', env[0]), x_max=rospy.get_param('~arena_x_max', env[1]),
        y_min=rospy.get_param('~arena_y_min', env[2]), y_max=rospy.get_param('~arena_y_max', env[3]),
        reloc_n=rospy.get_param('~reloc_samples', 5), reloc_s=rospy.get_param('~reloc_min_s', 0.3),
        reloc_xy=rospy.get_param('~reloc_xy_tol', 0.3), reloc_z=rospy.get_param('~reloc_z_tol', 0.3),
        fault_s=rospy.get_param('~reject_fault_s', 1.0))
    pub = rospy.Publisher('/mavros/vision_pose/pose', PoseStamped, queue_size=10)
    pub_health = rospy.Publisher('/localization/healthy', Bool, queue_size=5)
    pub_rejected = rospy.Publisher('/localization/rejected_count', Int32, queue_size=5)
    pub_ev_ctrl = rospy.Publisher('/localization/ev_ctrl', Int32, queue_size=1, latch=True)
    threading.Thread(target=_ev_ctrl_guard, daemon=True).start()
    rospy.Subscriber('/mavros/state', State, state_callback, queue_size=1)
    rospy.Subscriber('/Fast_LIO/odometry', Odometry, odometry_callback, queue_size=10)
    rospy.Subscriber('/mission/vision_cut', Bool, vision_cut_callback, queue_size=1)
    rospy.Subscriber('/localization/height_fault', Bool, height_fault_callback, queue_size=1)
    rospy.Subscriber('/tfmini/range', Range,
                     lambda m: cut_height.on_range(rospy.Time.now().to_sec(), m.range), queue_size=5)
    rospy.loginfo("Relaying /Fast_LIO/odometry to /mavros/vision_pose/pose with EKF2 stability enhancements (relative_origin=%s, z_clamp=[%.2f, %.2f], xy_jump<=%.2f, speed<=%.2f, z_step<=%.2f, reject_threshold=%d)",
                  str(use_relative_origin), vision_z_min, vision_z_max, vision_xy_jump_reject, vision_speed_reject, vision_z_step_reject, rejection_threshold)
    rospy.spin()
