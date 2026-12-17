#!/usr/bin/env python3
"""Optical flow -> velocity of FAST-LIO's body, for FAST-LIO's flow aid.

The downward flow sensor sits on the flight controller (real drone and SITL alike), so its data
reaches the companion as MAVLink OPTICAL_FLOW_RAD, which mavros publishes on
/mavros/px4flow/raw/optical_flow_rad (axes already mapped aircraft -> base_link, FLU). This node
turns each sample into the horizontal velocity of the FAST-LIO body (the Mid-360's IMU) in body
axes and publishes it as geometry_msgs/TwistWithCovarianceStamped on /flow/velocity, stamped at
the middle of the sample's integration interval. laserMapping.cpp (flow/enable) fuses it.

Per sample:
  * rejected if the integration time is zero, the gyro is missing, quality < quality_min, the
    floor distance is outside [range_min, range_max], or the speed exceeds max_speed;
  * floor distance: the distance PX4 attached to the sample (its rangefinder, averaged over the
    same integration interval, so it stays matched while climbing), moved to the flow lens height;
    else the latest /tfmini/range. Scaling a takeoff-climb sample by the newest TFmini reading
    instead put 0.05 m/s of error into it (2026-10-08);
  * velocity = PX4's own conversion (VehicleOpticalFlow.cpp, vehicle_optical_flow_vel), with the
    gyro-compensated flow scaled by the floor distance, then moved from the lens to the IMU body
    (v_body = v_lens - w x r, r = lens minus body), which matters while yawing;
  * 1-sigma = sigma_v * sqrt(255 / quality) + climb_sigma_gain * |climb rate|, on x and y; z is
    not measured (huge variance). The climb term: rising or sinking near the floor makes the image
    expand or shrink, which a flow sensor partly reads as sideways motion -- measured 0.06 m/s of
    false drift during liftoff while the vehicle had not moved sideways at all (2026-10-09). The
    climb rate is the change in PX4's floor distance between samples, smoothed.
    Measured against Gazebo truth: 0.01-0.04 m/s rms in the air (quality 140-200) and exactly 0 at
    rest on the pad (quality ~75). The first model (sigma_v / (quality / 255) with sigma_v 0.10)
    put 0.14-0.34 m/s on it, so the LiDAR's pull won every scan and FAST-LIO still slid 0.75 m.

Configuration: nidar.flow_sensor in mission_config.yaml; the body offset is the guard's
body_offset_in_base (generated from the same airframe numbers as FAST-LIO's extrinsics).
"""
import math

import rospy
from geometry_msgs.msg import TwistWithCovarianceStamped
from sensor_msgs.msg import Range

try:
    from mavros_msgs.msg import OpticalFlowRad
except ImportError:                                  # unit tests run without ROS messages
    OpticalFlowRad = None


def body_velocity(ix, iy, gx, gy, gz, dt, dist, r):
    """Velocity of the body point at -r from the lens, base_link axes (FLU), from one
    OPTICAL_FLOW_RAD sample as mavros publishes it (aircraft -> base_link already applied).

    PX4 (FRD): v_x = d * (flow_y - gyro_y) / dt, v_y = -d * (flow_x - gyro_x) / dt.
    mavros maps FRD -> FLU as (x, -y, -z) on both the flow and the gyro integrals, so in FLU:
        v_x = d * (gy - iy) / dt,  v_y = d * (ix - gx) / dt.
    """
    vx = dist * (gy - iy) / dt
    vy = dist * (ix - gx) / dt
    wx, wy, wz = gx / dt, gy / dt, gz / dt
    # The lens moves at v_body + w x r; FAST-LIO wants the body.
    vx -= wy * r[2] - wz * r[1]
    vy -= wz * r[0] - wx * r[2]
    return vx, vy


class FlowVelocity(object):
    def __init__(self):
        rospy.init_node('flow_velocity')
        cfg = rospy.get_param('/nidar/flow_sensor', {}) or {}
        self.enabled = bool(cfg.get('enabled', False))
        if not self.enabled:
            rospy.loginfo("[FLOW] nidar/flow_sensor/enabled is false; not running.")
            return
        m = cfg.get('mount', {}) or {}
        mount = (float(m.get('x', 0.0)), float(m.get('y', 0.0)), float(m.get('z', 0.0)))
        b = rospy.get_param('/flight_envelope_guard/body_offset_in_base', [0.0, 0.0, 0.0])
        self.r = tuple(mount[i] - float(b[i]) for i in range(3))
        # The TFmini's beam origin is mount_offset below base_link; the lens is -mount.z below.
        self.tfmini_to_lens = float(rospy.get_param('/nidar/rangefinder/mount_offset', 0.0573)) + mount[2]
        self.q_min = int(cfg.get('quality_min', 50))
        self.range_min = float(cfg.get('range_min', 0.10))
        self.range_max = float(cfg.get('range_max', 4.0))
        self.max_speed = float(cfg.get('max_speed', 3.0))
        self.sigma_v = float(cfg.get('sigma_v', 0.03))
        self.climb_gain = float(cfg.get('climb_sigma_gain', 0.3))
        self.last_d = None                            # (stamp, floor distance) for the climb rate
        self.climb = 0.0                              # smoothed |climb rate|, m/s
        self.range = None                             # (time, metres at the TFmini)
        self.stats = {'ok': 0, 'quality': 0, 'range': 0, 'speed': 0, 'invalid': 0}
        self.q_sum = 0
        self.pub = rospy.Publisher(cfg.get('velocity_topic', '/flow/velocity'),
                                   TwistWithCovarianceStamped, queue_size=20)
        rospy.Subscriber('/tfmini/range', Range, self.range_cb, queue_size=10)
        rospy.Subscriber(cfg.get('raw_topic', '/mavros/px4flow/raw/optical_flow_rad'),
                         OpticalFlowRad, self.flow_cb, queue_size=20)
        rospy.Timer(rospy.Duration(5.0), self.report)
        rospy.loginfo("[FLOW] up: lens at (%.3f, %.3f, %.3f) from the FAST-LIO body, quality >= %d, "
                      "floor %.2f-%.2f m, sigma %.2f m/s.", self.r[0], self.r[1], self.r[2],
                      self.q_min, self.range_min, self.range_max, self.sigma_v)

    def range_cb(self, msg):
        if math.isfinite(msg.range) and msg.min_range <= msg.range <= msg.max_range:
            self.range = (rospy.get_time(), msg.range)

    def floor_distance(self, msg):
        if msg.distance > 0.0:
            return msg.distance + self.tfmini_to_lens
        if self.range is not None and rospy.get_time() - self.range[0] < 0.5:
            return self.range[1] + self.tfmini_to_lens
        return None

    def flow_cb(self, msg):
        dt = msg.integration_time_us * 1e-6
        gyro = (msg.integrated_xgyro, msg.integrated_ygyro, msg.integrated_zgyro)
        if dt <= 0.0 or not all(math.isfinite(g) for g in gyro):
            self.stats['invalid'] += 1
            return
        if msg.quality < self.q_min:
            self.stats['quality'] += 1
            return
        d = self.floor_distance(msg)
        if d is None or not (self.range_min <= d <= self.range_max):
            self.stats['range'] += 1
            return
        t = msg.header.stamp.to_sec()
        if self.last_d is not None and t - self.last_d[0] > 1e-3:
            rate = abs(d - self.last_d[1]) / (t - self.last_d[0])
            self.climb = 0.5 * self.climb + 0.5 * min(rate, 3.0)
        self.last_d = (t, d)
        vx, vy = body_velocity(msg.integrated_x, msg.integrated_y, gyro[0], gyro[1], gyro[2],
                               dt, d, self.r)
        if math.hypot(vx, vy) > self.max_speed:
            self.stats['speed'] += 1
            return
        sigma = self.sigma_v * math.sqrt(255.0 / max(msg.quality, 1)) + self.climb_gain * self.climb
        out = TwistWithCovarianceStamped()
        out.header.stamp = msg.header.stamp - rospy.Duration(dt / 2.0)
        out.header.frame_id = 'flow_body'
        out.twist.twist.linear.x, out.twist.twist.linear.y = vx, vy
        cov = [0.0] * 36
        cov[0] = cov[7] = sigma * sigma
        cov[14] = cov[21] = cov[28] = cov[35] = 1e6
        out.twist.covariance = cov
        self.pub.publish(out)
        self.stats['ok'] += 1
        self.q_sum += msg.quality

    def report(self, _evt):
        n = self.stats['ok']
        rospy.loginfo("[FLOW] last 5 s: %d used (mean quality %.0f); rejected quality %d, floor "
                      "range %d, speed %d, invalid %d.", n, self.q_sum / n if n else 0.0,
                      self.stats['quality'], self.stats['range'], self.stats['speed'],
                      self.stats['invalid'])
        self.stats = dict.fromkeys(self.stats, 0)
        self.q_sum = 0


if __name__ == '__main__':
    FlowVelocity()
    rospy.spin()
