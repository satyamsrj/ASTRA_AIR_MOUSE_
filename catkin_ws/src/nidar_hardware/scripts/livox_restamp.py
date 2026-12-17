#!/usr/bin/env python3
"""Livox Mid-360 driver output -> the same topics on ROS time (hardware only).

livox_ros_driver2 publishes /livox/raw/lidar (livox_ros_driver2/CustomMsg) and /livox/raw/imu
(hw_drivers.launch remaps them there). This node republishes both, byte for byte, on the topics
FAST-LIO and the simulation use (/livox/lidar, /livox/imu), with only the header stamp changed.

WHY. Without PTP the Mid-360 stamps scans and IMU samples with its own clock (time since power
on). FAST-LIO itself only needs scans and IMU on one clock, and they share the LiDAR's. But two
other inputs are on ROS time: the optical flow (/flow/velocity, matched to scans within 0.2 s,
laserMapping.cpp) and PX4's vision delay (EKF2_EV_DELAY). So both streams are shifted onto ROS
time by one common offset, estimated as the minimum (arrival - sensor stamp) over a sliding
window: the minimum is the least-delayed sample, so jitter does not enter, and the window
follows the slow drift between the two crystals. If the sensor stamps are already within 1 s of
ROS time (PTP, hardware.yaml lidar.time_sync: ptp), nothing is shifted.

Only header.stamp is rewritten. FAST-LIO reads the scan start from header.stamp and each point's
offset_time relative to it (preprocess.cpp avia_handler); CustomMsg.timebase is left as the
sensor sent it, and nothing in the stack reads it.

Publishes /nidar/livox/status (JSON, 1 Hz: rates, re-stamp state, offset) for the mission
commander and the operator.

MONITOR-ONLY MODE (hardware.yaml lidar.time_sync: none, 2026-11-02). Re-publishing every
CustomMsg in Python cost 12-16% of a Jetson core, as much as the driver itself (measured live,
~20k points at 10 Hz). On the real drone the Mid-360's clock was 0.0001 s from ROS time, so the
re-stamp never shifted anything. In this mode hw_drivers.launch lets the driver publish straight
to /livox/lidar and /livox/imu and this node publishes nothing but the status: it reads the IMU
stamps (200 Hz, the least-delayed samples) to estimate the clock offset, counts scans without
looking inside them (the commander and the GCS gate on lidar_hz in the status), and flags
clock_ok: false plus an ERROR log when |offset| > max_offset_s (0.1 s: the flow match window is
0.2 s, laserMapping.cpp). It cannot fix a bad clock; hw_bringup.sh refuses to continue on one.
"""
import collections
import json
import struct

import rospy

# Header layout in a serialized ROS1 message: uint32 seq, uint32 secs, uint32 nsecs, string id.
STAMP_OFFSET = 4
SYNCED_TOLERANCE_S = 1.0


def read_stamp(buf):
    secs, nsecs = struct.unpack_from('<II', buf, STAMP_OFFSET)
    return secs + nsecs * 1e-9


def write_stamp(buf, t):
    """Overwrite the header stamp of a serialized message (bytearray) with time t (seconds)."""
    secs = int(t)
    nsecs = int(round((t - secs) * 1e9))
    if nsecs >= 1000000000:
        secs, nsecs = secs + 1, nsecs - 1000000000
    struct.pack_into('<II', buf, STAMP_OFFSET, secs, nsecs)


class ClockMapper(object):
    """Sensor clock -> ROS time: offset = min over the window of (arrival - sensor stamp)."""

    def __init__(self, window_s=10.0, mode='auto'):
        self.window_s = window_s
        self.mode = mode            # auto | restamp | none
        self.samples = collections.deque()
        self.offset = None
        self.active = None          # None until decided: True = shifting stamps

    def observe(self, sensor_t, arrival_t):
        d = arrival_t - sensor_t
        self.samples.append((arrival_t, d))
        while self.samples and arrival_t - self.samples[0][0] > self.window_s:
            self.samples.popleft()
        self.offset = min(s[1] for s in self.samples)
        if self.active is None:
            if self.mode == 'none':
                self.active = False
            elif self.mode == 'restamp':
                self.active = True
            else:
                self.active = abs(d) > SYNCED_TOLERANCE_S

    def to_ros(self, sensor_t):
        if not self.active or self.offset is None:
            return sensor_t
        return sensor_t + self.offset


def relabeled(msg_cls):
    """An AnyMsg subclass that publishes raw bytes under msg_cls's type."""
    return type('Raw_' + msg_cls._type.replace('/', '_'), (rospy.AnyMsg,), {
        '_type': msg_cls._type, '_md5sum': msg_cls._md5sum, '_full_text': msg_cls._full_text,
        '_has_header': False})


class LivoxRestamp(object):
    def __init__(self):
        from livox_ros_driver2.msg import CustomMsg
        from sensor_msgs.msg import Imu
        from std_msgs.msg import String

        # restamp: always shift; ptp: never; auto: shift only when the clocks are > 1 s apart;
        # none: monitor only, the driver publishes /livox/lidar and /livox/imu itself.
        mode = rospy.get_param('~time_sync', 'auto')
        self.monitor_only = mode == 'none'
        self.max_offset_s = float(rospy.get_param('~max_offset_s', 0.1))
        self.clock = ClockMapper(window_s=float(rospy.get_param('~offset_window_s', 10.0)),
                                 mode={'ptp': 'none', 'none': 'none',
                                       'restamp': 'restamp'}.get(mode, 'auto'))
        p = lambda k, d: rospy.get_param('~' + k, d)  # noqa: E731
        self.counts = {'lidar': 0, 'imu': 0}
        if self.monitor_only:
            # in_lidar / in_imu are the driver's own output topics here (hw_drivers.launch).
            # AnyMsg: the bytes are counted, never unpacked or copied; only the IMU stamp is read.
            rospy.Subscriber(p('in_imu', '/livox/imu'), rospy.AnyMsg, self.monitor_imu_cb,
                             queue_size=400, tcp_nodelay=True)
            if p('monitor_lidar', True):
                rospy.Subscriber(p('in_lidar', '/livox/lidar'), rospy.AnyMsg, self.monitor_lidar_cb,
                                 queue_size=1, buff_size=2 ** 24)
        else:
            self.cloud_cls, self.imu_cls = relabeled(CustomMsg), relabeled(Imu)
            # Topic names are parameters, not remaps: rospy applies remaps transitively, so
            # remapping both ends to pass the simulator's /livox/lidar through (test_takeoff.sh
            # HW_COMMANDER=1) would subscribe the node to its own output.
            self.pub_cloud = rospy.Publisher(p('out_lidar', '/livox/lidar'), self.cloud_cls,
                                             queue_size=5)
            self.pub_imu = rospy.Publisher(p('out_imu', '/livox/imu'), self.imu_cls, queue_size=400)
            rospy.Subscriber(p('in_lidar', '/livox/raw/lidar'), rospy.AnyMsg, self.cloud_cb,
                             queue_size=5, buff_size=2 ** 24, tcp_nodelay=True)
            rospy.Subscriber(p('in_imu', '/livox/raw/imu'), rospy.AnyMsg, self.imu_cb,
                             queue_size=400, tcp_nodelay=True)
        self.String = String
        self.pub_status = rospy.Publisher('/nidar/livox/status', String, queue_size=1, latch=True)
        self.last_status = rospy.get_time()
        self.announced = False
        rospy.Timer(rospy.Duration(1.0), self.status)

    def _forward(self, raw, cls, pub, learn):
        now = rospy.get_time()
        buf = bytearray(raw._buff)
        t = read_stamp(buf)
        if learn:
            self.clock.observe(t, now)
        if self.clock.active is None:
            return              # the first IMU sample decides the mode; nothing to forward yet
        if self.clock.active:
            write_stamp(buf, self.clock.to_ros(t))
        out = cls()
        out._buff = bytes(buf)
        pub.publish(out)

    def imu_cb(self, raw):
        # IMU at 200 Hz carries the least-delayed samples: it drives the offset estimate.
        self.counts['imu'] += 1
        self._forward(raw, self.imu_cls, self.pub_imu, learn=True)

    def monitor_imu_cb(self, raw):
        self.counts['imu'] += 1
        self.clock.observe(read_stamp(raw._buff), rospy.get_time())

    def monitor_lidar_cb(self, raw):
        self.counts['lidar'] += 1

    def clock_ok(self):
        """False when the sensor stamps are further than max_offset_s from ROS time and nothing
        shifts them (monitor-only mode, or ptp). None until the first IMU sample."""
        if self.clock.offset is None:
            return None
        if self.clock.active:
            return True         # shifted onto ROS time: the offset is what the shift removes
        return abs(self.clock.offset) <= self.max_offset_s

    def cloud_cb(self, raw):
        self.counts['lidar'] += 1
        self._forward(raw, self.cloud_cls, self.pub_cloud, learn=self.clock.active is None)

    def status(self, _evt):
        now = rospy.get_time()
        dt = max(1e-3, now - self.last_status)
        self.last_status = now
        hz = {k: round(v / dt, 1) for k, v in self.counts.items()}
        self.counts = {'lidar': 0, 'imu': 0}
        ok = self.clock_ok()
        self.pub_status.publish(self.String(data=json.dumps({
            'lidar_hz': hz['lidar'], 'imu_hz': hz['imu'],
            'restamping': bool(self.clock.active), 'monitor_only': self.monitor_only,
            'clock_ok': ok,
            'clock_offset_s': None if self.clock.offset is None else round(self.clock.offset, 4)})))
        if ok is False:
            rospy.logerr_throttle(5.0, '[livox_restamp] Mid-360 clock is %.3f s off ROS time and '
                                       'nothing re-stamps it (limit %.2f s): flow matching and '
                                       'PX4 vision delay are wrong. Set lidar.time_sync: restamp '
                                       '(hardware.yaml) or fix the clock sync.', self.clock.offset, self.max_offset_s)
        if self.clock.active is None:
            rospy.logwarn_throttle(15.0, '[livox_restamp] no Mid-360 IMU yet: is the driver up '
                                         'and the Mid-360 reachable (ping)?')
        elif not self.announced:
            self.announced = True
            if self.monitor_only:
                rospy.loginfo('[livox_restamp] monitor only: the driver publishes /livox/lidar and '
                              '/livox/imu directly; clock offset %.4f s.', self.clock.offset)
            elif self.clock.active:
                rospy.loginfo('[livox_restamp] Mid-360 clock is %.3f s off ROS time: re-stamping '
                              'scans and IMU onto ROS time (PTP avoids this).', self.clock.offset)
            else:
                rospy.loginfo('[livox_restamp] Mid-360 stamps already on ROS time (PTP): '
                              'forwarding unchanged.')


if __name__ == '__main__':
    rospy.init_node('livox_restamp')
    LivoxRestamp()
    rospy.spin()
