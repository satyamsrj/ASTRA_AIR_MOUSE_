#!/usr/bin/env python3
"""SIM ONLY: ground-truth wall contact monitor (P1, 22 Nov 2026).

Gazebo lets the rotors pass through walls without any force, so a wall touch that would bring the
real drone down goes unnoticed in simulation. This node makes the simulation honest:

  - reads the vehicle's TRUE pose (gazebo model_states, throttled to ~50 Hz by topic_tools),
  - looks up the true horizontal distance to the arena walls (arena_clearance.ArenaField, 2 cm),
  - clearance = distance - real prop circle radius (0.2435 m, context/competition_specs.yaml),
  - clearance <= 0 while airborne = CONTACT: logged as ROS_ERROR "[GT-CONTACT] CONTACT ...",
  - with ~cut_motors true, a contact lasting ~cut_after_s force-disarms PX4 (MAV_CMD 400,
    param2 21196) so the drone falls, as the real one would.

Never runs on the real drone (needs /gazebo/model_states and the arena mesh).
Publishes /nidar_qa/true_clearance (Float32, m) and /nidar_qa/gt_contact (Bool, latched).
On shutdown prints "[GT-CONTACT] SUMMARY ..." and writes ~summary_path (JSON).
"""
import json
import math

import numpy as np
import os
import sys
import threading
import time

import rospy
from std_msgs.msg import Bool, Float32

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import arena_clearance as AC  # noqa: E402


class GtContactMonitor(object):
    def __init__(self):
        self.arena = rospy.get_param('~arena', '') or AC.active_arena()
        self.model = rospy.get_param('~vehicle_model', '')
        self.r = float(rospy.get_param('~prop_radius', AC.prop_radius(self.model)))
        self.cut = bool(rospy.get_param('~cut_motors', False))
        self.cut_after = float(rospy.get_param('~cut_after_s', 0.0))
        self.min_alt = float(rospy.get_param('~min_alt_m', 0.3))
        self.merge_s = float(rospy.get_param('~merge_s', 1.0))
        self.summary_path = os.path.expanduser(rospy.get_param(
            '~summary_path', '~/.ros/gt_contact_%d.json' % int(time.time())))
        t0 = time.time()
        self.field = AC.ArenaField(self.arena)
        rospy.loginfo('[GT-CONTACT] arena %s field %s (%.1f s), prop radius %.4f m, cut_motors %s',
                      self.arena, self.field.D.shape, time.time() - t0, self.r, self.cut)
        self.z0 = None
        self.in_contact = False
        self.contact_t0 = None
        self.episodes = []           # [t_start, t_end, min_clear, x, y]
        self.min_clear = float('inf')
        self.min_at = None
        self.cut_done = False
        self.trace = []              # 2026-11-25: true pose track (t, x, y, z above start) for offline scoring
        self.trace_path = self.summary_path[:-5] + '_trace.npy' if self.summary_path.endswith('.json') else self.summary_path + '_trace.npy'
        self.pub_clr = rospy.Publisher('/nidar_qa/true_clearance', Float32, queue_size=1)
        self.pub_contact = rospy.Publisher('/nidar_qa/gt_contact', Bool, queue_size=1, latch=True)
        self.pub_contact.publish(Bool(False))
        from gazebo_msgs.msg import ModelStates
        rospy.Subscriber(rospy.get_param('~model_states_topic', '/nidar_qa/model_states_throttled'),
                         ModelStates, self.cb, queue_size=1, tcp_nodelay=True)
        rospy.on_shutdown(self.summary)
        # The batch harness SIGKILLs the sim, so on_shutdown may never run: keep the JSON current.
        rospy.Timer(rospy.Duration(30.0), lambda _e: self.write_json())

    def _index(self, names):
        if self.model and self.model in names:
            return names.index(self.model)
        for k in ('x500', 'f450', 'airmouse', 'iris', 'nidar_quad'):
            for i, n in enumerate(names):
                if n.startswith(k):
                    self.model = n
                    return i
        return None

    def cb(self, msg):
        i = self._index(list(msg.name))
        if i is None:
            return
        p = msg.pose[i].position
        if self.z0 is None:
            self.z0 = p.z
        if not (math.isfinite(p.x) and math.isfinite(p.y)):
            return
        c = float(self.field.dist(p.x, p.y)) - self.r
        self.trace.append((rospy.Time.now().to_sec(), p.x, p.y, p.z - self.z0))
        self.pub_clr.publish(Float32(c))
        airborne = p.z - self.z0 > self.min_alt
        now = rospy.Time.now().to_sec()
        if airborne and c < self.min_clear:
            self.min_clear, self.min_at = c, (round(now, 2), round(p.x, 3), round(p.y, 3))
        touching = airborne and c <= 0.0
        if touching and not self.in_contact:
            self.in_contact, self.contact_t0 = True, now
            if self.episodes and now - self.episodes[-1][1] <= self.merge_s:
                ep = self.episodes[-1]
            else:
                ep = [now, now, c, p.x, p.y]
                self.episodes.append(ep)
            v = msg.twist[i].linear
            rospy.logerr('[GT-CONTACT] CONTACT #%d: prop circle %.3f m into a wall at (%.2f, %.2f) z %.2f, '
                         'speed %.2f m/s', len(self.episodes), -c, p.x, p.y, p.z - self.z0, math.hypot(v.x, v.y))
            self.pub_contact.publish(Bool(True))
            self.write_json()
        if touching:
            ep = self.episodes[-1]
            ep[1] = now
            if c < ep[2]:
                ep[2], ep[3], ep[4] = c, p.x, p.y
            if self.cut and not self.cut_done and now - self.contact_t0 >= self.cut_after:
                self.cut_done = True     # set here, before the thread starts: one cut only
                threading.Thread(target=self._cut_motors, args=(c, p.x, p.y), daemon=True).start()
        elif self.in_contact:
            self.in_contact = False
            ep = self.episodes[-1]
            rospy.logwarn('[GT-CONTACT] contact #%d ended after %.2f s (deepest %.3f m)',
                          len(self.episodes), ep[1] - ep[0], -ep[2])
            self.pub_contact.publish(Bool(False))
            self.write_json()

    def _cut_motors(self, c, x, y):
        rospy.logerr('[GT-CONTACT] MOTOR CUT: simulating the real drone falling after a wall strike '
                     '(prop circle %.3f m into the wall at %.2f, %.2f)', -c, x, y)
        try:
            from mavros_msgs.srv import CommandLong
            rospy.wait_for_service('/mavros/cmd/command', timeout=2.0)
            r = rospy.ServiceProxy('/mavros/cmd/command', CommandLong)(
                broadcast=False, command=400, confirmation=0, param1=0.0, param2=21196.0,
                param3=0.0, param4=0.0, param5=0.0, param6=0.0, param7=0.0)
            rospy.logerr('[GT-CONTACT] force disarm sent: success=%s result=%s', r.success, r.result)
        except Exception as e:  # service missing / failed: keep monitoring, the log says why
            rospy.logerr('[GT-CONTACT] force disarm FAILED: %s', e)

    def write_json(self):
        try:   # 2026-11-25: true Gazebo pose track; groundtruth.npz is offset ~2 cm (anchored to the configured spawn)
            np.save(self.trace_path, np.asarray(self.trace, dtype=np.float64))
        except Exception as e:
            rospy.logwarn('[GT-CONTACT] trace save failed: %s', e)
        tot = sum(e[1] - e[0] for e in self.episodes)
        mc = self.min_clear if math.isfinite(self.min_clear) else None
        try:
            with open(self.summary_path, 'w') as f:
                json.dump({'arena': self.arena, 'model': self.model, 'prop_radius': self.r,
                           'episodes': [[round(a, 2), round(b - a, 2), round(c, 3), round(x, 2), round(y, 2)]
                                        for a, b, c, x, y in self.episodes],
                           'contact_s': round(tot, 2), 'min_clear': mc, 'min_at': self.min_at,
                           'motor_cut': self.cut_done}, f)
        except Exception:
            pass
        return tot, mc

    def summary(self):
        tot, mc = self.write_json()
        rospy.loginfo('[GT-CONTACT] SUMMARY arena %s episodes %d contact_s %.2f min_clear %s at %s motor_cut %s',
                      self.arena, len(self.episodes), tot, 'n/a' if mc is None else '%+.3f' % mc,
                      self.min_at, self.cut_done)


if __name__ == '__main__':
    rospy.init_node('gt_contact_monitor')
    GtContactMonitor()
    rospy.spin()
