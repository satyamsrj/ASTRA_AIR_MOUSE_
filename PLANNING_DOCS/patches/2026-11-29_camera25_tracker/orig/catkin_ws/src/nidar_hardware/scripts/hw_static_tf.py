#!/usr/bin/env python3
"""Static TF of the real drone's camera and rangefinder, from hardware.yaml (loaded as /hardware/...).

    base_link -> camera_link   the camera, x along the optical axis, y left, z up: the frame
                               survivor_detector.py back-projects in (detector.launch publishes
                               the simulation's instead; hw_mission.launch turns that off)
    base_link -> tfmini_link   the rangefinder, x along the beam (straight down); for RViz only

The LiDAR frames (body -> base_link -> livox_frame) come from the URDF that nidar_mapping.launch
loads (x500_mid360.urdf), generated from mission_config.yaml lidar_mid360 like in simulation.
"""
import math

import rospy
import tf2_ros
from geometry_msgs.msg import TransformStamped
from tf.transformations import quaternion_from_euler


def mount(section):
    m = rospy.get_param('/hardware/%s/mount' % section, {}) or {}
    return {k: float(m.get(k, 0.0)) for k in ('x', 'y', 'z', 'roll', 'pitch', 'yaw')}


def tf(parent, child, xyz, rpy_deg):
    t = TransformStamped()
    t.header.stamp = rospy.Time.now()
    t.header.frame_id, t.child_frame_id = parent, child
    t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = xyz
    q = quaternion_from_euler(*[math.radians(a) for a in rpy_deg])
    t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = q
    return t


def main():
    rospy.init_node('hw_static_tf')
    cm, rm = mount('camera'), mount('rangefinder')
    # The TFmini's height is the one the simulation shares (mission_config.yaml rangefinder).
    rm['z'] = -float(rospy.get_param('/nidar/rangefinder/mount_offset', 0.0))
    out = [
        # ROS RPY: +pitch turns +x towards -z, so pitch 15 = lens 15 deg down.
        tf('base_link', 'camera_link', (cm['x'], cm['y'], cm['z']), (cm['roll'], cm['pitch'], cm['yaw'])),
        # Range convention: x along the beam. Pitch +90 deg turns +x to point down.
        tf('base_link', 'tfmini_link', (rm['x'], rm['y'], rm['z']), (0.0, 90.0, 0.0)),
    ]
    tf2_ros.StaticTransformBroadcaster().sendTransform(out)
    rospy.loginfo('[hw_static_tf] published %s', ', '.join(
        '%s->%s' % (t.header.frame_id, t.child_frame_id) for t in out))
    rospy.spin()


if __name__ == '__main__':
    main()
