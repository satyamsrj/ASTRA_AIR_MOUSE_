#!/usr/bin/env python3
"""The survivor camera's tilt must agree everywhere it is defined (25 deg down since 2026-11-28):

  * mission_config.yaml nidar.camera.mount.pitch_deg      (negative = down)
  * hardware.yaml hardware.camera.mount.pitch              (positive = down, hw_static_tf.py)
  * every mid360 simulation SDF: camera_link pose x sensor pose -> optical axis elevation
  * detector.launch's static camera_link TF chain (the simulation's ROS view of the SDF)

Run: python3 -m unittest discover -s catkin_ws/src/nidar_config/test
"""
import math
import os
import re
import unittest

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..', '..', '..', '..'))
CFG = os.path.join(HERE, '..', 'config')
MODELS = ['simulation/PX4-Autopilot-v1.16.2/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models',
          'simulation/px4_1162_overlay/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models']
VEHICLES = ['x500_mid360', 'airmouse_mid360', 'airmouse2_mid360', 'f450_mid360']
DETECTOR_LAUNCH = os.path.join(REPO, 'catkin_ws', 'src', 'nidar_perception', 'launch', 'detector.launch')


def rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1.0]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    return Rz.dot(Ry).dot(Rx)


def elevation_azimuth(R):
    a = R[:, 0]
    return math.degrees(math.asin(a[2])), math.degrees(math.atan2(a[1], a[0]))


def load(name):
    with open(os.path.join(CFG, name)) as fh:
        return yaml.safe_load(fh)


def mission_pitch_down():
    return -float(load('mission_config.yaml')['nidar']['camera']['mount']['pitch_deg'])


class CameraMount(unittest.TestCase):
    def test_mission_and_hardware_agree(self):
        hw = float(load('hardware.yaml')['hardware']['camera']['mount']['pitch'])
        self.assertAlmostEqual(mission_pitch_down(), hw, places=6)
        self.assertAlmostEqual(hw, 25.0, places=6)

    def test_sim_sdfs_aim_at_the_configured_tilt(self):
        want = mission_pitch_down()
        seen = 0
        for base in MODELS:
            for v in VEHICLES:
                path = os.path.join(REPO, base, v, v + '.sdf')
                if not os.path.exists(path):
                    continue
                with open(path) as fh:
                    txt = fh.read()
                link = re.search(r'<link name="camera_link">\s*<pose>([^<]+)</pose>', txt)
                sensor = re.search(r'<sensor name="camera"[^>]*>.*?<pose>([^<]+)</pose>', txt, re.S)
                self.assertTrue(link and sensor, path)
                lp = [float(x) for x in link.group(1).split()]
                sp = [float(x) for x in sensor.group(1).split()]
                el, az = elevation_azimuth(rpy(*lp[3:]).dot(rpy(*sp[3:])))
                self.assertAlmostEqual(el, -want, delta=0.05, msg=path)
                self.assertAlmostEqual(az, 0.0, delta=0.05, msg=path)
                seen += 1
        if seen == 0:
            self.skipTest('no simulation SDFs in this checkout')

    def test_detector_launch_tf_matches(self):
        with open(DETECTOR_LAUNCH) as fh:
            txt = fh.read()
        a = re.search(r'name="camera_mount_tf"\s+args="([^"]+)"', txt).group(1).split()
        b = re.search(r'name="camera_link_tf"\s+args="([^"]+)"', txt).group(1).split()
        # static_transform_publisher: x y z yaw pitch roll parent child
        Ra = rpy(float(a[5]), float(a[4]), float(a[3]))
        Rb = rpy(float(b[5]), float(b[4]), float(b[3]))
        el, az = elevation_azimuth(Ra.dot(Rb))
        self.assertAlmostEqual(el, -mission_pitch_down(), delta=0.05)
        self.assertAlmostEqual(az, 0.0, delta=0.05)


if __name__ == '__main__':
    unittest.main()
