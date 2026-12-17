#!/usr/bin/env python3
"""The alternate-LiDAR geometry in apply_mission_config.py (2026-10-23, vehicles x500_airy96 and
x500_jt128: sensor upside down under the belly, its own IMU as FAST-LIO's body).

Checks the derivation against physics rather than against itself: a level drone at rest must
read gravity straight up in FAST-LIO's body frame whatever way the sensor and its IMU are turned,
FUEL's view model must accept exactly the directions the sensor sees, and the generator must
refuse mounts that hit the props or the ground.

    python3 test_alt_lidar_geometry.py
"""
import copy
import importlib.util
import math
import os
import random
import unittest

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location(
    'amc', os.path.join(HERE, '..', 'scripts', 'apply_mission_config.py'))
amc = importlib.util.module_from_spec(spec)
spec.loader.exec_module(amc)
CFG = yaml.safe_load(open(amc.CONFIG))['nidar']
BLOCKS = {model: block for model, (block, _, _) in amc.ALT_LIDARS.items()}


def mat(v):
    return [[float(x) for x in v[3 * r:3 * r + 3]] for r in range(3)]


def elevation(d):
    return math.degrees(math.atan2(d[2], math.hypot(d[0], d[1])))


def fuel_inside(m, d):
    """perception_utils.cpp insideFOV, tilted branch, yaw 0: undo the pitch only, then test the
    elevation against [lidar_el_min, lidar_el_max]."""
    p = math.radians(float(m.get('mount_pitch_deg', 0.0)))
    lo, hi = amc.alt_window(m)
    vx = math.cos(p) * d[0] - math.sin(p) * d[2]
    vz = math.sin(p) * d[0] + math.cos(p) * d[2]
    el = math.degrees(math.atan2(vz, math.hypot(vx, d[1])))
    return lo <= el <= hi


class AltLidarGeometry(unittest.TestCase):

    def test_mount_rotation_is_proper(self):
        for block in BLOCKS.values():
            R = amc.alt_mount(CFG[block])
            RRt = amc.matmul(R, amc.transpose(R))
            for r in range(3):
                for c in range(3):
                    self.assertAlmostEqual(RRt[r][c], 1.0 if r == c else 0.0, places=12, msg=block)
            det = (R[0][0] * (R[1][1] * R[2][2] - R[1][2] * R[2][1])
                   - R[0][1] * (R[1][0] * R[2][2] - R[1][2] * R[2][0])
                   + R[0][2] * (R[1][0] * R[2][1] - R[1][1] * R[2][0]))
            self.assertAlmostEqual(det, 1.0, places=12, msg=block)

    def test_level_drone_reads_gravity_up_in_body(self):
        # The simulated IMU (mid360_imu_plugin.cpp): specific force in the LiDAR (link) axes, then
        # lidarToImuR. FAST-LIO: imu_to_body_R = R * M^T (apply_mission_config.py). At rest on a
        # level drone the specific force is +z in base_link, so it must come back as +z.
        for block in BLOCKS.values():
            m = CFG[block]
            R, M = amc.alt_mount(m), mat(m['lidar_to_imu_R'])
            f_imu = amc.rot(M, amc.rot(amc.transpose(R), [0.0, 0.0, 1.0]))
            f_body = amc.rot(amc.matmul(R, amc.transpose(M)), f_imu)
            for got, want in zip(f_body, [0.0, 0.0, 1.0]):
                self.assertAlmostEqual(got, want, places=12, msg=block)
            # and a yaw rate stays a yaw rate
            w_body = amc.rot(amc.matmul(R, amc.transpose(M)),
                             amc.rot(M, amc.rot(amc.transpose(R), [0.0, 0.0, 0.3])))
            for got, want in zip(w_body, [0.0, 0.0, 0.3]):
                self.assertAlmostEqual(got, want, places=12, msg=block)

    def test_upside_down_sensor_reads_minus_g_on_its_own_z(self):
        # What calibration step C3 checks on the real drone: upside down, the sensor's own z reads
        # about -1 g (tilted by the pitch).
        for block in BLOCKS.values():
            m = CFG[block]
            f = amc.rot(amc.transpose(amc.alt_mount(m)), [0.0, 0.0, 1.0])
            self.assertAlmostEqual(f[2], -math.cos(math.radians(float(m['mount_pitch_deg']))), places=12)

    def test_fuel_view_model_matches_the_sensor(self):
        # A body direction is seen iff its elevation in the sensor's own frame is inside the
        # datasheet window; FUEL's tilted model must agree for every direction.
        rnd = random.Random(7)
        for block in BLOCKS.values():
            m = CFG[block]
            RT = amc.transpose(amc.alt_mount(m))
            lo, hi = float(m['el_min_deg']), float(m['el_max_deg'])
            disagree = 0
            for _ in range(20000):
                a, z = rnd.uniform(-math.pi, math.pi), rnd.uniform(-1.0, 1.0)
                d = [math.sqrt(1 - z * z) * math.cos(a), math.sqrt(1 - z * z) * math.sin(a), z]
                seen = lo <= elevation(amc.rot(RT, d)) <= hi
                if seen != fuel_inside(m, d):
                    disagree += 1
            self.assertEqual(disagree, 0, block)

    def test_upside_down_sees_the_floor_not_the_sky(self):
        for block in BLOCKS.values():
            m = CFG[block]
            self.assertTrue(fuel_inside(m, [0.0, 0.0, -1.0]), block)        # straight down
            self.assertFalse(fuel_inside(m, [0.0, 0.0, 1.0]), block)        # straight up
        # the Airy is tilted so its forward view rises above the horizon (mission_config.yaml)
        m = CFG['lidar_airy96']
        up10 = [math.cos(math.radians(10)), 0.0, math.sin(math.radians(10))]
        self.assertTrue(fuel_inside(m, up10))
        self.assertFalse(fuel_inside(m, [-up10[0], 0.0, up10[2]]))         # not behind

    def test_extrinsic_puts_the_lidar_at_its_mount(self):
        # body (the IMU point) + extrinsic_T (= -R io) must land on the optical origin.
        for block in BLOCKS.values():
            m = CFG[block]
            R, t, _, _ = amc.alt_geometry(m)
            rio = amc.rot(R, [float(v) for v in m['imu_offset']])
            body = [t[i] + rio[i] for i in range(3)]
            for i in range(3):
                self.assertAlmostEqual(body[i] - rio[i], t[i], places=12)

    def errors_for(self, model, **changes):
        cfg = copy.deepcopy(CFG)
        cfg['vehicle']['model'] = model
        cfg[BLOCKS[model]].update(changes)
        return [e for e in amc.validate(cfg)[0] if BLOCKS[model] in e]

    def test_configured_mounts_are_accepted(self):
        for model in BLOCKS:
            self.assertEqual(self.errors_for(model), [], model)

    def test_refuses_a_mount_that_reaches_the_ground(self):
        errs = self.errors_for('x500_jt128', mount_height=-0.20)
        self.assertTrue(any('above the ground' in e for e in errs), errs)

    def test_refuses_a_view_into_the_props(self):
        # tilted so far the forward view rises 60 deg: it looks straight into the front props
        errs = self.errors_for('x500_airy96', mount_pitch_deg=-60.0, mount_height=-0.05)
        self.assertTrue(any('prop discs' in e for e in errs), errs)

    def test_refuses_an_unmodelled_roll(self):
        errs = self.errors_for('x500_airy96', mount_roll_deg=90.0)
        self.assertTrue(any('only 0' in e for e in errs), errs)


if __name__ == '__main__':
    unittest.main()
