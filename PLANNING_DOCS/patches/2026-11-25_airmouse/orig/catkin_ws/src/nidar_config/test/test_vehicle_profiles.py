#!/usr/bin/env python3
"""Vehicle profiles in apply_mission_config.py (2026-11-20, f450_mid360).

The profile must change only its own vehicle: the default vehicle's config and files stay as they
were, the merged values are the measured F450 ones, and the derived values (body offset, clearance
band, guard overlay, airframe lever arms, FUEL datums) follow from them by the same rules as the
x500's. The generator must refuse profiles that put the LiDAR rays into the props or leave the
rangefinder blind on the pad.

    python3 -m unittest test_vehicle_profiles
"""
import copy
import importlib.util
import math
import os
import re
import subprocess
import sys
import tempfile
import unittest

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPT = os.path.join(HERE, '..', 'scripts', 'apply_mission_config.py')
spec = importlib.util.spec_from_file_location('amc', SCRIPT)
amc = importlib.util.module_from_spec(spec)
spec.loader.exec_module(amc)
CFG = yaml.safe_load(open(amc.CONFIG))['nidar']
NAME = 'f450_mid360'


def read(path):
    with open(path) as f:
        return f.read()


class TestMerge(unittest.TestCase):
    def test_default_vehicle_unchanged(self):
        self.assertEqual(CFG['vehicle']['model'], 'x500_mid360')
        self.assertEqual(CFG['guard']['clearance']['hard_m'], 0.40)
        self.assertEqual(CFG['lidar_mid360']['mount_height'], 0.21)
        self.assertNotIn('min_inflation_margin', CFG['vehicle'])

    def test_merge_does_not_touch_source(self):
        before = copy.deepcopy(CFG)
        amc.profile_cfg(CFG, NAME)
        self.assertEqual(before, CFG)

    def test_deep_merge(self):
        a = {'x': {'y': 1, 'z': 2}, 'k': [1, 2]}
        amc.deep_merge(a, {'x': {'y': 5}, 'k': [3]})
        self.assertEqual(a, {'x': {'y': 5, 'z': 2}, 'k': [3]})

    def test_profile_values(self):
        pc = amc.profile_cfg(CFG, NAME)
        self.assertEqual(pc['vehicle']['model'], NAME)
        self.assertEqual(pc['guard']['clearance']['hard_m'], CFG['guard']['clearance']['hard_m'])  # 0.40, no override
        self.assertEqual(pc['guard']['clearance']['slow_m'], CFG['guard']['clearance']['slow_m'])
        self.assertEqual(pc['lidar_mid360']['mount_pitch_deg'], 20.0)
        # untouched keys come from the base
        self.assertEqual(pc['lidar_mid360']['imu_offset'], CFG['lidar_mid360']['imu_offset'])
        self.assertEqual(pc['arena'], CFG['arena'])

    def test_reach_from_odometry_body(self):
        # The guard and FUEL place the odometry body (Mid-360 IMU), so the prop reach that matters is
        # the farthest prop tip from that point, not from base_link (user decision 2026-11-20).
        pc = amc.profile_cfg(CFG, NAME)
        bx, by, _ = amc.mid360_body(pc['lidar_mid360'])
        h, rp = pc['vehicle']['prop_hub_xy'], pc['vehicle']['prop_radius']
        reach = max(math.hypot(sx * h - bx, sy * h - by) for sx in (1, -1) for sy in (1, -1)) + rp
        self.assertAlmostEqual(reach, 0.345, places=3)
        self.assertAlmostEqual(pc['vehicle']['collision_radius'], round(reach, 3), places=6)
        cl, infl = pc['guard']['clearance'], pc['planner']['obstacles_inflation']
        self.assertEqual(cl['hard_m'], 0.40)
        self.assertEqual(infl, 0.40)
        self.assertGreaterEqual(cl['hard_m'], reach + 0.05)
        # the stated margin is the real one, not a loosened rule
        self.assertAlmostEqual(pc['vehicle']['min_inflation_margin'], round(infl - reach, 3), places=6)
        self.assertGreaterEqual(pc['planner']['astar_escape_min_clearance'], reach)
        self.assertGreaterEqual(pc['planner']['astar_escape_max_clearance'],
                                pc['planner']['astar_escape_min_clearance'])


class TestDerived(unittest.TestCase):
    def setUp(self):
        self.pc = amc.profile_cfg(CFG, NAME)

    def test_body_offset(self):
        # Mid-360 IMU = optical origin + Ry(20 deg) * factory offset
        bx, by, bz = amc.mid360_body(self.pc['lidar_mid360'])
        p = math.radians(20)
        io = CFG['lidar_mid360']['imu_offset']
        self.assertAlmostEqual(bx, 0.033 + math.cos(p) * io[0] + math.sin(p) * io[2], places=5)
        self.assertAlmostEqual(by, io[1], places=5)
        self.assertAlmostEqual(bz, 0.186 - math.sin(p) * io[0] + math.cos(p) * io[2], places=5)

    def test_clearance_band_same_height_around_base_link(self):
        cl0, cl = CFG['guard']['clearance'], self.pc['guard']['clearance']
        bz0 = amc.mid360_body(CFG['lidar_mid360'])[2]
        bz = amc.mid360_body(self.pc['lidar_mid360'])[2]
        for k in ('z_min_m', 'z_max_m'):
            self.assertAlmostEqual(cl[k] + bz, cl0[k] + bz0, places=3)
        # the rear band is LiDAR-relative: same sensor, same pitch -> unchanged
        self.assertEqual(cl['rear_z_max_m'], cl0['rear_z_max_m'])

    def test_rays_clear_props(self):
        gap = amc.mid360_prop_margin(self.pc['lidar_mid360'], self.pc['vehicle'])
        self.assertGreater(gap, 0.03)

    def test_validator_accepts_profile(self):
        self.assertEqual(amc.validate(self.pc)[0], [])

    def test_validator_rejects_low_lidar(self):
        pc = copy.deepcopy(self.pc)
        pc['lidar_mid360']['mount_height'] = 0.10
        self.assertTrue(any('cut the prop discs' in e for e in amc.validate(pc)[0]))

    def test_validator_rejects_blind_rangefinder(self):
        pc = copy.deepcopy(self.pc)
        pc['rangefinder']['range_min'] = 0.10      # the TFmini's minimum: blind on the pad
        self.assertTrue(any('no height on the pad' in e for e in amc.validate(pc)[0]))

    def test_inflation_margin_rule_per_vehicle(self):
        pc = copy.deepcopy(self.pc)
        del pc['vehicle']['min_inflation_margin']   # the x500 rule (0.10) would refuse 0.40 - 0.3089
        self.assertTrue(any('obstacles_inflation' in e for e in amc.validate(pc)[0]))


class TestGeneratedFiles(unittest.TestCase):
    """The rendered files on disk agree with the merged config (run the generator first)."""

    def setUp(self):
        self.pc = amc.profile_cfg(CFG, NAME)
        self.p = amc.profile_paths(NAME)
        self.b = amc.mid360_body(self.pc['lidar_mid360'])

    def test_generator_check_clean(self):
        r = subprocess.run([sys.executable, SCRIPT, '--check'], stdout=subprocess.PIPE,
                           stderr=subprocess.STDOUT, universal_newlines=True)
        self.assertEqual(r.returncode, 0, r.stdout)
        self.assertIn('0 value(s) would change', r.stdout)

    def test_guard_overlay(self):
        g = yaml.safe_load(read(self.p['guard']))['flight_envelope_guard']
        self.assertEqual(g['clearance_hard_m'], 0.40)
        self.assertEqual(g['body_offset_in_base'], list(self.b))
        spawn = round(CFG['launch_pad']['thickness'] + self.pc['vehicle']['belly_clearance'], 3)
        self.assertAlmostEqual(g['spawn_world_z'], spawn + self.b[2], places=5)
        base = yaml.safe_load(read(amc.GUARD_YAML))['flight_envelope_guard']
        self.assertTrue(set(g) <= set(base), set(g) - set(base))   # overlay never invents keys

    def test_airframe_lever_arms(self):
        for path in self.p['airframe']:
            t = read(path)
            get = lambda k: float(re.search(r'^param set-default %s (\S+)' % k, t, re.M).group(1))  # noqa: E731
            self.assertAlmostEqual(get('EKF2_EV_POS_X'), self.b[0], places=5)
            self.assertAlmostEqual(get('EKF2_EV_POS_Y'), -self.b[1], places=5)
            self.assertAlmostEqual(get('EKF2_EV_POS_Z'), -self.b[2], places=5)
            self.assertAlmostEqual(get('EKF2_RNG_POS_Z'), self.pc['rangefinder']['mount_offset'], places=5)
            self.assertAlmostEqual(get('EKF2_OF_POS_Z'), -self.pc['flow_sensor']['mount']['z'], places=5)
            self.assertEqual(re.search(r'^SITL_MODEL=(\S+)', t, re.M).group(1), NAME)

    def _flat_mass(self):
        """All-up mass from the SDFs: f450.sdf links + f450_mid360.sdf links + included sensor models."""
        sdf_dir = os.path.dirname(self.p['sdf'][1])
        frame = read(os.path.join(sdf_dir, '..', 'f450', 'f450.sdf'))
        top = read(self.p['sdf'][1])
        models = os.path.join(HERE, '..', '..', 'nidar_sim', 'models')
        inc = sum(float(re.search(r'<mass>([0-9.]+)</mass>', read(os.path.join(models, u, 'model.sdf'))).group(1))
                  for u in re.findall(r'<uri>model://(mtf01p_range|nidar_flow)</uri>', top))
        own = lambda s: sum(float(v) for v in re.findall(r'<mass>([0-9.]+)</mass>', s))  # noqa: E731
        return own(frame) + own(top) + inc, frame

    def test_airframe_hover_matches_sdf(self):
        mass, sdf = self._flat_mass()
        self.assertAlmostEqual(mass, 2.80, delta=0.005)
        kf = float(re.search(r'<motorConstant>([0-9.e-]+)<', sdf).group(1))
        wmax = float(re.search(r'<maxRotVelocity>([0-9.]+)<', sdf).group(1))
        ch = re.search(r"<channel name='rotor1'>(.*?)</channel>", sdf, re.S).group(1)
        scale = float(re.search(r'<input_scaling>([0-9.]+)<', ch).group(1))
        zero = float(re.search(r'<zero_position_armed>([0-9.]+)<', ch).group(1))
        af = read(self.p['airframe'][1])
        hover = float(re.search(r'^param set-default MPC_THR_HOVER (\S+)', af, re.M).group(1))
        w = math.sqrt(mass * 9.81 / (4 * kf))
        self.assertAlmostEqual(hover, (w - zero) / scale, delta=0.01)
        self.assertAlmostEqual(4 * kf * wmax ** 2 / (mass * 9.81), 3.0, delta=0.05)  # T/W

    def test_sdf_sensor_poses_match_profile(self):
        rng, fm = self.pc['rangefinder'], self.pc['flow_sensor']['mount']
        for path in self.p['sdf']:
            t = read(path)
            rp = re.search(r'<name>tfmini_lidar</name>\s*<uri>model://mtf01p_range</uri>\s*<pose>([^<]+)</pose>',
                           t).group(1).split()
            self.assertEqual([float(v) for v in rp], [rng['mount_x'], rng['mount_y'], -rng['mount_offset'], 0, 0, 0])
            fp = re.search(r'<name>px4flow</name>\s*<uri>model://nidar_flow</uri>\s*<pose>([^<]+)</pose>',
                           t).group(1).split()
            self.assertEqual([float(v) for v in fp[:3]], [fm['x'], fm['y'], fm['z']])
            self.assertAlmostEqual(float(fp[5]), -math.pi / 2, places=6)

    def test_sdf_poses(self):
        for path in self.p['sdf']:
            t = read(path)
            pose = re.search(r'<link name="mid360_link">.*?<pose>([^<]+)</pose>', t, re.S).group(1).split()
            self.assertEqual([float(v) for v in pose[:3]], [0.033, 0.0, 0.186])
            self.assertAlmostEqual(float(pose[4]), math.radians(20), places=5)
            self.assertIn('<uri>model://f450</uri>', t)
            self.assertNotIn('x500::base_link', t)

    def test_default_files_untouched_by_profile(self):
        # the default-vehicle files still carry the x500 values
        self.assertIn('clearance_hard_m: 0.4', read(amc.GUARD_YAML))
        self.assertIn('param set-default EKF2_EV_POS_Z -0.16478', read(amc.AIRFRAME_MID360))

    def test_emit_profile_config(self):
        with tempfile.TemporaryDirectory() as d:
            out = os.path.join(d, 'm.yaml')
            self.assertEqual(subprocess.call([sys.executable, SCRIPT, '--emit-profile-config', NAME, out]), 0)
            m = yaml.safe_load(open(out))['nidar']
            self.assertEqual(m['vehicle']['model'], NAME)
            self.assertEqual(m['vehicle']['belly_clearance'], 0.155)
            self.assertEqual(subprocess.call([sys.executable, SCRIPT, '--emit-profile-config', 'x500_mid360',
                                              os.path.join(d, 'x.yaml')]), 2)
            self.assertFalse(os.path.exists(os.path.join(d, 'x.yaml')))


if __name__ == '__main__':
    unittest.main()
