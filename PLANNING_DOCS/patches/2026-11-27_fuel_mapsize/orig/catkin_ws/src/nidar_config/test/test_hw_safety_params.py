#!/usr/bin/env python3
"""Safety parameters of the real drone's generated PX4 file (PX4 1.16.2 meanings).

    python3 test_hw_safety_params.py
"""
import copy
import importlib.util
import os
import unittest

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location(
    'ahc', os.path.join(HERE, '..', 'scripts', 'apply_hardware_config.py'))
ahc = importlib.util.module_from_spec(spec)
spec.loader.exec_module(ahc)
HW = yaml.safe_load(open(ahc.HW_YAML))['hardware']
CFG = yaml.safe_load(open(ahc.amc.CONFIG))['nidar']


def params(hw=HW):
    return {n: v for n, v, _ in ahc.px4_params(hw, CFG)}


class SafetyParams(unittest.TestCase):
    def test_rc_loss_lands_in_every_mode(self):
        p = params()
        self.assertEqual(p['NAV_RCL_ACT'], 3)            # Land (no GPS: Return is useless)
        self.assertEqual(p['COM_RCL_EXCEPT'] & 0b100, 0)  # offboard bit clear: RC loss acts in OFFBOARD
        self.assertEqual(p['COM_RCL_EXCEPT'], 0)
        self.assertEqual(p['COM_OBL_RC_ACT'], 4)         # offboard link loss -> Land
        self.assertEqual(p['COM_OF_LOSS_T'], 1.0)

    def test_stick_takeover_in_auto_and_offboard(self):
        p = params()
        self.assertEqual(p['COM_RC_OVERRIDE'], 3)        # bit 0 auto, bit 1 offboard
        self.assertEqual(p['COM_RC_STICK_OV'], 30.0)

    def test_battery_6s3p_liion(self):
        p = params()
        self.assertEqual(p['BAT1_N_CELLS'], 6)
        self.assertEqual(p['BAT1_V_CHARGED'], 4.2)
        self.assertEqual(p['BAT1_V_EMPTY'], 3.3)
        self.assertEqual(p['BAT1_CAPACITY'], 10000.0)    # 6S2P: 2 x 5000 mAh (14 Nov)
        for n in ('BAT1_V_DIV', 'BAT1_A_PER_V', 'BAT1_R_INTERNAL'):
            self.assertNotIn(n, p)                        # by hand / online estimate
        self.assertEqual((p['BAT_LOW_THR'], p['BAT_CRIT_THR'], p['BAT_EMERGEN_THR']), (0.15, 0.07, 0.05))

    def test_tilt_kill_switch_geofence(self):
        p = params()
        self.assertEqual(p['MPC_TILTMAX_AIR'], 25.0)
        self.assertNotIn('MPC_TILTMAX_LND', p)           # default 12 deg kept
        self.assertEqual(p['RC_MAP_KILL_SW'], 5)
        self.assertEqual(p['GF_MAX_VER_DIST'], 2.2)
        self.assertEqual(p['GF_ACTION'], 5)              # Land mode
        self.assertEqual(p['GF_SOURCE'], 0)
        self.assertEqual(p['GF_PREDICT'], 0)
        self.assertGreater(p['GF_MAX_VER_DIST'], p['MIS_TAKEOFF_ALT'])

    def test_values_follow_hardware_yaml(self):
        hw = copy.deepcopy(HW)
        hw['px4'].update(tilt_max_air_deg=30.0, kill_switch_channel=7, geofence_max_height_m=2.5)
        hw['px4']['battery']['cells'] = 4
        p = params(hw)
        self.assertEqual((p['MPC_TILTMAX_AIR'], p['RC_MAP_KILL_SW'], p['GF_MAX_VER_DIST'], p['BAT1_N_CELLS']),
                         (30.0, 7, 2.5, 4))

    def test_validation(self):
        cfg = CFG

        def errs(**px4):
            hw = copy.deepcopy(HW)
            hw['px4'].update(px4)
            return ahc.validate(hw, cfg)[0]
        self.assertEqual(errs(), [])
        self.assertTrue(errs(geofence_max_height_m=1.6))
        self.assertEqual(errs(geofence_max_height_m=0), [])
        self.assertTrue(errs(tilt_max_air_deg=10))
        self.assertTrue(errs(kill_switch_channel=19))
        self.assertTrue(errs(battery={'cells': 6, 'v_charged': 4.2, 'v_empty': 4.3, 'capacity_mah': 15000}))

    def test_generated_file_current_and_header(self):
        txt = open(os.path.join(ahc.GEN_DIR, 'nidar_hw.params')).read()
        self.assertEqual(txt, ahc.params_text(ahc.px4_params(HW, CFG)))
        self.assertIn('PX4 v1.16.2', txt)
        self.assertNotIn('v1.14', txt)


if __name__ == '__main__':
    unittest.main()
