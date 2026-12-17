#!/usr/bin/env python3
"""Unit tests for the real-drone nodes' pure logic and the hardware config generator.

No ROS needed (rospy is stubbed when absent); pymavlink, when installed, is used as the
reference MAVLink implementation for the commander's hand-rolled COMMAND_ACK / COMMAND_LONG.

    python3 catkin_ws/src/nidar_hardware/test/test_hw_nodes.py
"""
import copy
import json
import os
import re
import struct
import sys
import types
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPTS = os.path.join(HERE, '..', 'scripts')
CONFIG_SCRIPTS = os.path.join(HERE, '..', '..', 'nidar_config', 'scripts')
sys.path.insert(0, SCRIPTS)
sys.path.insert(0, CONFIG_SCRIPTS)

try:
    import rospy  # noqa: F401
except ImportError:  # minimal stand-in: the modules only touch rospy inside their node classes
    rospy = types.ModuleType('rospy')

    class AnyMsg(object):
        _type, _md5sum, _full_text, _has_header = '*', '*', '', False

        def __init__(self, *args):
            self._buff = None

    rospy.AnyMsg = AnyMsg
    sys.modules['rospy'] = rospy
    for name in ('sensor_msgs', 'sensor_msgs.msg'):
        sys.modules.setdefault(name, types.ModuleType(name))
    sys.modules['sensor_msgs.msg'].Range = type('Range', (), {'INFRARED': 1})

import yaml  # noqa: E402

import apply_hardware_config as ahc  # noqa: E402
import livox_restamp as lr  # noqa: E402
import mission_commander as mc  # noqa: E402
import rangefinder_node as rf  # noqa: E402

try:
    os.environ.setdefault('MAVLINK20', '1')
    from pymavlink.dialects.v20 import common as mavlink2
    HAVE_PYMAVLINK = True
except ImportError:
    HAVE_PYMAVLINK = False


class LivoxRestampTest(unittest.TestCase):
    def test_stamp_round_trip(self):
        buf = bytearray(struct.pack('<III', 7, 1234, 500000000) + b'\x05\x00\x00\x00frame')
        self.assertAlmostEqual(lr.read_stamp(buf), 1234.5)
        lr.write_stamp(buf, 1791100000.25)
        self.assertAlmostEqual(lr.read_stamp(buf), 1791100000.25, places=6)
        self.assertEqual(struct.unpack_from('<I', buf, 0)[0], 7)   # seq untouched
        self.assertEqual(bytes(buf[12:]), b'\x05\x00\x00\x00frame')

    def test_unsynced_clock_is_shifted_by_min_delay(self):
        m = lr.ClockMapper(window_s=10.0)
        # LiDAR clock = time since power-on; ROS time ~1.79e9; transport delay 2..9 ms.
        for i, delay in enumerate((0.009, 0.004, 0.002, 0.006)):
            sensor_t = 100.0 + 0.005 * i
            m.observe(sensor_t, 1791100000.0 + 0.005 * i + delay)
        self.assertTrue(m.active)
        self.assertAlmostEqual(m.to_ros(100.0), 1791100000.002, places=6)

    def test_ptp_synced_clock_is_left_alone(self):
        m = lr.ClockMapper()
        m.observe(1791100000.000, 1791100000.003)
        self.assertFalse(m.active)
        self.assertEqual(m.to_ros(1791100000.5), 1791100000.5)

    def test_modes(self):
        m = lr.ClockMapper(mode='restamp')      # shifts even a synced clock (by its small delay)
        m.observe(1791100000.000, 1791100000.003)
        self.assertTrue(m.active)
        self.assertAlmostEqual(m.to_ros(1791100000.5), 1791100000.503, places=6)
        m = lr.ClockMapper(mode='none')         # ptp: never, even when far off
        m.observe(100.0, 1791100000.0)
        self.assertFalse(m.active)

    def test_monitor_only_flags_an_unsynced_clock(self):
        # time_sync none: nothing shifts the stamps, so a far-off sensor clock must be flagged.
        node = lr.LivoxRestamp.__new__(lr.LivoxRestamp)
        node.max_offset_s = 0.1
        node.clock = lr.ClockMapper(mode='none')
        self.assertIsNone(node.clock_ok())
        node.clock.observe(1791100000.000, 1791100000.003)
        self.assertTrue(node.clock_ok())
        node.clock = lr.ClockMapper(mode='none')
        node.clock.observe(100.0, 1791100000.0)
        self.assertFalse(node.clock_ok())
        node.clock = lr.ClockMapper(mode='restamp')     # shifted onto ROS time: fine
        node.clock.observe(100.0, 1791100000.0)
        self.assertTrue(node.clock_ok())

    def test_window_forgets_old_minimum(self):
        m = lr.ClockMapper(window_s=1.0)
        m.observe(0.0, 10.000)          # offset 10.000
        m.observe(5.0, 15.050)          # 5 s later the first sample left the window
        self.assertAlmostEqual(m.offset, 10.050)


class RangefinderTest(unittest.TestCase):
    @staticmethod
    def frame(dist_cm, strength):
        body = b'\x59\x59' + struct.pack('<HHH', dist_cm, strength, 2000)
        return body + bytes([sum(body) & 0xFF])

    def test_parse_with_garbage_and_split_frames(self):
        f1, f2 = self.frame(150, 900), self.frame(1203, 40)
        buf = bytearray(b'\x00\x59\x13' + f1 + f2[:4])
        self.assertEqual(rf.parse_frames(buf), [(1.5, 900)])
        buf.extend(f2[4:])
        self.assertEqual(rf.parse_frames(buf), [(12.03, 40)])
        self.assertEqual(len(buf), 0)

    def test_bad_checksum_resyncs(self):
        bad = bytearray(self.frame(150, 900))
        bad[8] ^= 0xFF
        buf = bad + self.frame(80, 500)
        self.assertEqual(rf.parse_frames(buf), [(0.8, 500)])

    def test_validity(self):
        self.assertTrue(rf.valid(1.5, 900, 0.1, 12.0, 100))
        self.assertFalse(rf.valid(1.5, 50, 0.1, 12.0, 100))      # weak return
        self.assertFalse(rf.valid(0.05, 900, 0.1, 12.0, 100))    # below range
        self.assertFalse(rf.valid(1.5, 65535, 0.1, 12.0, 100))   # saturation flag


class CommanderMavlinkTest(unittest.TestCase):
    @unittest.skipUnless(HAVE_PYMAVLINK, 'pymavlink not installed')
    def test_command_ack_parses_with_pymavlink(self):
        payload, crc = mc.encode_command_ack(31010, 0, 255, 190, sysid=1, compid=240, seq=7)
        frame = (bytes([0xFD, len(payload), 0, 0, 7, 1, 240]) + struct.pack('<I', 77)[:3]
                 + payload + struct.pack('<H', crc))
        mav = mavlink2.MAVLink(None)
        msg = mav.parse_char(frame)
        self.assertIsNotNone(msg)
        self.assertEqual(msg.get_type(), 'COMMAND_ACK')
        self.assertEqual((msg.command, msg.result, msg.target_system, msg.target_component),
                         (31010, 0, 255, 190))
        self.assertEqual((msg.get_srcSystem(), msg.get_srcComponent()), (1, 240))

    @unittest.skipUnless(HAVE_PYMAVLINK, 'pymavlink not installed')
    def test_command_long_from_ros_payload(self):
        mav = mavlink2.MAVLink(None, srcSystem=255, srcComponent=190)
        msg = mavlink2.MAVLink_command_long_message(1, 240, 31010, 0, 2.0, 0, 0, 0, 0, 0, 0)
        msg.pack(mav)
        payload = msg.get_payload()   # MAVLink 2: trailing zeros truncated
        self.assertLess(len(payload), 33)
        p64 = mc.payload64_from_bytes(payload)
        cmd = mc.decode_command_long(mc.payload_from_ros(p64, len(payload)))
        self.assertEqual((cmd['command'], cmd['target_system'], cmd['target_component']),
                         (31010, 1, 240))
        self.assertEqual(mc.ACTIONS[int(cmd['params'][0])], 'abort')

    def test_grid_label_matches_gcs(self):
        self.assertEqual(mc.grid_label(3, 2), 'C4')
        self.assertEqual(mc.grid_label(-1, 0), 'OFF')


class CommanderTakeoffTest(unittest.TestCase):
    def run_sequence(self, mode, offboard_ok=True):
        calls = []
        cmdr = object.__new__(mc.MissionCommander)
        cmdr.s = {'armed': True, 'mode': mode}
        cmdr.cfg = {'arm_attempts': 1, 'offboard_delay_s': 0.0}
        cmdr.busy = True
        cmdr.text = lambda *a, **k: None

        def set_mode(m):
            calls.append(m)
            return (offboard_ok or m != 'OFFBOARD'), m
        cmdr._set_mode = set_mode
        cmdr.CommandBool = lambda *a, **k: None
        stub = types.SimpleNamespace(sleep=lambda s: None, logwarn=lambda *a: None,
                                     logerr=lambda *a: None, ServiceProxy=lambda *a, **k: (lambda **kw: None))
        old = mc.rospy
        mc.rospy = stub
        try:
            cmdr._takeoff_sequence()
        finally:
            mc.rospy = old
        return calls

    def test_normal_sequence_reaches_offboard(self):
        self.assertEqual(self.run_sequence('AUTO.LOITER'), ['AUTO.TAKEOFF', 'OFFBOARD'])

    def test_pilot_takeover_requests_nothing_more(self):
        self.assertEqual(self.run_sequence('POSCTL'), ['AUTO.TAKEOFF'])

    def test_rejected_offboard_does_not_land_a_pilot(self):
        self.assertEqual(self.run_sequence('AUTO.TAKEOFF', offboard_ok=False),
                         ['AUTO.TAKEOFF', 'OFFBOARD', 'AUTO.LAND'])


class CommanderReadinessTest(unittest.TestCase):
    CFG = {'min_battery_pct': 60}

    def ready_state(self, now):
        seen = {k: now for k in ('fastlio', 'lidar', 'flow', 'localization', 'local_pose', 'range',
                                 'setpoint', 'mission')}
        return {'seen': seen, 'mavros_connected': True, 'armed': False, 'mission_phase': 'TAKEOFF',
                'localization_healthy': True, 'fuel_alive': True, 'on_pad': True,
                'battery_pct': 95.0, 'ev_ctrl': 11,
                'lidar': {'lidar_hz': 10.0, 'imu_hz': 200.0, 'restamping': True}}

    def test_ready(self):
        self.assertEqual(mc.readiness(100.0, self.ready_state(100.0), self.CFG), (True, ''))

    def test_each_gate(self):
        cases = [
            (lambda s: s.update(mavros_connected=False), 'MAVROS'),
            (lambda s: s.update(armed=True), 'armed'),
            (lambda s: s['lidar'].update(lidar_hz=0.0), 'Mid-360'),
            (lambda s: s['seen'].update(lidar=90.0), 'Mid-360'),
            (lambda s: s['seen'].update(range=90.0), 'rangefinder'),
            (lambda s: s['seen'].pop('fastlio'), 'FAST-LIO'),
            (lambda s: s.update(ev_ctrl=10), 'EKF2_EV_CTRL is 10'),
            (lambda s: s.update(ev_ctrl=None), 'EKF2_EV_CTRL is None'),
            (lambda s: s.update(localization_healthy=False), 'vision relay'),
            (lambda s: s['seen'].pop('local_pose'), 'local position'),
            (lambda s: s['seen'].pop('setpoint'), 'guard'),
            (lambda s: s['seen'].pop('mission'), 'mission tree not running'),
            (lambda s: s.update(mission_phase='LAND'), 'in LAND'),
            (lambda s: s.update(fuel_alive=False), 'FUEL'),
            (lambda s: s.update(on_pad=False), 'launch pad'),
            (lambda s: s.update(battery_pct=40.0), 'battery'),
        ]
        for mutate, needle in cases:
            s = copy.deepcopy(self.ready_state(100.0))
            mutate(s)
            ok, why = mc.readiness(100.0, s, self.CFG)
            self.assertFalse(ok, needle)
            self.assertIn(needle, why)

    def test_flow_does_not_block_on_the_pad(self):
        # PX4 sends no OPTICAL_FLOW_RAD while the sensor is below its range on the pad (SITL).
        s = self.ready_state(100.0)
        s['seen'].pop('flow')
        self.assertEqual(mc.readiness(100.0, s, self.CFG), (True, ''))

    def test_checklist_reports_every_failure(self):
        # The GCS checklist shows all of them, not only the first one readiness() stops at.
        s = self.ready_state(100.0)
        checks = mc.readiness_checks(100.0, s, self.CFG)
        self.assertEqual(len({c[0] for c in checks}), len(checks))
        self.assertTrue(all(c[2] for c in checks))
        s.update(mavros_connected=False, on_pad=False)
        failed = [c[0] for c in mc.readiness_checks(100.0, s, self.CFG) if not c[2]]
        self.assertEqual(failed, ['fcu', 'pad'])


class HardwareConfigTest(unittest.TestCase):
    def setUp(self):
        self.hw = yaml.safe_load(open(ahc.HW_YAML))['hardware']
        self.raw = yaml.safe_load(open(ahc.amc.CONFIG))['nidar']
        # the real drone's view: hardware.yaml vehicle_profile (airmouse_hw, 3 Dec 2026) merged
        self.cfg = ahc.hw_cfg(self.hw, self.raw)

    def errors(self, **changes):
        hw = copy.deepcopy(self.hw)
        for path, value in changes.items():
            d = hw
            keys = path.split('__')
            for k in keys[:-1]:
                d = d[k]
            d[keys[-1]] = value
        return ahc.validate(hw, self.cfg)[0]

    def test_repo_config_is_valid_and_generated_files_current(self):
        self.assertEqual(self.errors(), [])
        params = ahc.px4_params(self.hw, self.cfg)
        gen = lambda n: open(os.path.join(ahc.GEN_DIR, n)).read()  # noqa: E731
        self.assertEqual(gen('nidar_hw.params'), ahc.params_text(params))
        self.assertEqual(gen('extras.txt'), ahc.extras_text(self.hw))
        self.assertEqual(gen('MID360_config.json'), ahc.livox_text(self.hw))

    def test_lever_arms_match_the_validated_sitl_airframe(self):
        # Same derivation as the simulation: with NO vehicle profile the x500 values must equal the
        # SITL airframe's EKF2_EV/RNG/OF_POS_*. (The real drone's profile has its own lever arms.)
        if not os.path.exists(ahc.amc.AIRFRAME_MID360):
            self.skipTest('PX4 SITL tree not present (onboard image)')
        af = open(ahc.amc.AIRFRAME_MID360).read()
        hw = copy.deepcopy(self.hw)
        hw['vehicle_profile'] = ''
        p = {n: v for n, v, _ in ahc.px4_params(hw, self.raw)}
        for name in ('EKF2_EV_POS_X', 'EKF2_EV_POS_Y', 'EKF2_EV_POS_Z', 'EKF2_RNG_POS_Z',
                     'EKF2_OF_POS_X', 'EKF2_OF_POS_Y', 'EKF2_OF_POS_Z', 'EKF2_EV_CTRL', 'EKF2_HGT_REF',
                     'EKF2_RNG_CTRL', 'EKF2_OF_CTRL', 'EKF2_MAG_TYPE', 'EKF2_GPS_CTRL', 'EKF2_BARO_CTRL'):
            m = re.search(r'^param set-default %s\s+(-?[0-9.]+)' % name, af, re.M)
            self.assertIsNotNone(m, name)
            self.assertAlmostEqual(float(p[name]), float(m.group(1)), places=5, msg=name)

    def test_no_simulation_only_values(self):
        p = {n: v for n, v, _ in ahc.px4_params(self.hw, self.cfg)}
        for name in ('CBRK_IO_SAFETY', 'CBRK_SUPPLY_CHK', 'SIM_BAT_DRAIN', 'BAT_V_EMPTY'):
            self.assertNotIn(name, p)
        self.assertEqual(p['COM_RC_IN_MODE'], 0)       # RC is the safety pilot
        self.assertEqual(p['COM_OBL_RC_ACT'], 4)       # Jetson stack dies -> land
        self.assertGreater(p['BAT_CRIT_THR'], 0.0)
        self.assertEqual(p['EKF2_EV_CTRL'], 11)

    def test_time_sync_modes_and_hw_fastlio_config(self):
        self.assertEqual(self.errors(lidar__time_sync='none'), [])
        self.assertTrue(any('time_sync' in e for e in self.errors(lidar__time_sync='magic')))
        # The drone's FAST-LIO file only overlays publishers; the mount stays in the generated sim file.
        hw = yaml.safe_load(open(os.path.join(os.path.dirname(ahc.amc.FASTLIO_MID360_YAML), 'nidar_hw_mid360.yaml')))
        self.assertEqual(set(hw), {'publish'})

    def test_port_rules(self):
        # Wired 2026-12-03: TELEM1 MTF-01P, TELEM2 ESC telemetry, TELEM3 Jetson, no MAVLink radio.
        self.assertTrue(any('both on' in e for e in self.errors(flow__px4_port='TELEM3')))
        self.assertTrue(any('both on' in e for e in self.errors(fcu__radio_port='TELEM3')))
        # MAVLink needs a port with a baud parameter (TELEMn, GPS2 since 18 Nov); GPS1 has none here
        self.assertTrue(any('flow.px4_port' in e for e in self.errors(flow__px4_port='GPS1')))
        self.assertTrue(any('baud' in e for e in self.errors(fcu__jetson_baud=460800)))
        self.assertTrue(any('needs flow.type' in e for e in self.errors(flow__type='tflow')))
        tf = self.errors(flow__type='tflow', rangefinder__source='fcu', rangefinder__px4_port='GPS2')
        self.assertEqual(tf, [])
        self.assertTrue(any('rangefinder.px4_port' in e for e in self.errors(
            flow__type='tflow', rangefinder__source='fcu', rangefinder__px4_port='USB')))

    def test_mtf01p_params(self):
        p = {n: v for n, v, _ in ahc.px4_params(self.hw, self.cfg)}
        self.assertNotIn('MAV_0_CONFIG', p)        # 3 Dec: the RC receiver carries the telemetry, no MAVLink radio
        hw = copy.deepcopy(self.hw)
        hw['fcu']['radio_port'] = 'TELEM2'
        r = {n: v for n, v, _ in ahc.px4_params(hw, self.cfg)}
        self.assertEqual((r['MAV_0_CONFIG'], r['MAV_0_MODE'], r['SER_TEL2_BAUD']), (102, 0, 57600))  # a SiK radio
        self.assertEqual((p['MAV_1_CONFIG'], p['MAV_1_MODE'], p['SER_TEL3_BAUD']), (103, 2, 921600))  # Jetson
        self.assertEqual((p['MAV_2_CONFIG'], p['MAV_2_MODE'], p['SER_TEL1_BAUD'], p['MAV_2_FORWARD']),
                         (101, 0, 115200, 0))                                                    # MTF-01P
        self.assertNotIn('SENS_TFLOW_CFG', p)     # no ThoneFlow driver on the Agam's PX4 (3 Dec)
        self.assertEqual(p['SENS_TFMINI_CFG'], 0)
        self.assertEqual((p['EKF2_RNG_POS_X'], p['EKF2_RNG_POS_Y']), (p['EKF2_OF_POS_X'], p['EKF2_OF_POS_Y']))
        hw = copy.deepcopy(self.hw)
        hw['fcu']['jetson_device'] = '/dev/ttyS6'
        self.assertIn('mavlink stream -d /dev/ttyS6 -s DISTANCE_SENSOR -r 50', ahc.extras_text(hw))
        hw['fcu']['jetson_device'] = ''
        self.assertNotIn('mavlink stream', ahc.extras_text(hw))

    def test_network_rules(self):
        self.assertTrue(any('LiDAR subnet' in e for e in self.errors(lidar__lidar_ip='192.168.2.112')))
        self.assertTrue(any('on the LiDAR subnet' in e for e in self.errors(network__jetson_ip='192.168.1.60')))
        self.assertEqual(self.errors(network__jetson_ip='192.168.1.60', network__allow_lidar_subnet_wifi=True), [])
        self.assertTrue(any('camera subnet' in e for e in self.errors(network__jetson_ip='192.168.144.60')))

    def test_fuel_map_must_hold_the_box(self):
        # Since 27 Nov the map x/y come from the FUEL launch (apply_mission_config.py), not fuel_map.
        orig = ahc.fuel_map_launch
        try:
            ahc.fuel_map_launch = lambda: {'map_size_x': 4.0, 'map_size_y': 4.0, 'map_origin_x': -2.0, 'map_origin_y': -2.0}
            self.assertTrue(any('FUEL map' in e for e in self.errors()))
        finally:
            ahc.fuel_map_launch = orig
        self.assertEqual(self.errors(fuel_map={'x': 24.0, 'y': 24.0, 'z': 4.0}), [])   # x/y ignored

    def test_livox_schemas(self):
        # Both schemas, whichever model the repo config names (the flight unit is a Mid-360S).
        hw = copy.deepcopy(self.hw)
        hw['lidar']['model'] = 'mid360'
        c = json.loads(ahc.livox_text(hw))
        self.assertEqual(c['MID360']['host_net_info']['point_data_ip'], self.hw['lidar']['host_ip'])
        self.assertEqual(c['lidar_configs'][0]['ip'], self.hw['lidar']['lidar_ip'])
        hw['lidar']['model'] = 'mid360s'
        c = json.loads(ahc.livox_text(hw))
        self.assertEqual(c['Mid360s']['host_net_info'][0]['host_ip'], self.hw['lidar']['host_ip'])
        self.assertEqual(c['lidar_configs'][0]['extrinsic_parameter']['pitch'], 0.0)


if __name__ == '__main__':
    unittest.main()
