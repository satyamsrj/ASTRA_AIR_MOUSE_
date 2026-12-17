#!/usr/bin/env python3
"""Regenerate the real drone's derived files from hardware.yaml + mission_config.yaml.

    apply_hardware_config.py              run apply_mission_config.py, then write config/generated/
    apply_hardware_config.py --check      report what would change; exit 1 if anything would
    apply_hardware_config.py --verify-fc  read the load set (nidar_fc_load.params) back from the flight
                                          controller (MAVROS must be up); exit 1 on any mismatch

Writes into nidar_config/config/generated/ (guide = PLANNING_DOCS/jetson_orin_hardware_
implementation_guide_2026-10-23.md):
    nidar_hw.params      every PX4 parameter in QGroundControl's file format: the REFERENCE set,
                         never loaded as-is (it holds failsafe/RC/battery values the team owns)
    nidar_fc_load.params the FC load file = nidar_hw.params minus USER_MANAGED (also copied to the
                         repo's fc_params/). QGC -> Parameters -> Tools -> Load from file, reboot.
    extras.txt           the FC SD card's etc/extras.txt: DISTANCE_SENSOR at 50 Hz on the Jetson's
                         port (7.5)
    MID360_config.json   livox_ros_driver2 network config (8.3), from the vendored driver's own
                         template for the configured model, extrinsics zero

The lever arms come from the same numbers the simulation uses (mission_config.yaml), through the
same code: EKF2_EV_POS_* is apply_mission_config.mid360_body(), the point the SITL airframe gets.
Estimator choices are the validated SITL airframe's (1026_gazebo-classic_x500_mid360); its
simulation-only values (battery zeros, circuit breakers, RC off) never reach this file (guide 7.3).
"""
import argparse
import ipaddress
import json
import os
import re
import subprocess
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import apply_mission_config as amc  # noqa: E402

REPO = amc.REPO
CONFIG_DIR = os.path.join(REPO, 'catkin_ws', 'src', 'nidar_config', 'config')
HW_YAML = os.path.join(CONFIG_DIR, 'hardware.yaml')
GEN_DIR = os.path.join(CONFIG_DIR, 'generated')
LIVOX_TEMPLATES = os.path.join(REPO, 'catkin_ws', 'src', 'livox_ros_driver2', 'config')

# PX4 serial-port configuration values (SER_*/SENS_*_CFG enum).
PX4_PORTS = {'TELEM1': 101, 'TELEM2': 102, 'TELEM3': 103, 'TELEM4': 104, 'GPS1': 201, 'GPS2': 202}
# Ports a MAVLink instance can take, and each one's baud parameter.
MAV_BAUD = {'TELEM1': 'SER_TEL1_BAUD', 'TELEM2': 'SER_TEL2_BAUD', 'TELEM3': 'SER_TEL3_BAUD',
            'TELEM4': 'SER_TEL4_BAUD', 'GPS2': 'SER_GPS2_BAUD'}
FLOW_TYPES = ('mtf01p', 'tflow')
RANGE_SOURCES = ('mtf01p', 'fcu', 'serial')
# lidar.time_sync (livox_restamp.py): none = the driver publishes straight to /livox/{lidar,imu}.
TIME_SYNC_MODES = ('none', 'auto', 'restamp', 'ptp')
INT, REAL = 6, 9            # MAV_PARAM_TYPE_INT32, MAV_PARAM_TYPE_REAL32 (QGC file column 5)
# Safety values (PX4 1.16.2 parameter files), used when hardware.yaml predates the key:
GF_ACTION_LAND = 5          # GF_ACTION: 0 none, 1 warn, 2 hold, 3 return, 4 terminate, 5 land
COM_RCL_EXCEPT_NONE = 0     # bits: 0 mission, 1 hold, 2 offboard; 0 = RC loss acts in every mode
COM_RC_OVERRIDE_ALL = 3     # bits: 0 auto modes, 1 offboard
NAV_RCL_ACT_LAND = 3        # NAV_RCL_ACT: 1 hold, 2 return, 3 land, 5 terminate, 6 disarm
COM_OBL_RC_ACT_LAND = 4     # offboard loss: 0 position, 1 altitude, 2 stabilized, 3 return, 4 land

# FC load set (user rule, 11 Nov / 3 Dec 2026): the team sets these on the FC by hand and adjusts
# them as needed, so they are NOT in nidar_fc_load.params and --verify-fc (hw_bringup.sh's check)
# does not compare them. nidar_hw.params keeps them as the reference values only.
USER_MANAGED = {
    # failsafe and RC
    'NAV_RCL_ACT', 'COM_RCL_EXCEPT', 'COM_RC_IN_MODE', 'COM_RC_OVERRIDE', 'COM_RC_STICK_OV',
    'NAV_DLL_ACT', 'COM_OF_LOSS_T', 'COM_OBL_RC_ACT', 'RC_MAP_KILL_SW', 'CBRK_FLIGHTTERM',
    # battery
    'COM_LOW_BAT_ACT', 'BAT_LOW_THR', 'BAT_CRIT_THR', 'BAT_EMERGEN_THR',
    'BAT1_N_CELLS', 'BAT1_V_CHARGED', 'BAT1_V_EMPTY', 'BAT1_CAPACITY',
    # geofence (inert without a global origin)
    'GF_ACTION', 'GF_MAX_VER_DIST', 'GF_SOURCE', 'GF_PREDICT',
    # radio / ESC telemetry ports
    'MAV_0_CONFIG', 'MAV_0_MODE', 'MAV_0_FORWARD', 'DSHOT_TEL_CFG',
    # MTF-01P lens positions: not measured on the real frame yet
    'EKF2_OF_POS_X', 'EKF2_OF_POS_Y', 'EKF2_OF_POS_Z', 'EKF2_RNG_POS_X', 'EKF2_RNG_POS_Y', 'EKF2_RNG_POS_Z',
    # hover thrust: the FC keeps its own value until a hover log sets it (user, 3 Dec)
    'MPC_THR_HOVER',
}
FC_LOAD_COPY = os.path.join(REPO, 'fc_params', 'nidar_fc_load.params')   # written only if fc_params/ exists


def fc_load_params(hw, params):
    """The subset of px4_params() that is loaded on (and verified against) the FC."""
    skip = set(USER_MANAGED)
    radio = hw['fcu'].get('radio_port') or ''
    if radio in MAV_BAUD:
        skip.add(MAV_BAUD[radio])           # the radio port's baud goes with MAV_0
    return [p for p in params if p[0] not in skip]


def px4_params(hw, cfg):
    """[(name, value, type)] for the real FC, in the order of the guide's 7.4 tables."""
    fcu, px4, rf, flow = hw['fcu'], hw['px4'], hw['rangefinder'], hw['flow']
    fwd = 1 if fcu.get('mavlink_forwarding', True) else 0
    bx, by, bz = amc.mid360_body(cfg['lidar_mid360'])
    rng_down = float(cfg['rangefinder']['mount_offset'])
    fm = cfg['flow_sensor']['mount']
    flow_on = bool(cfg['flow_sensor'].get('enabled', True))
    radio, jetson = fcu.get('radio_port') or '', fcu['jetson_port']
    mtf = flow.get('type', 'tflow') == 'mtf01p'
    bat = px4.get('battery', {})
    p = []
    if radio:
        # links: MAV_0 radio (Normal); none when the RC receiver carries the telemetry
        p += [('MAV_0_CONFIG', PX4_PORTS[radio], INT), ('MAV_0_MODE', 0, INT),
              (MAV_BAUD[radio], int(fcu['radio_baud']), INT), ('MAV_0_FORWARD', fwd, INT)]
    p += [
        # MAV_1 Jetson (Onboard)
        ('MAV_1_CONFIG', PX4_PORTS[jetson], INT), ('MAV_1_MODE', 2, INT),
        (MAV_BAUD[jetson], int(fcu['jetson_baud']), INT), ('MAV_1_FORWARD', fwd, INT),
    ]
    esc_tel = fcu.get('esc_telemetry_port')
    if esc_tel:
        # DShot ESC telemetry: the driver sets the port's baud itself (no SER_*_BAUD).
        p.append(('DSHOT_TEL_CFG', PX4_PORTS[esc_tel], INT))
    if mtf:
        # MAV_2 the MTF-01P: Normal mode as MicoAir's PX4 guide; no forwarding, PX4 re-streams the
        # flow and range from its own topics, so the Jetson and the radio never see them twice.
        p += [('MAV_2_CONFIG', PX4_PORTS[flow['px4_port']], INT), ('MAV_2_MODE', 0, INT),
              (MAV_BAUD[flow['px4_port']], int(flow['baud']), INT), ('MAV_2_FORWARD', 0, INT)]
    p += [
        ('UXRCE_DDS_CFG', 0, INT),
        # sensors (0 = no serial driver: a driver on a port would take it from MAVLink)
        ('SENS_EN_PMW3901', 0, INT),
        ('SENS_FLOW_ROT', int(flow.get('rotation', 0)), INT), ('SYS_HAS_MAG', 0, INT),
    ]
    if not mtf:
        # ThoneFlow UART driver. Not with the MTF-01P (MAVLink): the Agam's PX4 1.16.2 build has no
        # ThoneFlow driver, so SENS_TFLOW_CFG does not exist there (3 Dec load: the one "missing").
        p.append(('SENS_TFLOW_CFG', PX4_PORTS[flow['px4_port']], INT))
    source = rf.get('source', 'fcu')
    if source == 'fcu':
        p.append(('SENS_TFMINI_CFG', PX4_PORTS[rf['px4_port']], INT))
    elif source == 'mtf01p':
        p.append(('SENS_TFMINI_CFG', 0, INT))
    p += [
        # estimator (as the SITL airframe)
        ('EKF2_EV_CTRL', 11, INT), ('EKF2_HGT_REF', 3, INT), ('EKF2_RNG_CTRL', 0, INT),
        ('EKF2_BARO_CTRL', 1, INT), ('EKF2_GPS_CTRL', 0, INT), ('EKF2_MAG_TYPE', 5, INT),
        ('EKF2_EV_DELAY', float(px4['ev_delay_ms']), REAL),
        ('EKF2_EVP_NOISE', 0.10, REAL), ('EKF2_EVV_NOISE', 0.05, REAL), ('EKF2_EVA_NOISE', 0.05, REAL),
        # FLU -> FRD: (x, -y, -z)
        ('EKF2_EV_POS_X', bx, REAL), ('EKF2_EV_POS_Y', round(-by, 5) + 0.0, REAL),
        ('EKF2_EV_POS_Z', round(-bz, 5) + 0.0, REAL),
        ('EKF2_RNG_POS_X', float(rf['mount']['x']), REAL),
        ('EKF2_RNG_POS_Y', round(-float(rf['mount']['y']), 5) + 0.0, REAL),
        ('EKF2_RNG_POS_Z', rng_down, REAL),
        # EKF2_MIN_RNG is PX4's expected reading ON THE GROUND, not the sensor minimum.
        ('EKF2_MIN_RNG', float(rf.get('ground_reading', rf['range_min'])), REAL),
        ('EKF2_OF_CTRL', 1 if flow_on else 0, INT),
        ('EKF2_OF_POS_X', float(fm['x']), REAL), ('EKF2_OF_POS_Y', round(-float(fm['y']), 5) + 0.0, REAL),
        ('EKF2_OF_POS_Z', round(-float(fm['z']), 5) + 0.0, REAL),
        # arming and flight
        ('COM_ARM_WO_GPS', 1, INT), ('COM_ARM_MAG_STR', 0, INT),
        ('MIS_TAKEOFF_ALT', float(px4['takeoff_alt']), REAL), ('NAV_MC_ALT_RAD', 0.2, REAL),
        ('MPC_THR_HOVER', float(px4['mpc_thr_hover']), REAL), ('MPC_USE_HTE', 1, INT),
        ('MPC_Z_VEL_MAX_UP', float(px4['max_climb_speed']), REAL),
        ('MPC_TKO_SPEED', float(px4['takeoff_speed']), REAL),
        ('MPC_LAND_SPEED', float(px4['land_speed']), REAL),
        ('MPC_XY_VEL_MAX', float(px4['max_xy_speed']), REAL),
        ('MC_YAWRATE_MAX', 60.0, REAL), ('MPC_YAWRAUTO_MAX', 60.0, REAL),
        # failsafes (indoor rules, no GPS: Return is useless, every loss lands in place)
        # RC loss lands in every mode, OFFBOARD included (COM_RCL_EXCEPT bit 2 clear), after
        # COM_RC_LOSS_T (PX4 default 0.5 s, left alone). Not triggered if RC was already lost when armed.
        ('COM_RC_IN_MODE', 0, INT), ('NAV_RCL_ACT', NAV_RCL_ACT_LAND, INT),
        ('COM_RCL_EXCEPT', COM_RCL_EXCEPT_NONE, INT),
        # Pilot takeover: sticks moved past COM_RC_STICK_OV % switch to Position mode, in auto modes
        # and in OFFBOARD.
        ('COM_RC_OVERRIDE', COM_RC_OVERRIDE_ALL, INT),
        ('COM_RC_STICK_OV', float(px4.get('rc_stick_override_pct', 30.0)), REAL),
        ('NAV_DLL_ACT', 0, INT), ('COM_OF_LOSS_T', 1.0, REAL), ('COM_OBL_RC_ACT', COM_OBL_RC_ACT_LAND, INT),
        ('COM_LOW_BAT_ACT', 2, INT),
        ('BAT_LOW_THR', float(px4['bat_low_thr']), REAL), ('BAT_CRIT_THR', float(px4['bat_crit_thr']), REAL),
        ('BAT_EMERGEN_THR', float(px4['bat_emergen_thr']), REAL),
        # battery, 6S3P Li-ion. BAT1_R_INTERNAL stays -1 (online estimate) and BAT1_SOURCE 0 (power
        # module); the divider and amps-per-volt are calibrated by hand.
        ('BAT1_N_CELLS', int(bat.get('cells', 6)), INT),
        ('BAT1_V_CHARGED', float(bat.get('v_charged', 4.2)), REAL),
        ('BAT1_V_EMPTY', float(bat.get('v_empty', 3.3)), REAL),
        ('BAT1_CAPACITY', float(bat.get('capacity_mah', 15000)), REAL),
        # limits
        ('MPC_TILTMAX_AIR', float(px4.get('tilt_max_air_deg', 25.0)), REAL),
        ('RC_MAP_KILL_SW', int(px4.get('kill_switch_channel', 5)), INT),
        # height geofence: Land above GF_MAX_VER_DIST over home. Needs a global position and home
        # altitude, i.e. a global origin sent to the EKF: inert on a no-GPS vehicle until then.
        ('GF_MAX_VER_DIST', float(px4.get('geofence_max_height_m', 2.2)), REAL),
        ('GF_ACTION', GF_ACTION_LAND, INT), ('GF_SOURCE', 0, INT), ('GF_PREDICT', 0, INT),
        ('CBRK_FLIGHTTERM', 0, INT),
        # logging: default (bit 0) + estimator replay (bit 1) + high rate (bit 4)
        ('SDLOG_PROFILE', 19, INT),
    ]
    return p


def params_text(params, load_file=False):
    lines = ['# Onboard parameters for Vehicle 1',
             '#',
             '# GENERATED by nidar_config/scripts/apply_hardware_config.py from hardware.yaml and',
             '# mission_config.yaml -- do not edit; edit those and re-run (guide 7.4).',
             '# PX4 v1.16.2. Set the airframe, calibrate sensors/RC/ESCs/power in QGroundControl',
             '# FIRST; this file does not set geometry, tuning gains or calibration.']
    if load_file:
        lines += ['# THE FILE LOADED ON THE FC (QGC: Parameters > Tools > Load from file, then reboot).',
                  '# Leaves out what the team sets by hand: failsafe, RC, battery, geofence, radio/ESC',
                  '# ports, MTF-01P lens positions, MPC_THR_HOVER (USER_MANAGED in the generator).']
    else:
        lines += ['# REFERENCE SET: never load as-is; the FC gets nidar_fc_load.params.']
    lines += ['#', '# Vehicle-Id\tComponent-Id\tName\tValue\tType']
    for name, value, typ in params:
        lines.append('1\t1\t%s\t%s\t%d' % (name, ('%d' % value) if typ == INT else repr(float(value)), typ))
    return '\n'.join(lines) + '\n'


def extras_text(hw):
    fcu = hw['fcu']
    head = ('# GENERATED by nidar_config/scripts/apply_hardware_config.py -- copy to the FC SD card as\n'
            '# etc/extras.txt and reboot (guide 7.5). %s (the Jetson) is in Onboard mode, which\n'
            '# streams DISTANCE_SENSOR at 10 Hz; the safety landing medians the range over 0.3 s.\n'
            % fcu['jetson_port'])
    if not fcu.get('jetson_device'):
        return head + ('# NO STREAM LINE: hardware.yaml fcu.jetson_device is empty. Read %s\'s device from\n'
                       '# `mavlink status` and re-run the generator.\n' % fcu['jetson_port'])
    return head + 'mavlink stream -d %s -s DISTANCE_SENSOR -r 50\n' % fcu['jetson_device']


def livox_text(hw):
    lidar = hw['lidar']
    model = lidar.get('model', 'mid360')
    name = {'mid360': 'MID360_config.json', 'mid360s': 'MID360s_config.json'}[model]
    c = json.load(open(os.path.join(LIVOX_TEMPLATES, name)))
    host = lidar['host_ip']
    key = 'MID360' if model == 'mid360' else 'Mid360s'
    hni = c[key]['host_net_info']
    if isinstance(hni, list):                     # Mid-360S schema: one entry per host interface
        for h in hni:
            h['host_ip'] = host
    else:
        for k in ('cmd_data_ip', 'push_msg_ip', 'point_data_ip', 'imu_data_ip'):
            hni[k] = host
    c['lidar_configs'][0]['ip'] = lidar['lidar_ip']
    # Extrinsics live in FAST-LIO's config only (guide 8.3).
    c['lidar_configs'][0]['extrinsic_parameter'] = {'roll': 0.0, 'pitch': 0.0, 'yaw': 0.0,
                                                    'x': 0, 'y': 0, 'z': 0}
    return json.dumps(c, indent=2) + '\n'


def fuel_box():
    txt = open(amc.FUEL_LAUNCH).read()
    v = {k: float(re.search(r'name="%s" value="(-?[0-9.]+)"' % k, txt).group(1))
         for k in ('box_min_x', 'box_max_x', 'box_min_y', 'box_max_y')}
    return v


def fuel_map_launch():
    txt = open(amc.FUEL_LAUNCH).read()
    v = {}
    for k in ('map_size_x', 'map_size_y', 'map_origin_x', 'map_origin_y'):
        v[k] = float(re.search(r'name="%s" default="([-0-9.a-z]+)"' % k, txt).group(1))
    for a in 'xy':   # NaN origin = upstream centred map
        if v['map_origin_' + a] != v['map_origin_' + a]:
            v['map_origin_' + a] = -v['map_size_' + a] / 2.0
    return v


def hw_cfg(hw, cfg):
    """mission_config (`nidar` dict) as the real drone sees it: hardware.yaml vehicle_profile (a
    nidar.vehicle_profiles entry, e.g. airmouse_hw measured from the final CAD) merged over it, or
    mission_config as it is when no profile is set (the x500 values, as before 3 Dec 2026)."""
    prof = hw.get('vehicle_profile') or ''
    if not prof:
        return cfg
    if prof not in (cfg.get('vehicle_profiles') or {}) or prof not in amc.VEHICLE_PROFILES:
        raise ValueError('hardware.yaml vehicle_profile %s is not a nidar.vehicle_profiles entry known to '
                         'apply_mission_config.py' % prof)
    return amc.profile_cfg(cfg, prof)


def validate(hw, cfg):
    errors, warnings = [], []
    want = hw.get('vehicle_profile') or 'x500_mid360'
    if cfg['vehicle']['model'] != want:
        errors.append('vehicle model is %s: the real drone is %s (hardware.yaml vehicle_profile)'
                      % (cfg['vehicle']['model'], want))
    fcu = hw['fcu']
    m = re.match(r'^(/dev/tty[A-Za-z]+[0-9]*):([0-9]+)$', str(fcu['url']))
    if m and 'ACM' not in m.group(1) and int(m.group(2)) != int(fcu['jetson_baud']):
        errors.append('fcu.url baud %s != fcu.jetson_baud %s' % (m.group(2), fcu['jetson_baud']))
    px4, bat = hw['px4'], hw['px4'].get('battery', {})
    gf = float(px4.get('geofence_max_height_m', 2.2))
    if gf < 0 or 0 < gf <= float(px4['takeoff_alt']) + 0.3:
        errors.append('px4.geofence_max_height_m %g: 0 (off) or above takeoff_alt %g + 0.3 m' % (gf, px4['takeoff_alt']))
    elif gf > 0:
        warnings.append('px4.geofence_max_height_m %g: PX4 checks it only with a global position and home '
                        'altitude; with no GPS that needs SET_GPS_GLOBAL_ORIGIN, so it is inert until sent' % gf)
    if not 20 <= float(px4.get('tilt_max_air_deg', 25.0)) <= 89:
        errors.append('px4.tilt_max_air_deg must be 20..89 (MPC_TILTMAX_AIR)')
    if int(px4.get('kill_switch_channel', 5)) not in range(0, 19):
        errors.append('px4.kill_switch_channel must be 0..18 (RC_MAP_KILL_SW)')
    if not 5 <= float(px4.get('rc_stick_override_pct', 30.0)) <= 80:
        errors.append('px4.rc_stick_override_pct must be 5..80 (COM_RC_STICK_OV)')
    if int(bat.get('cells', 6)) not in range(1, 17) or float(bat.get('capacity_mah', 15000)) <= 0 or \
            not 3.0 <= float(bat.get('v_empty', 3.3)) < float(bat.get('v_charged', 4.2)) <= 4.35:
        errors.append('px4.battery: cells 1..16, capacity > 0, 3.0 <= v_empty < v_charged <= 4.35')
    flow, rf = hw['flow'], hw['rangefinder']
    flow_type, source = flow.get('type', 'tflow'), rf.get('source', 'fcu')
    if flow_type not in FLOW_TYPES:
        errors.append('flow.type must be one of %s' % ', '.join(FLOW_TYPES))
    if source not in RANGE_SOURCES:
        errors.append('rangefinder.source must be one of %s' % ', '.join(RANGE_SOURCES))
    elif source == 'mtf01p' and flow_type != 'mtf01p':
        errors.append('rangefinder.source mtf01p needs flow.type mtf01p (the range comes from that unit)')
    # One device per FC port; MAVLink instances only on ports with a baud parameter (TELEMn, GPS2).
    ports = [('fcu.jetson_port', fcu.get('jetson_port'), True),
             ('flow.px4_port', flow.get('px4_port'), flow_type == 'mtf01p')]
    if fcu.get('radio_port'):   # "" = no MAVLink radio (the RC receiver carries the telemetry)
        ports.insert(0, ('fcu.radio_port', fcu.get('radio_port'), True))
    if fcu.get('esc_telemetry_port'):
        ports.append(('fcu.esc_telemetry_port', fcu.get('esc_telemetry_port'), False))
    if source == 'fcu':
        ports.append(('rangefinder.px4_port', rf.get('px4_port'), False))
    seen = {}
    for what, port, mavlink in ports:
        valid = MAV_BAUD if mavlink else PX4_PORTS
        if port not in valid:
            errors.append('%s %s: one of %s' % (what, port, ', '.join(sorted(valid))))
        elif port in seen:
            errors.append('%s and %s are both on %s' % (seen[port], what, port))
        else:
            seen[port] = what
    if not fcu.get('jetson_device'):
        warnings.append('fcu.jetson_device is empty: extras.txt has no 50 Hz DISTANCE_SENSOR line '
                        '(read %s\'s device from `mavlink status`)' % fcu.get('jetson_port'))
    if source == 'mtf01p':
        fm = cfg['flow_sensor']['mount']
        if abs(float(rf['mount']['x']) - float(fm['x'])) > 0.02 or \
                abs(float(rf['mount']['y']) - float(fm['y'])) > 0.02:
            warnings.append('rangefinder.mount and mission_config flow_sensor.mount differ by > 2 cm, '
                            'but the MTF-01P is one unit')
    try:
        host = ipaddress.ip_address(hw['lidar']['host_ip'])
        lidar = ipaddress.ip_address(hw['lidar']['lidar_ip'])
        jet = ipaddress.ip_address(hw['network']['jetson_ip'])
        lnet = ipaddress.ip_network('%s/24' % host, strict=False)
        if lidar not in lnet:
            errors.append('lidar.lidar_ip %s is not on the Jetson\'s LiDAR subnet %s' % (lidar, lnet))
        if jet in lnet:
            msg = 'network.jetson_ip %s is on the LiDAR subnet %s (guide 4)' % (jet, lnet)
            # 3 Dec 2026 (user): bench on the home Wi-Fi until the travel router. Works because eno1
            # carries the LiDAR as a /32 host route; never for the arena.
            if hw['network'].get('allow_lidar_subnet_wifi', False):
                warnings.append(msg + ': allowed for the bench (network.allow_lidar_subnet_wifi)')
            else:
                errors.append(msg)
        cam = re.match(r'^rtsp://([0-9.]+)', str(hw['camera'].get('source', '')))
        if cam and jet in ipaddress.ip_network('%s/24' % cam.group(1), strict=False):
            errors.append('network.jetson_ip %s is on the camera subnet (guide 4)' % jet)
    except ValueError as e:
        errors.append('bad IP address: %s' % e)
    if hw['lidar'].get('model', 'mid360') not in ('mid360', 'mid360s'):
        errors.append('lidar.model must be mid360 or mid360s')
    if hw['lidar'].get('time_sync', 'auto') not in TIME_SYNC_MODES:
        errors.append('lidar.time_sync must be one of %s' % ', '.join(TIME_SYNC_MODES))
    if hw['camera'].get('enabled', True):
        model = hw['perception']['model']
        path = model if model.startswith('/') else os.path.join(REPO, model)
        if not os.path.exists(path):
            errors.append('perception.model %s does not exist (nidar_hardware/scripts/export_detector.sh)'
                          % model)
        if float(hw['camera']['mount'].get('pitch', 0.0)) < 0:
            warnings.append('camera.mount.pitch %g < 0 looks UP (positive = lens down)'
                            % float(hw['camera']['mount']['pitch']))
    # The FUEL map x/y comes from the launch defaults (apply_mission_config.py: size + origin from the
    # arena and the pad); hw_bringup.sh passes only z. Check what will actually run.
    box, mp = fuel_box(), fuel_map_launch()
    if mp['map_origin_x'] > box['box_min_x'] - 0.5 or mp['map_origin_x'] + mp['map_size_x'] < box['box_max_x'] + 0.5 or \
            mp['map_origin_y'] > box['box_min_y'] - 0.5 or mp['map_origin_y'] + mp['map_size_y'] < box['box_max_y'] + 0.5:
        errors.append('FUEL map x %g..%g, y %g..%g does not hold the exploration box (x %g..%g, y %g..%g) + 0.5 m: '
                      'run apply_mission_config.py' % (mp['map_origin_x'], mp['map_origin_x'] + mp['map_size_x'],
                                                       mp['map_origin_y'], mp['map_origin_y'] + mp['map_size_y'],
                                                       box['box_min_x'], box['box_max_x'], box['box_min_y'],
                                                       box['box_max_y']))
    return errors, warnings


def write(path, text, check):
    old = open(path).read() if os.path.exists(path) else None
    name = os.path.relpath(path, REPO)
    if old == text:
        print('  [OK]   %s already matches' % name)
        return 0
    print('  %s %s' % ('[WOULD WRITE]' if check else '[WROTE]', name))
    if not check:
        os.makedirs(os.path.dirname(path), exist_ok=True)
        open(path, 'w').write(text)
    return 1


def verify_fc(params):
    """Compare the FC's parameters with the load set (nidar_fc_load.params) over MAVROS."""
    import rospy
    from mavros_msgs.srv import ParamGet, ParamPull
    rospy.init_node('verify_fc_params', anonymous=True, disable_signals=True)
    rospy.wait_for_service('/mavros/param/get', timeout=30.0)
    rospy.wait_for_service('/mavros/param/pull', timeout=30.0)
    get = rospy.ServiceProxy('/mavros/param/get', ParamGet)
    pull = rospy.ServiceProxy('/mavros/param/pull', ParamPull)
    # Wait for the WHOLE list: param/pull blocks while MAVROS is still receiving it. Over the
    # 921600 UART that takes far longer than over USB; checking as soon as one parameter had
    # arrived reported present parameters as "missing" (18 Nov, TELEM3 run).
    deadline = rospy.get_time() + 180.0
    while True:
        try:
            r = pull(force_pull=False)
            if r.success and r.param_received > 0:
                print('  MAVROS holds %d FC parameters' % r.param_received)
                break
        except rospy.ServiceException:
            pass
        if rospy.get_time() > deadline:
            print('  MAVROS has not received the full parameter list after 180 s')
            return 1
        rospy.sleep(2.0)
    if any(not get(param_id=n).success for n, _, _ in params):
        pull(force_pull=True)                   # a dropped PARAM_VALUE: fetch the list once more
        rospy.sleep(1.0)
    bad = 0
    for name, want, typ in params:
        if name == 'EKF2_EV_CTRL':
            continue    # a vision cut saves 10; relay_odometry.py restores 11, the commander checks it
        r = get(param_id=name)
        if not r.success:
            print('  %-18s missing on the FC (wrong firmware or driver not built in?)' % name)
            bad += 1
            continue
        got = r.value.integer if typ == INT else r.value.real
        if (typ == INT and int(got) != int(want)) or (typ == REAL and abs(float(got) - float(want)) > 1e-4):
            print('  %-18s FC %s, generated %s' % (name, got, want))
            bad += 1
    print('  %d of %d parameters differ from config/generated/nidar_fc_load.params '
          '(failsafe/RC/battery/geofence/radio are the team\'s and not compared)' % (bad, len(params)))
    return 1 if bad else 0


def main():
    ap = argparse.ArgumentParser()
    g = ap.add_mutually_exclusive_group()
    g.add_argument('--check', action='store_true', help='report what would change; write nothing')
    g.add_argument('--verify-fc', action='store_true', help='compare the FC (over MAVROS) with the file')
    args = ap.parse_args()

    hw = yaml.safe_load(open(HW_YAML))['hardware']
    try:
        cfg = hw_cfg(hw, yaml.safe_load(open(amc.CONFIG))['nidar'])
    except ValueError as e:
        print('ERROR: %s' % e)
        return 2
    if hw.get('vehicle_profile'):
        print('real drone: vehicle profile %s' % hw['vehicle_profile'])
    errors, warnings = validate(hw, cfg)
    for w in warnings:
        print('WARNING: %s' % w)
    if errors:
        for e in errors:
            print('ERROR: %s' % e)
        return 2
    params = px4_params(hw, cfg)
    load = fc_load_params(hw, params)
    if args.verify_fc:
        return verify_fc(load)

    print('== apply_mission_config.py%s' % (' --check' if args.check else ''))
    rc = subprocess.call([sys.executable, os.path.join(HERE, 'apply_mission_config.py')] +
                         (['--check'] if args.check else []))
    if rc not in (0, 1) or (rc and not args.check):
        print('apply_mission_config.py failed (%d)' % rc)
        return 2
    print('== hardware files')
    changed = rc
    changed += write(os.path.join(GEN_DIR, 'nidar_hw.params'), params_text(params), args.check)
    changed += write(os.path.join(GEN_DIR, 'nidar_fc_load.params'), params_text(load, True), args.check)
    if os.path.isdir(os.path.dirname(FC_LOAD_COPY)):
        changed += write(FC_LOAD_COPY, params_text(load, True), args.check)
    changed += write(os.path.join(GEN_DIR, 'extras.txt'), extras_text(hw), args.check)
    changed += write(os.path.join(GEN_DIR, 'MID360_config.json'), livox_text(hw), args.check)
    bx, by, bz = amc.mid360_body(cfg['lidar_mid360'])
    print('FAST-LIO body (Mid-360 IMU) in base_link FLU: %.4f %.4f %.4f -> EKF2_EV_POS %.4f %.4f %.4f'
          % (bx, by, bz, bx, -by, -bz))
    if args.check:
        return 1 if changed else 0
    if changed:
        print('If nidar_fc_load.params or extras.txt changed: load them on the FC and reboot it (guide 7.4, 7.5).')
    return 0


if __name__ == '__main__':
    sys.exit(main())
