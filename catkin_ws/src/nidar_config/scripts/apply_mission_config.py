#!/usr/bin/env python3
"""Render the derived config files from the central mission_config.yaml.

Three consumers in this stack cannot read the ROS parameter server: FAST-LIO reads its
own YAML by path, FUEL reads roslaunch <param> literals, and Gazebo reads static world
XML. This script pushes the relevant values from mission_config.yaml into those files.

It edits values IN PLACE with targeted substitutions rather than rewriting the files,
because those files carry a lot of hard-won explanatory comments that must survive.

Usage:
    rosrun nidar_config apply_mission_config.py            # apply
    rosrun nidar_config apply_mission_config.py --check    # report drift, change nothing
"""

import argparse
import copy
import math
import os
import re
import sys

import yaml

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..', '..'))
CONFIG = os.path.join(REPO, 'catkin_ws', 'src', 'nidar_config', 'config', 'mission_config.yaml')

# The file FAST-LIO actually loads, per nidar_slam/launch/nidar_mapping.launch:
#     <rosparam command="load" file="$(find nidar_slam)/config/fast_lio/nidar_sim.yaml" />
# This pointed at catkin_ws/src/FAST_LIO/config/velodyne.yaml until 2026-09-06, which is
# upstream's stock config and is loaded by nothing in this stack. Every regeneration since
# the sim config was introduced wrote blind / extrinsic_T / pcd_save_en into a file no node
# reads, so the generator reported success while the live values silently drifted: it was
# still carrying the iris-era extrinsic_T of [0, 0, 0.12] after the whole X500 migration.
FASTLIO_YAML = os.path.join(REPO, 'catkin_ws', 'src', 'nidar_slam', 'config', 'fast_lio', 'nidar_sim.yaml')
# Selected by scripts/setup_env.sh; see PX4_SIM_VERSION there.
PX4_TREE = 'PX4-Autopilot-v' + os.environ.get('PX4_SIM_VERSION', '1.16.2')
# The flight vehicle model. The lidar mount, its standoff mast and the sensor's range window
# are all generated into this file from nidar.lidar, so that raising the lidar cannot leave the
# mast floating in mid air or the FAST-LIO extrinsic pointing at the old height.
VEHICLE_SDF = os.path.join(REPO, 'simulation', PX4_TREE, 'Tools', 'simulation',
                           'gazebo-classic', 'sitl_gazebo-classic', 'models', 'x500_vlp16',
                           'x500_vlp16.sdf')

# x500 geometry the lidar mount is constrained by, measured from x500.sdf and its prop meshes.
# UPDATED 2026-09-06 for the shrunk airframe: hubs (+-0.174) -> (+-0.120) and the prop
# collision changed from a 0.2792 m box to a 0.100 m-radius cylinder disc.
PROP_COLL_TIP, PROP_COLL_TOP = 0.2697, 0.0625    # cylinder discs: hypot(.12,.12) + 0.100
PROP_VIS_TIP, PROP_VIS_TOP = 0.2546, 0.0694      # visual meshes: this is the binding pair
TAN15 = 0.2679491924311227                       # tan of the lidar's lowest ring, -15 deg
PLATE_TOP = 0.032                                # top of base_link_collision_0, where the mast foots
LIDAR_BODY_LEN = 0.0717                          # the sensor cylinder's own height

# x500_mid360 (vehicle.model): Livox Mid-360S with its built-in IMU as FAST-LIO's body.
MODELS = os.path.join(REPO, 'simulation', PX4_TREE, 'Tools', 'simulation',
                      'gazebo-classic', 'sitl_gazebo-classic', 'models')
MID360_SDF = os.path.join(MODELS, 'x500_mid360', 'x500_mid360.sdf')
FASTLIO_MID360_YAML = os.path.join(REPO, 'catkin_ws', 'src', 'nidar_slam', 'config', 'fast_lio',
                                   'nidar_sim_mid360.yaml')
MID360_URDF = os.path.join(REPO, 'catkin_ws', 'src', 'nidar_slam', 'config', 'x500_mid360.urdf')


def fuel_map_geometry(bmin_x, bmax_x, bmin_y, bmax_y, margin=1.0):
    """FUEL SDFMap x/y size and origin (camera_init) covering the exploration box AND the pad
    (camera_init origin, where the drone takes off), + `margin` on every side, rounded out to 0.5 m.
    27 Nov 2026: upstream centres the map on the pad; with the maze15 pad in the SW corner the
    fixed 36 x 16 m map ended 8 m east of the pad and the east of the maze was unmappable (scans
    "outside map", MAP FROZEN, coverage 68-79 %). Placing the map over the box also cuts the voxel
    count (maze15: ~17.5 x 17 m instead of 36 x 16), which matters on the Jetson."""
    import math as _m
    def span(lo, hi):
        lo = _m.floor((min(lo, 0.0) - margin) * 2.0) / 2.0
        hi = _m.ceil((max(hi, 0.0) + margin) * 2.0) / 2.0
        return hi - lo, lo
    sx, ox = span(bmin_x, bmax_x)
    sy, oy = span(bmin_y, bmax_y)
    return sx, sy, ox, oy


def fuel_virtual_ceil(max_candidate_z, inflation, res, margin_cells=2):
    """sdf_map/virtual_ceil_height (camera_init) whose inflated band stays clear of the viewpoints.

    SDFMap marks the layer ceil_id = floor((ceil - ground_height) / res) occupied every update and
    then inflates it like any obstacle, so cells down to ceil_id - inf_step are inflate-occupied,
    and FrontierFinder::sampleViewpoints rejects every sample there as "Coll". The shared 1.9 in
    algorithm.xml (with ground_height 0.3, (1.9 - 0.3) / 0.05 = 31.999... -> cell 31) reaches down
    to z 1.45, which is below the airmouse2_mid360 / airmouse_hw max_candidate_z 1.468: every
    frontier whose mean z is in the upper slab got no viewpoint, went dormant, and FUEL reported
    exploration complete at 40-72 % coverage (batches 17/18, 3-4 Dec 2026). The ceiling only
    limits where the planner may stand (traj_server pins z to z_cruise), so it is raised -- never
    lowered below the algorithm.xml value -- and placed mid-cell so floor() cannot slip a cell.
    Returns (value, base, ceil_idx, inflated_bottom_idx, candidate_idx, top_idx)."""
    txt = open(FUEL_XML).read()
    grab = lambda k: float(re.search(r'^\s*<param name="sdf_map/%s"\s+value="(-?[0-9.]+)"' % k,
                                     txt, re.M).group(1))
    ground, base = grab('ground_height'), grab('virtual_ceil_height')
    step = int(math.ceil(inflation / res - 1e-9))
    cand_idx = int(math.floor((max_candidate_z - ground) / res + 1e-9))
    base_idx = int(math.floor((base - ground) / res))          # what SDFMap computes today
    idx = max(base_idx, cand_idx + step + margin_cells + 1)
    size_z = float(re.search(r'<arg name="map_size_z" default="([0-9.]+)"', open(FUEL_LAUNCH).read()).group(1))
    top_idx = int(math.ceil(size_z / res - 1e-9)) - 1
    value = base if idx == base_idx else round(ground + (idx + 0.5) * res, 3)
    return value, base, idx, idx - step, cand_idx, top_idx


def mid360_mount(m3):
    """Pose of the Mid-360 housing on base_link: pitch about y (+ = nose down, 0 = upright, axis
    vertical) as a 3x3 rotation housing -> base_link, and the lowest elevation (deg, base_link) its
    rays reach toward the four props. The housing carries the built-in IMU, so the same rotation
    applies to the IMU."""
    p = math.radians(float(m3.get('mount_pitch_deg', 0.0)))
    R = [[math.cos(p), 0.0, math.sin(p)], [0.0, 1.0, 0.0], [-math.sin(p), 0.0, math.cos(p)]]
    el = math.radians(float(m3['el_min_deg']))
    low = 90.0
    for i in range(360):
        a = math.radians(i)
        d = (math.cos(el) * math.cos(a), math.cos(el) * math.sin(a), math.sin(el))
        b = [sum(R[r][c] * d[c] for c in range(3)) for r in range(3)]
        az = abs(math.degrees(math.atan2(b[1], b[0])))
        if 9.0 <= az <= 81.0 or 99.0 <= az <= 171.0:      # angular span of the X-frame prop discs
            low = min(low, math.degrees(math.atan2(b[2], math.hypot(b[0], b[1]))))
    return R, low


def rot(R, v):
    return [sum(R[r][c] * v[c] for c in range(3)) for r in range(3)]


def mid360_body(m3):
    """FAST-LIO's body (the Mid-360's built-in IMU) in base_link, FLU, metres: the optical origin
    (mount_x, mount_y, mount_height) plus the housing-frame IMU offset turned by the mount pitch.
    PX4's EKF2_EV_POS_* is this point in FRD (x, -y, -z); apply_hardware_config.py uses it too."""
    rio = rot(mid360_mount(m3)[0], [float(v) for v in m3['imu_offset']])
    return (round(float(m3.get('mount_x', 0.0)) + rio[0], 5),
            round(float(m3.get('mount_y', 0.0)) + rio[1], 5),
            round(float(m3['mount_height']) + rio[2], 5))


AIRFRAME_MID360 = os.path.join(REPO, 'simulation', PX4_TREE, 'ROMFS',
                               'px4fmu_common', 'init.d-posix', 'airframes',
                               '1026_gazebo-classic_x500_mid360')

# Alternate-LiDAR vehicles (2026-10-23, PLANNING_DOCS/lidar_switching_airy96_jt128_plan_2026-10-23.md):
# the sensor hangs upside down under the belly and its built-in IMU is FAST-LIO's body. Same
# derivation as the Mid-360, with the full mount rotation and the mount's x/y.
#   vehicle.model -> (config block, SDF link prefix, PX4 airframe)
ALT_LIDARS = {
    'x500_airy96': ('lidar_airy96', 'airy', '1027_gazebo-classic_x500_airy96'),
    'x500_jt128': ('lidar_jt128', 'jt128', '1028_gazebo-classic_x500_jt128'),
}
SKID_BOTTOM = -0.227        # x500 skid rails (z -0.2195, 15 mm thick): the ground when parked
PLATE_UNDERSIDE = -0.018    # x500 centre plate underside, where a belly standoff foots
PROP_DISC_BOTTOM = 0.05     # below the prop discs (collision 0.0575, visual meshes a little lower)
GROUND_MARGIN = 0.03        # housing above the ground when parked on a flat pad


def alt_paths(model):
    block, short, airframe = ALT_LIDARS[model]
    px4 = os.path.join(REPO, 'simulation', PX4_TREE)
    return dict(block=block, short=short,
                sdf=os.path.join(MODELS, model, model + '.sdf'),
                fastlio=os.path.join(REPO, 'catkin_ws', 'src', 'nidar_slam', 'config', 'fast_lio',
                                     'nidar_sim_%s.yaml' % model.split('_', 1)[1]),
                urdf=os.path.join(REPO, 'catkin_ws', 'src', 'nidar_slam', 'config', model + '.urdf'),
                airframe=os.path.join(px4, 'ROMFS', 'px4fmu_common', 'init.d-posix', 'airframes', airframe),
                # SITL reads the build's copy; PX4's ROMFS step only refreshes it on a rebuild.
                airframe_build=os.path.join(px4, 'build', 'px4_sitl_default', 'etc', 'init.d-posix',
                                            'airframes', airframe))


def matmul(A, B):
    return [[sum(A[r][k] * B[k][c] for k in range(3)) for c in range(3)] for r in range(3)]


def transpose(A):
    return [[A[c][r] for c in range(3)] for r in range(3)]


def alt_mount(m):
    """Rotation sensor -> base_link, Ry(pitch) * Rx(roll): SDF's roll-pitch order, so the link
    <pose> is just (roll, pitch, 0). Roll 180 = upside down; pitch + = nose down."""
    p = math.radians(float(m.get('mount_pitch_deg', 0.0)))
    r = math.radians(float(m.get('mount_roll_deg', 0.0)))
    Ry = [[math.cos(p), 0.0, math.sin(p)], [0.0, 1.0, 0.0], [-math.sin(p), 0.0, math.cos(p)]]
    Rx = [[1.0, 0.0, 0.0], [0.0, math.cos(r), -math.sin(r)], [0.0, math.sin(r), math.cos(r)]]
    return matmul(Ry, Rx)


def alt_window(m):
    """The sensor's elevation window (deg) as FUEL's tilted view model takes it: in the pitched
    frame, before the roll. Upside down, a direction's elevation changes sign, so [lo, hi] becomes
    [-hi, -lo] (perception_utils.cpp tests elevation after undoing the pitch only)."""
    lo, hi = float(m['el_min_deg']), float(m['el_max_deg'])
    return (-hi, -lo) if abs(float(m.get('mount_roll_deg', 0.0)) - 180.0) < 1e-6 else (lo, hi)


def rpy(M):
    """(roll, pitch, yaw) with M = Rz(yaw) Ry(pitch) Rx(roll), SDF/URDF order."""
    return (math.atan2(M[2][1], M[2][2]), math.asin(max(-1.0, min(1.0, -M[2][0]))),
            math.atan2(M[1][0], M[0][0]))


def alt_geometry(m):
    """Where the housing is, in base_link: the mounting-face centre and the lowest housing point.
    In the sensor's own frame (upright) the face is at z = -origin_above_base and the window end
    at body_height - origin_above_base; the rim is body_diameter/2 out."""
    R = alt_mount(m)
    t = [float(m.get('mount_x', 0.0)), float(m.get('mount_y', 0.0)), float(m['mount_height'])]
    oab, h, rad = float(m['origin_above_base']), float(m['body_height']), float(m['body_diameter']) / 2.0
    face = [t[i] + v for i, v in enumerate(rot(R, [0.0, 0.0, -oab]))]
    low = min(t[2] + rot(R, [rad * math.cos(a), rad * math.sin(a), z])[2]
              for z in (-oab, h - oab) for a in (math.radians(k * 15) for k in range(24)))
    return R, t, face, low

FUEL_XML = os.path.join(REPO, 'catkin_ws', 'src', 'fuel', 'fuel_planner',
                        'exploration_manager', 'launch', 'algorithm.xml')
FUEL_LAUNCH = os.path.join(REPO, 'catkin_ws', 'src', 'nidar_bringup', 'launch', 'nidar_fuel_upstream.launch')
GUARD_YAML = os.path.join(REPO, 'catkin_ws', 'src', 'nidar_config', 'config', 'flight_envelope_guard.yaml')
WORLD = os.path.join(REPO, 'catkin_ws', 'src', 'nidar_sim', 'worlds', 'nidar_competition.world')

# Vehicle profiles (2026-11-20, PLANNING_DOCS/patches/2026-11-20_f450/f450_notes.md): a second
# simulated airframe whose values are nidar.vehicle_profiles.<name> deep-merged over mission_config.
# Each profile is rendered into its OWN files (below), every run, so the default vehicle's files are
# never touched and a run picks the vehicle at launch time (VEHICLE=<name> test_takeoff.sh).
#   vehicle.model -> PX4 airframe file
VEHICLE_PROFILES = {
    'f450_mid360': '1029_gazebo-classic_f450_mid360',
    # 2026-11-25: AirMouse (PLANNING_DOCS/patches/2026-11-25_airmouse/airmouse_notes.md)
    'airmouse_mid360': '1046_gazebo-classic_airmouse_mid360',
    # 2026-12-03: the real AirMouse (Air_Mouse.STL), hardware only: None = no Gazebo model and no
    # SITL airframe; its FAST-LIO file, URDF, guard overlay and FUEL launch are generated as for any
    # profile (hardware.yaml vehicle_profile; hw_bringup.sh).
    'airmouse_hw': None,
    # 2026-12-03: the SIM twin of airmouse_hw (Air_Mouse.STL): same sensor poses, reach, margins and
    # guard config as airmouse_hw, plus the Gazebo model and SITL airframe 1047
    # (PLANNING_DOCS/patches/2026-12-03_airmouse2/README.md).
    'airmouse2_mid360': '1047_gazebo-classic_airmouse2_mid360',
}
PX4_OVERLAY = os.path.join(REPO, 'simulation', 'px4_1162_overlay')


def deep_merge(base, over):
    """Merge dict `over` into dict `base` in place (nested dicts merged, everything else replaced)."""
    for k, v in over.items():
        if isinstance(v, dict) and isinstance(base.get(k), dict):
            deep_merge(base[k], v)
        else:
            base[k] = copy.deepcopy(v)
    return base


ENTRY_SIDE = {'south': 'y_min', 'north': 'y_max', 'west': 'x_min', 'east': 'x_max'}


def guard_world_bounds(cfg):
    """2026-11-27 strike fix F2: the guard's world envelope (flight_envelope_guard.yaml world_x/y_*).

    guard.mission holds hand values. When the active arena lists `inner_bounds` (inner faces of its
    outer walls at flight height, measured on the mesh), they replace the hand values on every side
    except the entry wall's side (arena.entry.wall): there the envelope must keep reaching the door
    approach and the launch pad outside the arena, so the hand value stays (only widened, never
    tightened, by the arena face). Arenas without inner_bounds keep the hand values unchanged.
    Raises ValueError when the launch pad centre ends up outside the effective envelope (bounds
    minus guard.boundary_margin): take-off and landing would be rejected."""
    guard = cfg['guard']
    mi = guard['mission']
    arena = cfg['arenas'][cfg['arena']['active']]
    ib = arena.get('inner_bounds')
    out = {k: mi[k] for k in ('x_min', 'x_max', 'y_min', 'y_max')}
    if ib:
        keep = ENTRY_SIDE.get((arena.get('entry') or {}).get('wall'))
        # 2026-11-28: the faces are pulled in by guard.inner_bounds_inset_m (>= the prop-circle
        # radius) so that at the fence (bounds - boundary_margin) the props still clear the wall:
        # batch 6 run 7 (20261127_230533) struck the outer face with the fence at the bare face.
        inset = float(guard.get('inner_bounds_inset_m', 0.0))
        face = {k: (ib[k] + inset if k.endswith('_min') else ib[k] - inset) for k in ib}
        for k in out:
            if k != keep:
                out[k] = face[k]
            elif k.endswith('_min'):
                out[k] = min(mi[k], face[k])
            else:
                out[k] = max(mi[k], face[k])
    pad = cfg.get('launch_pad') or {}
    if pad.get('enabled', True) and 'center' in pad:
        m = guard['boundary_margin']
        px, py = pad['center']['x'], pad['center']['y']
        if not (out['x_min'] + m <= px <= out['x_max'] - m
                and out['y_min'] + m <= py <= out['y_max'] - m):
            raise ValueError('guard world envelope %s (margin %.2f) does not contain the launch pad '
                             'centre (%.3f, %.3f)' % (out, m, px, py))
    return out


def profile_cfg(cfg, name):
    """mission_config (the `nidar` dict) as the profile's vehicle sees it: profile merged over a
    copy, vehicle.model set to the profile name, and the derived clearance band filled in."""
    pc = deep_merge(copy.deepcopy(cfg), cfg['vehicle_profiles'][name])
    pc['vehicle']['model'] = name
    over = cfg['vehicle_profiles'][name].get('guard', {}).get('clearance', {})
    lo, hi = clearance_band(cfg, pc)
    if 'z_min_m' not in over:
        pc['guard']['clearance']['z_min_m'] = lo
    if 'z_max_m' not in over:
        pc['guard']['clearance']['z_max_m'] = hi
    return pc


def clearance_band(cfg, pc):
    """The guard's crop band is in the LiDAR body frame (FAST-LIO's IMU). Keep the default vehicle's
    band at the same height around base_link: z_profile = z_default + bz_default - bz_profile."""
    cl = cfg['guard']['clearance']
    bz0 = mid360_body(cfg['lidar_mid360'])[2]
    bz = mid360_body(pc['lidar_mid360'])[2]
    return (round(float(cl['z_min_m']) + bz0 - bz, 3), round(float(cl['z_max_m']) + bz0 - bz, 3))


def mid360_prop_margin(m3, veh):
    """Smallest horizontal gap (m) between a prop disc's rim and the Mid-360's lowest rays where
    they cross the prop-top plane: exact ray/disc test over the full azimuth, with the mount's
    x/y/height and pitch. Negative = the lowest rays cut the props."""
    R, _ = mid360_mount(m3)
    L = (float(m3.get('mount_x', 0.0)), float(m3.get('mount_y', 0.0)), float(m3['mount_height']))
    el = math.radians(float(m3['el_min_deg']))
    h, rp, zt = float(veh['prop_hub_xy']), float(veh['prop_radius']), float(veh['prop_top_z'])
    hubs = [(sx * h, sy * h) for sx in (1, -1) for sy in (1, -1)]
    worst = float('inf')
    for i in range(3600):
        a = math.radians(i / 10.0)
        b = rot(R, (math.cos(el) * math.cos(a), math.cos(el) * math.sin(a), math.sin(el)))
        if b[2] >= 0.0:
            continue
        t = (zt - L[2]) / b[2]
        x, y = L[0] + t * b[0], L[1] + t * b[1]
        worst = min(worst, min(math.hypot(x - hx, y - hy) for hx, hy in hubs) - rp)
    return worst


def profile_paths(name):
    px4 = os.path.join(REPO, 'simulation', PX4_TREE)
    af = VEHICLE_PROFILES[name]
    gz = os.path.join('Tools', 'simulation', 'gazebo-classic', 'sitl_gazebo-classic', 'models', name, name + '.sdf')
    sim = af is not None            # hardware-only profiles have no SDF / SITL airframe
    afr = os.path.join('ROMFS', 'px4fmu_common', 'init.d-posix', 'airframes', af) if sim else ''
    return dict(
        # the overlay holds the committed copy; setup.sh copies it into a fresh tree
        sdf=[os.path.join(px4, gz), os.path.join(PX4_OVERLAY, gz)] if sim else [],
        airframe=[os.path.join(px4, afr), os.path.join(PX4_OVERLAY, afr),
                  os.path.join(px4, 'build', 'px4_sitl_default', 'etc', 'init.d-posix', 'airframes', af)]
        if sim else [],
        fastlio=os.path.join(REPO, 'catkin_ws', 'src', 'nidar_slam', 'config', 'fast_lio', 'nidar_sim_%s.yaml' % name),
        urdf=os.path.join(REPO, 'catkin_ws', 'src', 'nidar_slam', 'config', name + '.urdf'),
        guard=os.path.join(REPO, 'catkin_ws', 'src', 'nidar_config', 'config',
                           'flight_envelope_guard_%s.yaml' % name),
        fuel_launch=os.path.join(REPO, 'catkin_ws', 'src', 'nidar_bringup', 'launch',
                                 'nidar_fuel_upstream_%s.launch' % name))


def validate(cfg):
    """Reject config values that mean something different from what they say.

    Every check here exists because the value was silently reinterpreted downstream and cost a
    debugging session. A comment would not have caught any of them.
    """
    errors, warnings = [], []
    planner = cfg['planner']

    # camera_search snap radii (29 Nov fix B): ascending, never above the service's own cap, and
    # min_clear_m is a floor the sweep must not undercut (the snap widens the SEARCH radius only).
    cs = cfg.get('camera_search') or {}
    rp = (cfg.get('return') or {}).get('planner') or {}
    radii = [float(r) for r in (cs.get('goal_snap_radii_m') or [])]
    cap = float(rp.get('max_goal_tolerance_m', 0.6))
    if radii != sorted(radii):
        errors.append('camera_search.goal_snap_radii_m %s must be ascending' % radii)
    if radii and max(radii) > min(float(cs.get('goal_snap_max_m', 1.5)), cap) + 1e-9:
        errors.append('camera_search.goal_snap_radii_m max %.2f exceeds goal_snap_max_m %.2f / '
                      'return.planner.max_goal_tolerance_m %.2f (the service would clamp it and '
                      'the retry would repeat the failing request)' % (
                          max(radii), float(cs.get('goal_snap_max_m', 1.5)), cap))
    if not 0.0 <= float(rp.get('corner_hold_accept_m', 0.8)) <= 1.0:
        errors.append('return.planner.corner_hold_accept_m %s must be 0..1.0 m' %
                      rp.get('corner_hold_accept_m'))
    if float(rp.get('corner_hold_accept_m', 0.8)) > 0.0 and float(rp.get('min_clear_m', 0.45)) < 0.45 - 1e-9:
        errors.append('return.planner.min_clear_m %.2f < 0.45 with corner_hold_accept_m on: the '
                      'held-corner check would accept closer segments' % float(rp['min_clear_m']))
    if float(rp.get('corner_dwell_s', 2.0)) < 1.0:
        errors.append('return.planner.corner_dwell_s %.1f < 1 s' % float(rp.get('corner_dwell_s', 2.0)))
    if float(rp.get('min_clear_m', 0.45)) < 0.45 - 1e-9:
        errors.append('return.planner.min_clear_m %.2f < 0.45: the camera sweep must not lower '
                      'plan_home clearance' % float(rp['min_clear_m']))

    # Mid-360 mount: the lowest ray must clear the prop tips (same rule as the VLP-16 mast).
    if cfg['vehicle']['model'] == 'x500_mid360':
        m3 = cfg['lidar_mid360']
        _, low = mid360_mount(m3)          # tilting the housing lowers the rays toward the front props
        need = PROP_VIS_TOP + PROP_VIS_TIP * math.tan(math.radians(-low))
        if float(m3['mount_height']) <= need:
            errors.append('lidar_mid360.mount_height %.3f puts the %.1f deg ray (pitch %g) into the '
                          'props (needs > %.4f)' % (float(m3['mount_height']), low,
                                                   float(m3.get('mount_pitch_deg', 0.0)), need))

    # Dwell revive (29 Nov fix C): bounded, and the revive window must close before the return
    # reserve so the 25 min cap (clock_limit_s - clock_return_margin_s) still wins.
    mb = cfg.get('mission_bt') or {}
    ms_cfg = cfg.get('mission') or {}
    if int(mb.get('dwell_revive_max', 0)) < 0 or int(mb.get('dwell_revive_max', 0)) > 5:
        errors.append('mission_bt.dwell_revive_max %s must be 0..5' % mb.get('dwell_revive_max'))
    if float(mb.get('dwell_revive_margin_s', 120.0)) < 0 or float(mb.get('dwell_revive_margin_s', 120.0)) > \
            float(ms_cfg.get('clock_limit_s', 1800.0)) - float(ms_cfg.get('clock_return_margin_s', 300.0)):
        errors.append('mission_bt.dwell_revive_margin_s out of range (0 .. return-reserve time)')
    if 'dwell_revive_coverage_pct' in mb and \
            float(mb['dwell_revive_coverage_pct']) > float(mb.get('complete_min_coverage_pct', 85.0)):
        errors.append('mission_bt.dwell_revive_coverage_pct %.1f above complete_min_coverage_pct '
                      '%.1f: a dwell would revive where FUEL "completed" already counts as done' % (
                          float(mb['dwell_revive_coverage_pct']),
                          float(mb.get('complete_min_coverage_pct', 85.0))))

    # Plateau revive (3 Dec coverage90 R2+R1): bounded, and the extension must end before the
    # return reserve so the clock-reserve return (the 25 min cap) still wins.
    ec = cfg.get('exploration_completion') or {}
    floor = float(ec.get('min_coverage_pct', 85.0))
    detect = float(mb.get('plateau_detect_pct', 85.0))
    if not 0.0 < detect <= floor:
        errors.append('mission_bt.plateau_detect_pct %.1f must be in (0, exploration_completion.'
                      'min_coverage_pct %.1f]' % (detect, floor))
    if not 0 <= int(mb.get('plateau_revive_max', 1)) <= 3:
        errors.append('mission_bt.plateau_revive_max %s must be 0..3' % mb.get('plateau_revive_max'))
    if not 0 <= int(mb.get('finish_revive_max', 2)) <= 3:
        errors.append('mission_bt.finish_revive_max %s must be 0..3' % mb.get('finish_revive_max'))
    if not 0.0 <= float(mb.get('finish_revive_coverage_pct', 90.0)) <= 100.0:
        errors.append('mission_bt.finish_revive_coverage_pct %s must be 0..100' %
                      mb.get('finish_revive_coverage_pct'))
    if float(mb.get('rearm_min_interval_s', 5.0)) > float(mb.get('complete_rearm_cooldown_s', 5.0)):
        errors.append('mission_bt.rearm_min_interval_s %s must be <= complete_rearm_cooldown_s %s '
                      '(a blocked re-arm falls through to a FUEL-completed return)' %
                      (mb.get('rearm_min_interval_s'), mb.get('complete_rearm_cooldown_s')))
    if float(mb.get('rearm_min_interval_s', 5.0)) < 0.0:
        errors.append('mission_bt.rearm_min_interval_s %s must be >= 0' %
                      mb.get('rearm_min_interval_s'))
    fb = float(mb.get('plateau_fallback_s', 90.0))
    cap = float(mb.get('plateau_extend_cap_s', 240.0))
    nostart = float(mb.get('plateau_extend_no_start_s', 1200.0))
    if fb < float(ec.get('plateau_window_s', 30.0)):
        errors.append('mission_bt.plateau_fallback_s %.0f under the plateau window %.0f s: the '
                      'fallback could never be seen' % (fb, float(ec.get('plateau_window_s', 30.0))))
    if cap < fb or cap > 600.0:
        errors.append('mission_bt.plateau_extend_cap_s %.0f must be plateau_fallback_s %.0f .. 600'
                      % (cap, fb))
    if nostart <= 0.0 or nostart + cap > float(ms_cfg.get('clock_limit_s', 1800.0)) - \
            float(ms_cfg.get('clock_return_margin_s', 300.0)):
        errors.append('mission_bt.plateau_extend_no_start_s %.0f + plateau_extend_cap_s %.0f '
                      'reaches the return reserve (%.0f s): the clock reserve must stay the hard '
                      'limit' % (nostart, cap, float(ms_cfg.get('clock_limit_s', 1800.0)) -
                                 float(ms_cfg.get('clock_return_margin_s', 300.0))))

    # Vehicle profile (own frame, own prop geometry): exact lowest-ray / prop-disc test, and the
    # rangefinder must read on the pad (the iris lost its height pin when it could not).
    if cfg['vehicle']['model'] in VEHICLE_PROFILES:
        veh, m3, rf = cfg['vehicle'], cfg['lidar_mid360'], cfg['rangefinder']
        gap = mid360_prop_margin(m3, veh)
        if gap <= 0.0:
            errors.append('%s: the Mid-360\'s lowest rays (pitch %g, mount z %.3f) cut the prop discs '
                          '(gap %.3f m)' % (veh['model'], float(m3.get('mount_pitch_deg', 0.0)),
                                            float(m3['mount_height']), gap))
        parked = float(veh['belly_clearance']) - float(rf['mount_offset'])
        if parked < float(rf['range_min']) + 0.02:
            errors.append('%s: the rangefinder is %.3f m above the ground when parked, under its '
                          'range_min %.3f + 0.02: no height on the pad'
                          % (veh['model'], parked, float(rf['range_min'])))

    # Alternate LiDAR under the belly: its highest ray toward the props must pass below them, the
    # housing must clear the ground when parked, and its standoff must hang from the plate.
    if cfg['vehicle']['model'] in ALT_LIDARS:
        block = ALT_LIDARS[cfg['vehicle']['model']][0]
        m = cfg[block]
        roll = float(m.get('mount_roll_deg', 0.0))
        if abs(roll) > 1e-6 and abs(roll - 180.0) > 1e-6:
            errors.append('%s.mount_roll_deg %g: only 0 (upright) or 180 (upside down) are modelled'
                          % (block, roll))
        R, t, face, low = alt_geometry(m)
        lo, hi = float(m['el_min_deg']), float(m['el_max_deg'])
        high = -90.0
        for i in range(360):
            for el in (math.radians(lo), math.radians(hi)):
                a = math.radians(i)
                b = rot(R, (math.cos(el) * math.cos(a), math.cos(el) * math.sin(a), math.sin(el)))
                az = abs(math.degrees(math.atan2(b[1], b[0])))
                if 9.0 <= az <= 81.0 or 99.0 <= az <= 171.0:      # the X-frame prop discs
                    high = max(high, math.degrees(math.atan2(b[2], math.hypot(b[0], b[1]))))
        reach = PROP_VIS_TIP + math.hypot(t[0], t[1])
        if t[2] + reach * math.tan(math.radians(high)) >= PROP_DISC_BOTTOM:
            errors.append('%s: the %.1f deg ray toward the props reaches z %.3f at r %.3f, into the '
                          'prop discs (bottom %.3f)' % (block, high, t[2] + reach * math.tan(math.radians(high)),
                                                       reach, PROP_DISC_BOTTOM))
        if low < SKID_BOTTOM + GROUND_MARGIN:
            errors.append('%s: the housing reaches z %.3f, %.0f mm above the ground when parked '
                          '(skids %.3f; needs %.0f mm)' % (block, low, (low - SKID_BOTTOM) * 1000,
                                                          SKID_BOTTOM, GROUND_MARGIN * 1000))
        if face[2] >= PLATE_UNDERSIDE:
            errors.append('%s: the mounting face (z %.3f) is not below the centre plate (%.3f)'
                          % (block, face[2], PLATE_UNDERSIDE))

    # SDFMap::clearAndInflateLocalMap does `inf_step = ceil(obstacles_inflation / resolution)`
    # and then inflates a full cube of +-inf_step cells, so any inflation that is not an exact
    # multiple of the map resolution is rounded UP to the next whole cell.
    # 2026-09-05: 0.42 with resolution 0.10 delivered 0.50 m (+19%), which sealed the only
    # corridor out of the arena entry pocket and deadlocked exploration for two sessions.
    res = float(planner['map_resolution'])
    infl = float(planner['obstacles_inflation'])
    steps = infl / res
    if abs(steps - round(steps)) > 1e-9:
        actual = math.ceil(steps) * res
        lo, hi = math.floor(steps) * res, math.ceil(steps) * res
        errors.append(
            'planner.obstacles_inflation %.3f is not a multiple of planner.map_resolution %.3f\n'
            '    -> FUEL will inflate by %.3f m (%d cells, %+.0f%% more than requested)\n'
            '    -> use %.2f (%d cells) or %.2f (%d cells) instead'
            % (infl, res, actual, math.ceil(steps), 100.0 * (actual - infl) / infl,
               lo, int(math.floor(steps)), hi, int(math.ceil(steps))))

    # The planner's ONLY notion of vehicle size is obstacles_inflation, and the vehicle does not
    # fly where the planner puts it -- FAST-LIO/EKF position error against Gazebo ground truth
    # measured 101 mm median / 212 mm p90 (ulog 12_23_19) and 160 / 314 mm (ulog 14_58_08).
    # So the inflation has to cover the airframe PLUS that error, not just the airframe.
    #
    # 2026-09-06: inflation was 0.400 against a 0.386 m collision radius -- a 14 mm margin
    # against a 101 mm error. The result was 50.8% of one flight with the propeller disc inside
    # a wall, the vehicle jammed in a 2 m strip for 226 s, coverage frozen for 406 s, and two
    # flights lost to prop strikes. This single assertion would have caught it before either.
    #
    # 2026-10-29: 0.08 was tried with a 0.35 m band and the vehicle struck a wall on its first
    # flight (20261029_115410, centre 0.23 m from the wall). Back to 0.10.
    MIN_CLEARANCE_MARGIN = 0.10          # the measured MEDIAN localisation error
    # A vehicle profile may state its own margin (2026-11-20, f450_mid360: user to confirm).
    MIN_CLEARANCE_MARGIN = float(cfg['vehicle'].get('min_inflation_margin', MIN_CLEARANCE_MARGIN))
    rad = float(cfg['vehicle']['collision_radius'])
    margin = infl - rad
    if margin < MIN_CLEARANCE_MARGIN - 1e-9:
        errors.append(
            'planner.obstacles_inflation %.4f leaves only %.0f mm over vehicle.collision_radius\n'
            '    %.4f, but measured localisation error is 101 mm median / 212 mm p90.\n'
            '    -> the planner will route the airframe into gaps it does not fit and the\n'
            '       propellers will strike walls; this is not a tuning issue, it is geometry\n'
            '    -> raise obstacles_inflation to at least %.2f, or shrink the vehicle.\n'
            '       NOTE arina_nidar DISCONNECTS above 0.45 inflation (0.6%% reachable at\n'
            '       0.50), so above that the answer must be a smaller vehicle.'
            % (infl, margin * 1000, rad, math.ceil((rad + MIN_CLEARANCE_MARGIN) * 100) / 100.0))

    # The lidar mount height is a hard geometric constraint, not a preference: below this the
    # -15 deg ring is cut by the propellers. Those returns are not merely lost - a blade sliced
    # at 200 Hz appears to FAST-LIO as a wall at 0.3 m that is there on one scan and gone on the
    # next, which is worse than a dropout. Checked against the prop VISUAL meshes, which reach
    # higher (z 0.0694) than the collision boxes (0.0604) and so bind first.
    lid = cfg['lidar']
    mount = float(lid['mount_height'])
    floor = max(PROP_VIS_TOP + PROP_VIS_TIP * TAN15, PROP_COLL_TOP + PROP_COLL_TIP * TAN15)
    if mount <= floor:
        errors.append(
            'lidar.mount_height %.4f is at or below the propeller floor %.4f\n'
            '    -> the -15 deg ring crosses the prop plane at r = %.3f m, inside the blade\n'
            '       sweep (r = 0.070 .. 0.270), so the lower rings are chopped by the blades\n'
            '    -> use at least %.3f' % (mount, floor, (mount - PROP_VIS_TOP) / TAN15,
                                          math.ceil(floor * 1000 + 5) / 1000.0))
    if mount - LIDAR_BODY_LEN / 2.0 <= PLATE_TOP:
        errors.append(
            'lidar.mount_height %.4f puts the sensor body into the centre plate (top %.3f)\n'
            '    -> the standoff mast would have negative length'
            % (mount, PLATE_TOP))

    # A blind radius below the sensor's own floor is not wrong, but it is not doing anything
    # either, and someone will later "fix" the wrong one of the two.
    if float(lid['blind']) < float(lid['min_range']):
        warnings.append(
            'lidar.blind %.3f is below lidar.min_range %.3f: the Gazebo sensor never returns\n'
            '    anything that close, so the blind radius has no effect. Harmless, but lower\n'
            '    min_range too if the intent was to see closer.'
            % (float(lid['blind']), float(lid['min_range'])))

    # THE ALTITUDE DATUM, checked across every file that carries a copy of it.
    # This exists because the rangefinder mount offset and the spawn height are each written
    # into four different files in three different languages, and on 2026-09-06 two of them
    # (FAST-LIO's hardcoded 0.05 / 0.1) were left at iris values through the whole X500
    # migration. Nothing failed loudly: FAST-LIO simply published Z 0.15 m high, which put
    # FUEL's replan start point above its own map ceiling and stalled the kinodynamic search on
    # 99.2% of attempts. The vehicle showed it as hovering for up to 125 s at a time.
    rf = cfg.get('rangefinder')
    # (a)-(c) compare against the VLP-16 vehicle's files; a profile writes its own (generate_profile).
    if rf is not None and cfg['vehicle']['model'] not in VEHICLE_PROFILES:
        off = float(rf['mount_offset'])
        # (a) the vehicle SDF's tfmini mount pose
        veh = VEHICLE_SDF
        if os.path.exists(veh):
            txt = open(veh).read()
            m = re.search(r'<uri>model://tfmini_lidar</uri>.*?<pose>([-0-9.eE ]+)</pose>',
                          txt, re.S)
            if m:
                sdf_z = -float(m.group(1).split()[2])
                if abs(sdf_z - off) > 1e-3:
                    errors.append(
                        'rangefinder.mount_offset %.4f disagrees with the tfmini mount in %s '
                        '(%.4f below base_link)\n'
                        '    -> FAST-LIO would convert range to altitude with the wrong offset'
                        % (off, os.path.basename(veh), sdf_z))
        # (b) PX4's EKF2_RNG_POS_Z in the airframe file
        af = os.path.join(REPO, 'simulation', PX4_TREE, 'ROMFS', 'px4fmu_common',
                          'init.d-posix', 'airframes', '1025_gazebo-classic_x500_vlp16')
        if os.path.exists(af):
            m = re.search(r'^param set-default EKF2_RNG_POS_Z\s+([0-9.]+)', open(af).read(), re.M)
            if m and abs(float(m.group(1)) - off) > 1e-3:
                errors.append(
                    'rangefinder.mount_offset %.4f disagrees with EKF2_RNG_POS_Z %.4f in the '
                    'airframe\n'
                    '    -> PX4 would place the sensor at the wrong point and the vehicle would\n'
                    '       over- or under-climb by exactly the difference'
                    % (off, float(m.group(1))))
        # (c) FAST-LIO's camera_init datum must be the spawn height, same as the guard's
        #     spawn_world_z and the world->map TF z, both of which are generated below.
        fl = FASTLIO_YAML
        if os.path.exists(fl):
            txt = open(fl).read()
            m = re.search(r'^\s*camera_init_world_z:\s*([0-9.]+)', txt, re.M)
            spawn = round(float(cfg['launch_pad']['thickness'])
                          + float(cfg['vehicle']['belly_clearance']), 3)
            if m and abs(float(m.group(1)) - spawn) > 1e-3:
                warnings.append(
                    'FAST-LIO camera_init_world_z %.3f != spawn height %.3f (will be regenerated)'
                    % (float(m.group(1)), spawn))

    # Both base_link and the LIDAR must sit inside the map slab, with real margin. Either one
    # falling outside is a silent, high-cost failure: the vehicle outside stalls A* entirely,
    # the lidar outside throws away most of every scan. Both have happened.
    _mount = float(lid['mount_height'])
    if cfg['vehicle']['model'] in ALT_LIDARS:      # under the belly: below base_link
        _mount = float(cfg[ALT_LIDARS[cfg['vehicle']['model']][0]]['mount_height'])
    if cfg['vehicle']['model'] in VEHICLE_PROFILES:
        _mount = float(cfg['lidar_mid360']['mount_height'])
    _cru = float(cfg['vehicle']['cruise_altitude_world']) - (
        float(cfg['launch_pad']['thickness']) + float(cfg['vehicle']['belly_clearance']))
    _c = _cru + _mount / 2.0
    _h = float(planner['box_z_halfspan'])
    for _what, _z in (('base_link', _cru), ('the lidar', _cru + _mount)):
        _m = min(_z - (_c - _h), (_c + _h) - _z)
        if _m < 0.05:
            errors.append(
                'map slab [%.3f, %.3f] leaves %s only %+.3f m of margin\n'
                '    -> %s'
                % (_c - _h, _c + _h, _what, _m,
                   'A* cannot expand from a start outside the box'
                   if _what == 'base_link' else
                   'most of every scan would be discarded before the map sees it'))

    # Return wall-hold escape (29 Nov fix F): the back-off may not be faster than 0.3 m/s and the
    # hold must be long enough not to fire on a normal corner dwell.
    mbe = cfg.get('mission_bt') or {}
    if float(mbe.get('stuck_escape_speed', 0.3)) > 0.3 + 1e-9:
        errors.append('mission_bt.stuck_escape_speed %.2f above the 0.3 m/s cap' %
                      float(mbe['stuck_escape_speed']))
    if float(mbe.get('stuck_hold_s', 8.0)) < 3.0:
        errors.append('mission_bt.stuck_hold_s %.1f < 3 s' % float(mbe['stuck_hold_s']))
    if not 0.1 <= float(mbe.get('stuck_disp_m', 0.4)) <= 1.0:
        errors.append('mission_bt.stuck_disp_m %s must be 0.1..1.0 m' % mbe.get('stuck_disp_m'))
    if float(mbe.get('stuck_avg_speed', 0.12)) > 0.2:
        errors.append('mission_bt.stuck_avg_speed %s above 0.2 m/s (would call slow flight stuck)'
                      % mbe.get('stuck_avg_speed'))
    if float(mbe.get('stuck_avg_s', 4.0)) < 1.0 or float(mbe.get('stuck_near_pad_m', 1.0)) < 0.5:
        errors.append('mission_bt.stuck_avg_s must be >= 1 s and stuck_near_pad_m >= 0.5 m')
    if not 0 <= int(mbe.get('stuck_escape_max', 4)) <= 8:
        errors.append('mission_bt.stuck_escape_max %s must be 0..8' % mbe.get('stuck_escape_max'))

    if float(mbe.get('return_extend_min_m', 0.5)) < 0.0:
        errors.append('mission_bt.return_extend_min_m %s must be >= 0' % mbe.get('return_extend_min_m'))
    if not 20.0 <= float(mbe.get('land_allow_s', 60.0)) <= 300.0:
        errors.append('mission_bt.land_allow_s %s must be 20..300 s (time for DESCEND + LAND before '
                      'the mission cap)' % mbe.get('land_allow_s'))
    if float(mbe.get('return_extend_s', 60.0)) < 0.0 or \
            float(mbe.get('return_extend_progress_m', 1.0)) <= 0.0:
        errors.append('mission_bt.return_extend_s must be >= 0 and return_extend_progress_m > 0')

    # Advisory, not an error: the fixed-altitude architecture (see
    # PLANNING_DOCS/fixed_altitude_2d_flight_architecture_2026-09-03.md) deliberately runs a
    # z box thinner than the inflation cube. Stated out loud so nobody rediscovers it as a bug.
    z_thick = 2.0 * float(planner['box_z_halfspan'])
    if z_thick < 2 * infl:
        warnings.append(
            'planner box_z span %.2f m is thinner than the inflation cube (2 x %.2f = %.2f m):\n'
            '    every obstacle blocks every z layer, so planning is effectively 2D with no\n'
            '    vertical escape from a lateral pinch. Intended for fixed-altitude flight.'
            % (z_thick, infl, 2 * infl))

    # Every XML file this stack loads, checked for well-formedness.
    # An XML comment may not contain "--". Twice on 2026-09-06 an explanatory comment written
    # into iris_vlp16_cam.sdf used " -- " as punctuation, which silently made the vehicle model
    # unparseable; Gazebo then spawned nothing and the visible symptom was
    # "MAVROS failed to connect to PX4", several layers away from the actual edit. Two seconds
    # of parsing here beats another ten-minute flight that dies at startup.
    import glob
    import xml.etree.ElementTree as ET
    xml_files = [FUEL_XML, FUEL_LAUNCH, WORLD]
    xml_files += glob.glob(os.path.join(REPO, 'catkin_ws', 'src', 'nidar_sim', 'models', '*', '*.sdf'))
    xml_files += glob.glob(os.path.join(
        REPO, 'simulation', PX4_TREE, 'Tools', 'simulation', 'gazebo-classic',
        'sitl_gazebo-classic', 'models', 'iris_vlp16_cam', '*.sdf'))
    # The vehicle this stack actually flies, plus the frame it includes. These are generated
    # into, so a malformed edit here is exactly the failure that once presented as
    # "MAVROS failed to connect to PX4".
    for name in ('x500', 'x500_vlp16') + tuple(ALT_LIDARS) + ('f450', 'airmouse') + tuple(VEHICLE_PROFILES):
        xml_files.append(os.path.join(
            REPO, 'simulation', PX4_TREE, 'Tools', 'simulation',
            'gazebo-classic', 'sitl_gazebo-classic', 'models', name, name + '.sdf'))
    for path in xml_files:
        if not os.path.exists(path):
            continue
        try:
            ET.parse(path)
        except ET.ParseError as exc:
            errors.append('%s is not well-formed XML: %s\n'
                          '    -> if the line is inside a comment, check for a "--"'
                          % (os.path.relpath(path, REPO), exc))

    # Frontier retirement (29 Nov fix D): the escalation can only lengthen the hold-down, and the
    # kino limits must be sane (>= 1, edge limit not above the general one).
    es = cfg.get('exploration_stall') or {}
    if float(es.get('retire_cooldown_max_s', 240.0)) < 60.0:
        errors.append('exploration_stall.retire_cooldown_max_s %.0f is below the 60 s flat cooldown '
                      '(frontier/retire_cooldown): it would SHORTEN the hold-down' %
                      float(es['retire_cooldown_max_s']))
    if int(es.get('kino_fail_limit', 4)) < 1 or int(es.get('kino_fail_edge_limit', 2)) < 1 or \
            int(es.get('kino_fail_edge_limit', 2)) > int(es.get('kino_fail_limit', 4)):
        errors.append('exploration_stall.kino_fail_limit / kino_fail_edge_limit must be >= 1 with '
                      'edge <= general')

    return errors, warnings


class Editor(object):
    """Applies regex value substitutions to a file and reports what changed."""

    def __init__(self, path):
        self.path = path
        self.name = os.path.relpath(path, REPO)
        self.missing = not os.path.exists(path)
        self.text = '' if self.missing else open(path).read()
        self.original = self.text
        self.changes = []

    def sub(self, pattern, new_value, label, flags=re.M):
        """Replace group(1) of `pattern` with new_value. Pattern must have exactly one group.

        Matched with re.M by default so that '^' anchors to a line start; several patterns rely
        on that to avoid matching a commented-out copy of the same key (algorithm.xml keeps
        old values around inside <!-- --> blocks).

        Pass flags=re.M | re.S for XML patterns that have to reach across lines from a
        containing element to the value inside it, e.g. from <link name="velodyne_link"> to
        its <pose>. DOTALL is opt-in rather than global precisely because the line-oriented
        patterns above depend on '.' NOT crossing lines.
        """
        m = re.search(pattern, self.text, flags)
        if not m:
            self.changes.append(('MISS', label, None, None))
            return
        old = m.group(1)
        if old.strip() == str(new_value).strip():
            return
        start, end = m.span(1)
        self.text = self.text[:start] + str(new_value) + self.text[end:]
        self.changes.append(('SET', label, old, new_value))

    def flush(self, check_only):
        if self.missing:
            print('  [SKIP] %s does not exist' % self.name)
            return 0
        applied = [c for c in self.changes if c[0] == 'SET']
        missed = [c for c in self.changes if c[0] == 'MISS']
        if not applied and not missed:
            print('  [OK]   %s already matches' % self.name)
            return 0
        print('  %s' % self.name)
        for _, label, old, new in applied:
            print('     %-34s %s -> %s' % (label, old, new))
        for _, label, _, _ in missed:
            print('     %-34s PATTERN NOT FOUND (file changed shape?)' % label)
        if not check_only and self.text != self.original:
            open(self.path, 'w').write(self.text)
        return len(applied)


class DerivedEditor(Editor):
    """Renders `path` from another file's text (a vehicle profile's copy of a default-vehicle file),
    so the copy never drifts from its source. Changes are judged against what is on disk."""

    def __init__(self, path, source_text):
        Editor.__init__(self, path)
        self.on_disk = None if self.missing else self.text
        self.missing = False
        self.text = source_text
        self.original = source_text

    def flush(self, check_only):
        missed = [c for c in self.changes if c[0] == 'MISS']
        if self.text == self.on_disk and not missed:
            print('  [OK]   %s already matches' % self.name)
            return 0
        print('  %s' % self.name)
        if self.on_disk is None:
            print('     %-34s (new file, rendered from its source)' % 'created')
        else:
            print('     %-34s %d line(s) differ from the rendered copy' % (
                're-rendered', sum(1 for a, b in zip(self.on_disk.splitlines(), self.text.splitlines())
                                   if a != b) + abs(len(self.on_disk.splitlines()) - len(self.text.splitlines()))))
        for _, label, _, _ in missed:
            print('     %-34s PATTERN NOT FOUND (file changed shape?)' % label)
        if not check_only:
            open(self.path, 'w').write(self.text)
        return 1


def generate_profile(cfg, name, check):
    """Render one vehicle profile into its own files. Mirrors the x500_mid360 path of main() with the
    profile's merged values; never opens a default-vehicle file for writing."""
    def num(v):
        return ('%g' % v) if isinstance(v, float) else str(v)

    def shifted(v, d):
        return v if d == 0 else round(v + d, 5)

    def mat(M):
        return ('%s, %s, %s,\n                  %s, %s, %s,\n                  %s, %s, %s'
                % tuple(num(round(M[r][c], 6) + 0.0) for r in range(3) for c in range(3)))

    pc = profile_cfg(cfg, name)
    paths = profile_paths(name)
    veh, m3, rng, pad = pc['vehicle'], pc['lidar_mid360'], pc['rangefinder'], pc['launch_pad']
    planner, guard, flight = pc['planner'], pc['guard'], pc['flight']
    R3, _ = mid360_mount(m3)
    pitch = math.radians(float(m3.get('mount_pitch_deg', 0.0)))
    rio = rot(R3, [float(v) for v in m3['imu_offset']])
    bx, by, bz = mid360_body(m3)
    lidar_mount = float(m3['mount_height'])
    mx, my = float(m3.get('mount_x', 0.0)), float(m3.get('mount_y', 0.0))
    spawn_z = round(pad['thickness'] + veh['belly_clearance'], 3)
    cruise_ci = round(float(veh['cruise_altitude_world']) - spawn_z, 3)
    zhalf, vhalf = float(planner['box_z_halfspan']), float(planner['viewpoint_z_halfband'])
    fm = pc['flow_sensor']['mount']
    rx, ry, roff = float(rng.get('mount_x', 0.0)), float(rng.get('mount_y', 0.0)), float(rng['mount_offset'])
    tag = 'GENERATED for vehicle %s by apply_mission_config.py (nidar.vehicle_profiles.%s)' % (name, name)
    total = 0
    print('  vehicle profile %s: odometry body at (%g, %g, %g) in base_link'
          % (name, bx, by, bz))

    # FAST-LIO: rendered from the default Mid-360 file (all tuning shared), mount values replaced.
    src = open(FASTLIO_MID360_YAML).read()
    e = DerivedEditor(paths['fastlio'], '# %s\n# from %s; do not edit, edit mission_config.yaml.\n%s'
                      % (tag, os.path.basename(FASTLIO_MID360_YAML), src))
    e.sub(r'^\s*blind:\s*([0-9.]+)', num(m3['blind']), 'preprocess.blind')
    e.sub(r'^\s*det_range:\s*([0-9.]+)', num(m3['det_range']), 'mapping.det_range')
    e.sub(r'extrinsic_T:\s*\[([^\]]*)\]',
          ' %s ' % ', '.join(num(round(-v, 5) + 0.0) for v in rio), 'mapping.extrinsic_T')
    e.sub(r'extrinsic_R:\s*\[([^\]]*)\]', mat(R3), 'mapping.extrinsic_R', re.M | re.S)
    e.sub(r'imu_to_body_R:\s*\[([^\]]*)\]', mat(R3), 'mapping.imu_to_body_R', re.M | re.S)
    e.sub(r'^\s*tfmini_mount_offset:\s*([0-9.]+)', num(round(roff + bz, 5)), 'mapping.tfmini_mount_offset')
    e.sub(r'^\s*camera_init_world_z:\s*([0-9.]+)', shifted(spawn_z, bz), 'mapping.camera_init_world_z')
    e.sub(r'^\s*tfmini_range_min:\s*([0-9.]+)', num(rng['range_min']), 'mapping.tfmini_range_min')
    e.sub(r'^\s*tfmini_range_max:\s*([0-9.]+)', num(rng['range_max']), 'mapping.tfmini_range_max')
    e.sub(r'^flow:\s*\n\s*enable:\s*(\w+)',
          'true' if pc.get('flow_sensor', {}).get('enabled', False) else 'false', 'flow.enable')
    total += e.flush(check)

    # Vehicle SDF (hand-written frame; these poses generated), tree and overlay copies.
    bottom = lidar_mount - float(m3['origin_above_bottom'])
    plate_top = float(veh.get('plate_top', PLATE_TOP))
    st_len = bottom - plate_top
    sc = plate_top + st_len / 2.0 - lidar_mount
    for path in paths['sdf']:
        e = Editor(path)
        e.sub(r'<link name="mid360_link">.*?<pose>([-0-9.eE ]+)</pose>',
              '%s %s %s 0 %s 0' % (num(mx), num(my), num(lidar_mount), num(round(pitch, 6))),
              'mid360_link pose', re.M | re.S)
        e.sub(r'<visual name="mid360_standoff_visual">\s*.*?<pose>([-0-9.eE ]+)</pose>',
              '%s 0 %s 0 %s 0' % (num(round(-math.sin(pitch) * sc, 6) + 0.0),
                                  num(round(math.cos(pitch) * sc, 6)), num(round(-pitch, 6) + 0.0)),
              'standoff pose', re.M | re.S)
        e.sub(r'<visual name="mid360_standoff_visual">.*?<length>([0-9.]+)</length>',
              num(round(st_len, 6)), 'standoff length', re.M | re.S)
        e.sub(r'<name>px4flow</name>\s*<uri>model://nidar_flow</uri>\s*<pose>([-0-9.eE ]+)</pose>',
              '%s %s %s 0 0 -1.5707963' % (num(float(fm['x'])), num(float(fm['y'])), num(float(fm['z']))),
              'px4flow (flow lens) pose', re.M | re.S)
        e.sub(r'<name>tfmini_lidar</name>\s*<uri>model://[a-z0-9_]+</uri>\s*<pose>([-0-9.eE ]+)</pose>',
              '%s %s %s 0 0 0' % (num(rx), num(ry), num(-roff)), 'rangefinder pose', re.M | re.S)
        total += e.flush(check)

    # URDF: rendered from the default Mid-360 URDF.
    src = open(MID360_URDF).read().replace('x500_mid360', name)
    first, rest = src.split('\n', 1)
    e = DerivedEditor(paths['urdf'], '%s\n<!-- %s; do not edit. -->\n%s' % (first, tag, rest))
    e.sub(r'name="body_to_base_link_joint".*?<origin xyz="([^"]*)"',
          '%s %s %s' % (num(-bx + 0.0), num(-by + 0.0), num(-bz + 0.0)), 'body->base_link', re.M | re.S)
    e.sub(r'name="livox_joint".*?<origin xyz="([^"]*)"',
          '%s %s %s' % (num(mx), num(my), num(lidar_mount)), 'base_link->livox_frame', re.M | re.S)
    e.sub(r'name="livox_joint".*?<origin xyz="[^"]*" rpy="([^"]*)"',
          '0 %s 0' % num(round(pitch, 6)), 'base_link->livox_frame rpy', re.M | re.S)
    total += e.flush(check)

    # PX4 airframe: EV lever arm (Mid-360 IMU), range beam origin and flow lens, body FRD.
    for path in paths['airframe']:
        e = Editor(path)
        for key, val in (('EKF2_EV_POS_X', bx), ('EKF2_EV_POS_Y', round(-by, 5) + 0.0),
                         ('EKF2_EV_POS_Z', round(-bz, 5)),
                         ('EKF2_RNG_POS_X', rx), ('EKF2_RNG_POS_Y', round(-ry, 5) + 0.0),
                         ('EKF2_RNG_POS_Z', roff),
                         ('EKF2_OF_POS_X', float(fm['x'])), ('EKF2_OF_POS_Y', round(-float(fm['y']), 5) + 0.0),
                         ('EKF2_OF_POS_Z', round(-float(fm['z']), 5) + 0.0)):
            e.sub(r'^param set-default %s (-?[0-9.]+)' % key, num(val), key)
        total += e.flush(check)

    # Guard overlay: only the vehicle-dependent keys, loaded on top of flight_envelope_guard.yaml.
    cl = guard['clearance']
    keys = sorted(set(cfg['vehicle_profiles'][name].get('guard', {}).get('clearance', {}))
                  | {'hard_m', 'z_min_m', 'z_max_m'})
    lines = ['# %s.' % tag,
             '# Loaded ON TOP of flight_envelope_guard.yaml when this vehicle flies (test_takeoff.sh,',
             '# nidar_mapping.launch, %s). Holds only the keys that differ.'
             % os.path.basename(paths['fuel_launch']),
             'flight_envelope_guard:',
             '  spawn_world_x: %s' % num(shifted(pad['center']['x'], -by)),
             '  spawn_world_y: %s' % num(shifted(pad['center']['y'], bx)),
             '  spawn_world_z: %s' % num(shifted(spawn_z, bz)),
             '  body_offset_in_base: [%s, %s, %s]' % (num(bx), num(by), num(bz))]
    for k in keys:
        v = cl[k]
        lines.append('  clearance_%s: %s' % (k, str(v).lower() if isinstance(v, bool) else num(v)))
    e = DerivedEditor(paths['guard'], '\n'.join(lines) + '\n')
    total += e.flush(check)

    # FUEL launch: rendered from nidar_fuel_upstream.launch; box, TF and z_cruise for this vehicle,
    # the guard overlay, and algorithm.xml's spawn-dependent values overridden after its include.
    m = guard['boundary_margin']
    ex = guard['explore']
    off = pad['center']['y'] + bx
    off_x = pad['center']['x'] - by
    slab_c = round(cruise_ci + lidar_mount / 2.0, 3)
    src = open(FUEL_LAUNCH).read()
    ceil_v, ceil_base, ceil_idx, ceil_bot, cand_idx, top_idx = fuel_virtual_ceil(
        round(cruise_ci + vhalf, 3), float(planner['obstacles_inflation']),
        float(planner['map_resolution']))
    if ceil_idx > top_idx:
        sys.exit('%s: FUEL virtual ceiling cell %d (%.3f m) is above the map top cell %d: raise '
                 'map_size_z in nidar_fuel_upstream.launch' % (name, ceil_idx, ceil_v, top_idx))
    load = '<rosparam command="load" file="$(find nidar_config)/config/flight_envelope_guard.yaml" />'
    if load in src:
        src = src.replace(load, load + '''
  <rosparam command="load" file="$(find nidar_config)/config/%s" />
  <!-- algorithm.xml values that depend on this vehicle's spawn height / size (later param wins) -->
  <param name="exploration_node/optimization/z_cruise" value="%s" type="double"/>
  <param name="exploration_node/frontier/min_candidate_z" value="%s" type="double"/>
  <param name="exploration_node/frontier/max_candidate_z" value="%s" type="double"/>
  <param name="exploration_node/sdf_map/obstacles_inflation" value="%s" type="double"/>
  <!-- virtual ceiling: its inflation ends at cell %d, viewpoints stand at most in cell %d
       (fuel_virtual_ceil in apply_mission_config.py; algorithm.xml has %s) -->
  <param name="exploration_node/sdf_map/virtual_ceil_height" value="%s" type="double"/>'''
                          % (os.path.basename(paths['guard']), num(round(cruise_ci, 3)),
                             num(round(cruise_ci - vhalf, 3)), num(round(cruise_ci + vhalf, 3)),
                             num(float(planner['obstacles_inflation'])),
                             ceil_bot, cand_idx, num(ceil_base), num(ceil_v))
                          # optional per-vehicle A* escape clearances (algorithm.xml astar/escape_*)
                          + ''.join('\n  <param name="exploration_node/astar/%s" value="%s" type="double"/>'
                                    % (k, num(float(planner['astar_' + k])))
                                    for k in ('escape_min_clearance', 'escape_max_clearance')
                                    if 'astar_' + k in planner))
    e = DerivedEditor(paths['fuel_launch'], '<!-- %s from %s; do not edit. -->\n%s'
                      % (tag, os.path.basename(FUEL_LAUNCH), src))
    if load not in src:
        e.changes.append(('MISS', 'guard yaml load (overlay hook)', None, None))
    e.sub(r'name="box_min_x"\s+value="(-?[0-9.]+)"', round(ex['y_min'] + m - off, 3), 'box_min_x (camera_init)')
    e.sub(r'name="box_max_x"\s+value="(-?[0-9.]+)"', round(ex['y_max'] - m - off, 3), 'box_max_x (camera_init)')
    e.sub(r'name="box_min_y"\s+value="(-?[0-9.]+)"', round(off_x - (ex['x_max'] - m), 3), 'box_min_y (camera_init)')
    e.sub(r'name="box_max_y"\s+value="(-?[0-9.]+)"', round(off_x - (ex['x_min'] + m), 3), 'box_max_y (camera_init)')
    msx, msy, mox, moy = fuel_map_geometry(ex['y_min'] + m - off, ex['y_max'] - m - off,
                                           off_x - (ex['x_max'] - m), off_x - (ex['x_min'] + m))
    e.sub(r'name="map_size_x"\s+default="([0-9.]+)"', msx, 'map_size_x (box + pad + 1 m)')
    e.sub(r'name="map_size_y"\s+default="([0-9.]+)"', msy, 'map_size_y (box + pad + 1 m)')
    e.sub(r'name="map_origin_x"\s+default="([-0-9.a-z]+)"', mox, 'map_origin_x (camera_init)')
    e.sub(r'name="map_origin_y"\s+default="([-0-9.a-z]+)"', moy, 'map_origin_y (camera_init)')
    e.sub(r'name="box_min_z"\s+value="([0-9.]+)"', round(slab_c - zhalf, 3), 'box_min_z (camera_init)')
    e.sub(r'name="box_max_z"\s+value="([0-9.]+)"', round(slab_c + zhalf, 3), 'box_max_z (camera_init)')
    e.sub(r'name="traj_server/z_cruise"\s+value="([0-9.]+)"', round(cruise_ci, 3), 'traj_server/z_cruise')
    e.sub(r'name="max_vel"\s+value="([0-9.]+)"', flight['max_vel'], 'max_vel')
    e.sub(r'name="max_acc"\s+value="([0-9.]+)"', flight['max_acc'], 'max_acc')
    e.sub(r'(?s)name="world_to_map_tf"\s*\n\s*args="([^"]*)"',
          '%s %s %s 1.5707963 0 0 world map' % (shifted(pad['center']['x'], -by),
                                                 shifted(pad['center']['y'], bx), shifted(spawn_z, bz)),
          'world_to_map_tf args')
    total += e.flush(check)
    return total


def emit_profile_config(name, out):
    """Write the merged mission config of vehicle `name` (for the launch scripts). Exit 2 = no such
    profile (the default vehicle), so a caller can test for one."""
    cfg = yaml.safe_load(open(CONFIG))['nidar']
    if name not in (cfg.get('vehicle_profiles') or {}):
        return 2
    pc = profile_cfg(cfg, name)
    with open(out, 'w') as f:
        f.write('# GENERATED by apply_mission_config.py --emit-profile-config %s: mission_config.yaml with\n'
                '# nidar.vehicle_profiles.%s merged over it. Do not edit.\n' % (name, name))
        yaml.safe_dump({'nidar': pc}, f, default_flow_style=False, sort_keys=False)
    return 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--check', action='store_true',
                    help='report what would change without writing')
    ap.add_argument('--emit-profile-config', nargs=2, metavar=('VEHICLE', 'OUT'),
                    help='write VEHICLE\'s merged mission config to OUT and exit (2 = no such profile)')
    args = ap.parse_args()
    if args.emit_profile_config:
        return emit_profile_config(*args.emit_profile_config)

    cfg = yaml.safe_load(open(CONFIG))['nidar']
    arena_key = cfg['arena']['active']
    arena = cfg['arenas'][arena_key]
    lidar = cfg['lidar']
    planner = cfg['planner']
    flight = cfg['flight']
    guard = cfg['guard']
    pad = cfg['launch_pad']

    print('mission_config.yaml -> derived files   (arena: %s)' % arena_key)
    print('%s' % ('-' * 66))

    errors, warnings = validate(cfg)
    # Vehicle profiles are validated too (their errors only; their notes repeat the default's).
    for name in sorted(cfg.get('vehicle_profiles') or {}):
        if name not in VEHICLE_PROFILES:
            errors.append('vehicle_profiles.%s: unknown vehicle (known: %s)'
                          % (name, ', '.join(sorted(VEHICLE_PROFILES))))
            continue
        errors += ['[profile %s] %s' % (name, m) for m in validate(profile_cfg(cfg, name))[0]]
    for w in warnings:
        print('  [NOTE] %s' % w)
    if errors:
        for e_msg in errors:
            print('  [FAIL] %s' % e_msg)
        print('%s' % ('-' * 66))
        print('Refusing to generate: the values above do not mean what they say downstream.')
        return 1

    total = 0

    # Which IMU is FAST-LIO's body. x500_vlp16 uses the flight-controller IMU, treated as AT
    # base_link (see nidar_sim.yaml), so the body offset is zero and everything below reduces to
    # the original derivation. x500_mid360 uses the Mid-360's built-in IMU: body = that IMU,
    # b = (bx, by, bz) in base_link (FLU). camera_init is planted at the body, so every datum that
    # says "where camera_init is" gains b (rotated by the spawn yaw of +90 deg into world:
    # world offset (-by, +bx, bz)).
    mid360 = cfg['vehicle']['model'] == 'x500_mid360'
    if mid360:
        m3 = cfg['lidar_mid360']
        io = [float(v) for v in m3['imu_offset']]
        lidar_mount = float(m3['mount_height'])
        # Optical origin off the FC's vertical, if the real frame cannot put it straight above
        # (optional; the simulation's sensor sits at x = y = 0).
        mx, my = float(m3.get('mount_x', 0.0)), float(m3.get('mount_y', 0.0))
        R3, _ = mid360_mount(m3)
        pitch = math.radians(float(m3.get('mount_pitch_deg', 0.0)))
        # IMU point in base_link: the housing origin plus the housing-frame offset, rotated.
        rio = rot(R3, io)
        bx, by, bz = mid360_body(m3)
        # FUEL's symmetric fallback (upright sensor): the binding downward half-angle.
        top_angle = round(math.radians(-float(m3['el_min_deg'])), 4)
    alt = alt_paths(cfg['vehicle']['model']) if cfg['vehicle']['model'] in ALT_LIDARS else None
    if alt:
        # Alternate LiDAR under the belly: as the Mid-360, with the mount's x/y and roll.
        m3 = cfg[alt['block']]
        io = [float(v) for v in m3['imu_offset']]
        lidar_mount = float(m3['mount_height'])
        R3, lidar_t, lidar_face, _ = alt_geometry(m3)
        rio = rot(R3, io)
        bx, by, bz = (round(lidar_t[0] + rio[0], 5), round(lidar_t[1] + rio[1], 5),
                      round(lidar_mount + rio[2], 5))
        # FUEL uses the tilted view model (alt_window); top_angle only draws its FOV marker.
        top_angle = round(math.radians(min(80.0, max(abs(v) for v in alt_window(m3)))), 4)
    elif not mid360:
        lidar_mount = float(lidar['mount_height'])
        bx = by = bz = 0.0
        top_angle = lidar['vertical_half_fov_rad']
    def shifted(v, d):
        # v + d, but untouched when d is 0 so the x500_vlp16 output stays byte-identical
        return v if d == 0 else round(v + d, 5)

    print('  vehicle %s: odometry body at (%g, %g, %g) in base_link'
          % (cfg['vehicle']['model'], bx, by, bz))

    # --- FAST-LIO -----------------------------------------------------------
    # camera_init z origin = the height base_link sits at when FAST-LIO initialises, which is
    # the spawn height. This is the SAME number already written into world_to_map_tf below.
    spawn_z = round(pad['thickness'] + cfg['vehicle']['belly_clearance'], 3)
    cruise_ci = round(float(cfg['vehicle']['cruise_altitude_world']) - spawn_z, 3)
    zhalf = float(planner['box_z_halfspan'])
    vhalf = float(planner['viewpoint_z_halfband'])

    # Format without trailing ".0" so re-running the generator is a no-op rather than
    # churning "0" into "0.0" on every invocation.
    def num(v):
        return ('%g' % v) if isinstance(v, float) else str(v)

    mount = float(lidar['mount_height'])
    rng = cfg['rangefinder']
    if mid360:
        e = Editor(FASTLIO_MID360_YAML)
        e.sub(r'^\s*blind:\s*([0-9.]+)', num(m3['blind']), 'preprocess.blind')
        e.sub(r'^\s*det_range:\s*([0-9.]+)', num(m3['det_range']), 'mapping.det_range')
        # FAST-LIO's body = the IMU point with base_link's axes (IMU samples are rotated by
        # imu_to_body_R = the housing's tilt). LiDAR origin in that body frame: -R*io; LiDAR axes
        # -> body: R. Upright (pitch 0) this is the plain factory extrinsic.
        def mat(M):
            return ('%s, %s, %s,\n                  %s, %s, %s,\n                  %s, %s, %s'
                    % tuple(num(round(M[r][c], 6) + 0.0) for r in range(3) for c in range(3)))
        e.sub(r'extrinsic_T:\s*\[([^\]]*)\]',
              ' %s ' % ', '.join(num(round(-v, 5) + 0.0) for v in rio), 'mapping.extrinsic_T')
        e.sub(r'extrinsic_R:\s*\[([^\]]*)\]', mat(R3), 'mapping.extrinsic_R', re.M | re.S)
        e.sub(r'imu_to_body_R:\s*\[([^\]]*)\]', mat(R3), 'mapping.imu_to_body_R', re.M | re.S)
        e.sub(r'^\s*tfmini_mount_offset:\s*([0-9.]+)', num(round(rng['mount_offset'] + bz, 5)),
              'mapping.tfmini_mount_offset')
        e.sub(r'^\s*camera_init_world_z:\s*([0-9.]+)', shifted(spawn_z, bz),
              'mapping.camera_init_world_z')
        e.sub(r'^\s*tfmini_range_min:\s*([0-9.]+)', num(rng['range_min']),
              'mapping.tfmini_range_min')
        e.sub(r'^\s*tfmini_range_max:\s*([0-9.]+)', num(rng['range_max']),
              'mapping.tfmini_range_max')
        # Optical-flow aid: on when the airframe's flow sensor is to be fused.
        e.sub(r'^flow:\s*\n\s*enable:\s*(\w+)',
              'true' if cfg.get('flow_sensor', {}).get('enabled', False) else 'false', 'flow.enable')
        total += e.flush(args.check)
    if alt:
        # As the Mid-360, with two differences. The IMU's own axes are rotated against the LiDAR's
        # (lidar_to_imu_R = M, v_imu = M v_lidar), so the samples need R3 * M^T to reach the body
        # axes while the points need R3. And the gyro may be in deg/s (imu_gyr_scale).
        def mat(M):
            return ('%s, %s, %s,\n                  %s, %s, %s,\n                  %s, %s, %s'
                    % tuple(num(round(M[r][c], 6) + 0.0) for r in range(3) for c in range(3)))
        Mli = [[float(v) for v in m3['lidar_to_imu_R'][3 * r:3 * r + 3]] for r in range(3)]
        e = Editor(alt['fastlio'])
        e.sub(r'^\s*scan_line:\s*([0-9]+)', int(m3['rings']), 'preprocess.scan_line')
        e.sub(r'^\s*blind:\s*([0-9.]+)', num(m3['blind']), 'preprocess.blind')
        e.sub(r'^\s*det_range:\s*([0-9.]+)', num(m3['det_range']), 'mapping.det_range')
        e.sub(r'^\s*imu_gyr_scale:\s*([0-9.eE-]+)', num(float(m3['gyro_scale'])), 'mapping.imu_gyr_scale')
        e.sub(r'extrinsic_T:\s*\[([^\]]*)\]',
              ' %s ' % ', '.join(num(round(-v, 5) + 0.0) for v in rio), 'mapping.extrinsic_T')
        e.sub(r'extrinsic_R:\s*\[([^\]]*)\]', mat(R3), 'mapping.extrinsic_R', re.M | re.S)
        e.sub(r'imu_to_body_R:\s*\[([^\]]*)\]', mat(matmul(R3, transpose(Mli))),
              'mapping.imu_to_body_R', re.M | re.S)
        e.sub(r'^\s*tfmini_mount_offset:\s*(-?[0-9.]+)', num(round(rng['mount_offset'] + bz, 5)),
              'mapping.tfmini_mount_offset')
        e.sub(r'^\s*camera_init_world_z:\s*([0-9.]+)', shifted(spawn_z, bz),
              'mapping.camera_init_world_z')
        e.sub(r'^\s*tfmini_range_min:\s*([0-9.]+)', num(rng['range_min']),
              'mapping.tfmini_range_min')
        e.sub(r'^\s*tfmini_range_max:\s*([0-9.]+)', num(rng['range_max']),
              'mapping.tfmini_range_max')
        e.sub(r'^flow:\s*\n\s*enable:\s*(\w+)',
              'true' if cfg.get('flow_sensor', {}).get('enabled', False) else 'false', 'flow.enable')
        total += e.flush(args.check)
    e = Editor(FASTLIO_YAML) if not (mid360 or alt) else None
    if e is not None:
        e.sub(r'^\s*blind:\s*([0-9.]+)', num(lidar['blind']), 'preprocess.blind')
        e.sub(r'^\s*scan_line:\s*([0-9]+)', lidar['beams'], 'preprocess.scan_line')
        e.sub(r'^\s*det_range:\s*([0-9.]+)', num(lidar['max_range']), 'mapping.det_range')
        e.sub(r'^\s*pcd_save_en:\s*(\w+)',
              'true' if lidar['pcd_save_en'] else 'false', 'pcd_save.pcd_save_en')
        # DERIVED, not configured: the extrinsic is the mount pose, by definition. Keeping a
        # second hand-maintained copy is what let the SDF say 0.20 while FAST-LIO said 0.12.
        e.sub(r'extrinsic_T:\s*\[([^\]]*)\]', ' 0, 0, %s' % num(mount), 'mapping.extrinsic_T')
        # The altitude datum. FAST-LIO publishes z = range + mount_offset - camera_init_world_z, so
        # these two decide what height the entire stack believes it is at.
        e.sub(r'^\s*tfmini_mount_offset:\s*([0-9.]+)', num(rng['mount_offset']),
              'mapping.tfmini_mount_offset')
        e.sub(r'^\s*camera_init_world_z:\s*([0-9.]+)', num(spawn_z),
              'mapping.camera_init_world_z')
        e.sub(r'^\s*tfmini_range_min:\s*([0-9.]+)', num(rng['range_min']),
              'mapping.tfmini_range_min')
        e.sub(r'^\s*tfmini_range_max:\s*([0-9.]+)', num(rng['range_max']),
              'mapping.tfmini_range_max')
        total += e.flush(args.check)

    # --- vehicle SDF: lidar mount, its standoff mast, and the sensor range window --------
    # The mast is what holds the lidar at mount_height. It runs from the top of the centre
    # plate to the bottom of the sensor body, so its length and centre both follow the mount:
    #     length = mount - LIDAR_BODY_LEN/2 - PLATE_TOP
    #     centre (body frame) = PLATE_TOP + length/2
    # and the <pose> it is written with is in velodyne_link's frame, hence centre - mount.
    # It is visual-only, deliberately: giving it mass and collision would move the CoM and add
    # contact geometry overlapping base_link, for no gain, since the mast sits at r = 0.008 and
    # is inside the sensor's own min_range so it can never be seen by the lidar anyway.
    if mid360:
        # Mid-360 link at the mount; the standoff (visual only) runs from the plate top to the
        # sensor's bottom face. URDF and PX4's EV lever arm come from the same b.
        bottom = lidar_mount - float(m3['origin_above_bottom'])
        st_len = bottom - PLATE_TOP
        e = Editor(MID360_SDF)
        e.sub(r'<link name="mid360_link">.*?<pose>([-0-9.eE ]+)</pose>',
              '%s %s %s 0 %s 0' % (num(mx), num(my), num(lidar_mount), num(round(pitch, 6))),
              'mid360_link pose', re.M | re.S)
        # The standoff is drawn in the (pitched) link frame; counter-rotate it so it stays vertical.
        sc = PLATE_TOP + st_len / 2.0 - lidar_mount
        e.sub(r'<visual name="mid360_standoff_visual">\s*.*?<pose>([-0-9.eE ]+)</pose>',
              '%s 0 %s 0 %s 0' % (num(round(-math.sin(pitch) * sc, 6) + 0.0),
                                  num(round(math.cos(pitch) * sc, 6)), num(round(-pitch, 6) + 0.0)),
              'standoff pose', re.M | re.S)
        e.sub(r'<visual name="mid360_standoff_visual">.*?<length>([0-9.]+)</length>',
              num(round(st_len, 6)), 'standoff length', re.M | re.S)
        # Downward optical-flow lens, base_link frame; flow_velocity.py takes its lever arm from
        # the same nidar.flow_sensor.mount at runtime. Yaw -90 deg is the sensor's alignment, not
        # a choice: PX4's px4flow model reports in axes turned +90 deg from its link, measured
        # against Gazebo truth (flow = Rz(-90) * v, scale 1.00, 0.04 m/s rms). Turned back here,
        # PX4 gets body-axis flow with SENS_FLOW_ROT at its default 0, as a correctly mounted real
        # sensor does (the real drone sets SENS_FLOW_ROT for its own mounting).
        fm = cfg.get('flow_sensor', {}).get('mount', {'x': 0.0, 'y': 0.0, 'z': 0.0})
        e.sub(r'<name>px4flow</name>\s*<uri>model://nidar_flow</uri>\s*<pose>([-0-9.eE ]+)</pose>',
              '%s %s %s 0 0 -1.5707963' % (num(float(fm['x'])), num(float(fm['y'])), num(float(fm['z']))),
              'px4flow (flow lens) pose', re.M | re.S)
        total += e.flush(args.check)
        e = Editor(MID360_URDF)
        e.sub(r'name="body_to_base_link_joint".*?<origin xyz="([^"]*)"',
              '%s %s %s' % (num(-bx), num(-by), num(-bz)), 'body->base_link', re.M | re.S)
        e.sub(r'name="livox_joint".*?<origin xyz="([^"]*)"',
              '%s %s %s' % (num(mx), num(my), num(lidar_mount)), 'base_link->livox_frame', re.M | re.S)
        e.sub(r'name="livox_joint".*?<origin xyz="[^"]*" rpy="([^"]*)"',
              '0 %s 0' % num(round(pitch, 6)), 'base_link->livox_frame rpy', re.M | re.S)
        total += e.flush(args.check)
        # PX4: vision pose is the IMU's; EKF2_EV_POS_* is that point in body FRD.
        e = Editor(AIRFRAME_MID360)
        e.sub(r'^param set-default EKF2_EV_POS_X (-?[0-9.]+)', num(bx), 'EKF2_EV_POS_X')
        e.sub(r'^param set-default EKF2_EV_POS_Y (-?[0-9.]+)', num(round(-by, 5)), 'EKF2_EV_POS_Y')
        e.sub(r'^param set-default EKF2_EV_POS_Z (-?[0-9.]+)', num(round(-bz, 5)), 'EKF2_EV_POS_Z')
        total += e.flush(args.check)

    if alt:
        # Sensor link at the mount, (roll, pitch) = alt_mount's order. The standoff (visual only)
        # runs straight down from the plate underside to the mounting face; drawn in the link frame,
        # so its centre is R3^T (c - t) and its axis turned by R3^T to stay vertical.
        s = alt['short']
        roll, pitch = (math.radians(float(m3.get('mount_roll_deg', 0.0))),
                       math.radians(float(m3.get('mount_pitch_deg', 0.0))))
        st_len = PLATE_UNDERSIDE - lidar_face[2]
        c = [lidar_face[0], lidar_face[1], (PLATE_UNDERSIDE + lidar_face[2]) / 2.0]
        RT = transpose(R3)
        cl = rot(RT, [c[i] - lidar_t[i] for i in range(3)])
        e = Editor(alt['sdf'])
        e.sub(r'<link name="%s_link">.*?<pose>([-0-9.eE ]+)</pose>' % s,
              '%s %s %s %s %s 0' % (num(lidar_t[0]), num(lidar_t[1]), num(lidar_mount),
                                    num(round(roll, 6)), num(round(pitch, 6) + 0.0)),
              '%s_link pose' % s, re.M | re.S)
        e.sub(r'<visual name="%s_standoff_visual">\s*.*?<pose>([-0-9.eE ]+)</pose>' % s,
              ' '.join(num(round(v, 6) + 0.0) for v in cl + list(rpy(RT))), 'standoff pose', re.M | re.S)
        e.sub(r'<visual name="%s_standoff_visual">.*?<length>([0-9.]+)</length>' % s,
              num(round(st_len, 6)), 'standoff length', re.M | re.S)
        fm = cfg.get('flow_sensor', {}).get('mount', {'x': 0.0, 'y': 0.0, 'z': 0.0})
        e.sub(r'<name>px4flow</name>\s*<uri>model://nidar_flow</uri>\s*<pose>([-0-9.eE ]+)</pose>',
              '%s %s %s 0 0 -1.5707963' % (num(float(fm['x'])), num(float(fm['y'])), num(float(fm['z']))),
              'px4flow (flow lens) pose', re.M | re.S)
        total += e.flush(args.check)
        e = Editor(alt['urdf'])
        e.sub(r'name="body_to_base_link_joint".*?<origin xyz="([^"]*)"',
              '%s %s %s' % (num(-bx + 0.0), num(-by + 0.0), num(-bz + 0.0)), 'body->base_link', re.M | re.S)
        e.sub(r'name="lidar_joint".*?<origin xyz="([^"]*)"',
              '%s %s %s' % (num(lidar_t[0]), num(lidar_t[1]), num(lidar_mount)), 'base_link->lidar_frame',
              re.M | re.S)
        e.sub(r'name="lidar_joint".*?<origin xyz="[^"]*" rpy="([^"]*)"',
              '%s %s 0' % (num(round(roll, 6)), num(round(pitch, 6) + 0.0)), 'base_link->lidar_frame rpy',
              re.M | re.S)
        total += e.flush(args.check)
        for path in (alt['airframe'], alt['airframe_build']):
            if path == alt['airframe_build'] and not os.path.exists(path):
                continue
            e = Editor(path)
            e.sub(r'^param set-default EKF2_EV_POS_X (-?[0-9.]+)', num(bx), 'EKF2_EV_POS_X')
            e.sub(r'^param set-default EKF2_EV_POS_Y (-?[0-9.]+)', num(round(-by, 5) + 0.0), 'EKF2_EV_POS_Y')
            e.sub(r'^param set-default EKF2_EV_POS_Z (-?[0-9.]+)', num(round(-bz, 5)), 'EKF2_EV_POS_Z')
            total += e.flush(args.check)

    mast_len = mount - LIDAR_BODY_LEN / 2.0 - PLATE_TOP
    mast_pose_z = PLATE_TOP + mast_len / 2.0 - mount
    e = Editor(VEHICLE_SDF)
    if not mid360 and not alt:
        e.sub(r'<link name="velodyne_link">.*?<pose>([-0-9.eE ]+)</pose>',
              '0 0 %s 0 0 0' % num(mount), 'velodyne_link pose', re.M | re.S)
        e.sub(r'<visual name="velodyne_mast_visual">\s*<pose>([-0-9.eE ]+)</pose>',
              '0 0 %s 0 0 0' % num(round(mast_pose_z, 6)), 'mast pose', re.M | re.S)
        e.sub(r'<visual name="velodyne_mast_visual">.*?<length>([0-9.]+)</length>',
              num(round(mast_len, 6)), 'mast length', re.M | re.S)
        e.sub(r'<sensor type="ray" name="velodyne-VLP16">.*?<range>\s*<min>([0-9.]+)</min>',
              num(lidar['min_range']), 'ray range min', re.M | re.S)
        e.sub(r'<sensor type="ray" name="velodyne-VLP16">.*?<range>.*?<max>([0-9.]+)</max>',
              num(lidar['max_range']), 'ray range max', re.M | re.S)
        e.sub(r'gazebo_ros_laser_controller.*?<min_range>([0-9.]+)</min_range>',
              num(lidar['min_range']), 'plugin min_range', re.M | re.S)
        e.sub(r'gazebo_ros_laser_controller.*?<max_range>([0-9.]+)</max_range>',
              num(lidar['max_range']), 'plugin max_range', re.M | re.S)
    total += e.flush(args.check)

    # --- FUEL algorithm.xml -------------------------------------------------
    # '^\s*<param' anchors to a real parameter line: algorithm.xml keeps superseded values
    # in <!-- ... --> blocks, and without the anchor the commented copy matches first.
    P = r'^\s*<param name="%s"\s+value="([0-9.]+)"'
    PN = r'^\s*<param name="%s"\s+value="(-?[0-9.]+)"'   # values that can be negative
    e = Editor(FUEL_XML)
    e.sub(P % 'sdf_map/resolution', planner['map_resolution'], 'sdf_map/resolution')
    e.sub(P % 'sdf_map/obstacles_inflation',
          planner['obstacles_inflation'], 'sdf_map/obstacles_inflation')
    e.sub(P % 'optimization/dist0', planner['dist0'], 'optimization/dist0')
    e.sub(P % 'perception_utils/top_angle', top_angle, 'perception_utils/top_angle')
    # Tilted-LiDAR view model (perception_utils.cpp): only for a pitched Mid-360; zeros keep FUEL's
    # symmetric +-top_angle test.
    tilted = mid360 and float(cfg['lidar_mid360'].get('mount_pitch_deg', 0.0)) != 0.0
    m3v = cfg.get('lidar_mid360', {})
    win = (lambda: (float(m3v['el_min_deg']), float(m3v['el_max_deg'])))
    if alt:
        # Upside down (and maybe pitched): always the tilted model, with the flipped window.
        tilted, m3v = True, cfg[alt['block']]
        win = (lambda: alt_window(m3v))
    e.sub(PN % 'perception_utils/lidar_pitch',
          round(math.radians(float(m3v.get('mount_pitch_deg', 0.0))), 6) + 0.0 if tilted else 0.0,
          'perception_utils/lidar_pitch')
    e.sub(PN % 'perception_utils/lidar_el_min',
          round(math.radians(win()[0]), 6) + 0.0 if tilted else 0.0, 'perception_utils/lidar_el_min')
    e.sub(PN % 'perception_utils/lidar_el_max',
          round(math.radians(win()[1]), 6) + 0.0 if tilted else 0.0, 'perception_utils/lidar_el_max')
    e.sub(P % 'exploration/target_switch_margin',
          planner['target_switch_margin'], 'exploration/target_switch_margin')
    e.sub(P % 'exploration/target_reached_dist',
          planner['target_reached_dist'], 'exploration/target_reached_dist')
    e.sub(P % 'exploration/target_match_dist',
          planner['target_match_dist'], 'exploration/target_match_dist')
    # These four are the camera_init altitudes that went stale on the iris -> X500 migration.
    # See the block comment on planner.box_z_halfspan in mission_config.yaml.
    e.sub(P % 'map_ros/arena_area_m2', arena['measured']['free_area_m2'],
          'map_ros/arena_area_m2')
    e.sub(P % 'optimization/z_cruise', round(cruise_ci, 3), 'optimization/z_cruise')
    e.sub(P % 'frontier/min_candidate_z', round(cruise_ci - vhalf, 3),
          'frontier/min_candidate_z')
    e.sub(P % 'frontier/max_candidate_z', round(cruise_ci + vhalf, 3),
          'frontier/max_candidate_z')
    e.sub(P % 'fsm/finish_recheck_interval',
          planner['finish_recheck_interval'], 'fsm/finish_recheck_interval')
    e.sub(P % 'fsm/finish_recheck_max',
          planner['finish_recheck_max'], 'fsm/finish_recheck_max')
    total += e.flush(args.check)

    # --- FUEL launch (map box + speed limits) -------------------------------
    # The exploration box is expressed in camera_init, whose relationship to world is
    # set by the spawn pose: xw = -y_ci, yw = x_ci + pad.center.y. Inverting, a world
    # bound [wmin, wmax] maps to camera_init x in [wmin - pad.y, wmax - pad.y] and
    # camera_init y in [-wmax, -wmin]. The effective envelope is the arena minus the
    # guard margin, matching flight_envelope_guard.py's own derivation.
    m = guard['boundary_margin']
    ex, ey = guard['explore'], guard['explore']
    off = pad['center']['y'] + bx      # camera_init origin = the body (b rotated +90 deg)
    # 2026-09-05: the lateral pair below used to omit this, i.e. it assumed the pad sits at
    # world x = 0. Displacing the pad 2 m sideways then slid the whole search volume 2 m with
    # it, leaving 2.7 m of arena outside the box -- never explored, and never reported as
    # missed (FUEL only counted it as "OutMap" viewpoint rejections). Both axes must be
    # referenced to the pad, because camera_init is planted at the pad.
    off_x = pad['center']['x'] - by
    # Resting height of the vehicle origin above world z=0 when parked on the pad.
    # Used by both the world->map TF here and the guard's spawn_world_z below; they are
    # the same quantity and must not be allowed to drift apart.
    spawn_z = round(pad['thickness'] + cfg['vehicle']['belly_clearance'], 3)
    e = Editor(FUEL_LAUNCH)
    e.sub(r'name="box_min_x"\s+value="(-?[0-9.]+)"',
          round(ey['y_min'] + m - off, 3), 'box_min_x (camera_init)')
    e.sub(r'name="box_max_x"\s+value="(-?[0-9.]+)"',
          round(ey['y_max'] - m - off, 3), 'box_max_x (camera_init)')
    e.sub(r'name="box_min_y"\s+value="(-?[0-9.]+)"',
          round(off_x - (ex['x_max'] - m), 3), 'box_min_y (camera_init)')
    e.sub(r'name="box_max_y"\s+value="(-?[0-9.]+)"',
          round(off_x - (ex['x_min'] + m), 3), 'box_max_y (camera_init)')
    msx, msy, mox, moy = fuel_map_geometry(ey['y_min'] + m - off, ey['y_max'] - m - off,
                                           off_x - (ex['x_max'] - m), off_x - (ex['x_min'] + m))
    e.sub(r'name="map_size_x"\s+default="([0-9.]+)"', msx, 'map_size_x (box + pad + 1 m)')
    e.sub(r'name="map_size_y"\s+default="([0-9.]+)"', msy, 'map_size_y (box + pad + 1 m)')
    e.sub(r'name="map_origin_x"\s+default="([-0-9.a-z]+)"', mox, 'map_origin_x (camera_init)')
    e.sub(r'name="map_origin_y"\s+default="([-0-9.a-z]+)"', moy, 'map_origin_y (camera_init)')
    # Every FUEL altitude lives in camera_init, whose origin is base_link at FAST-LIO init,
    # i.e. the spawn height. Derive them all from one world-frame number rather than letting
    # five camera_init literals go stale the next time the airframe changes.
    # The map slab is centred on the MIDPOINT between base_link and the lidar, because both
    # have to be inside it: the vehicle so A* can expand from its own cell, the lidar because
    # it is what fills the map. See planner.box_z_halfspan in mission_config.yaml for the
    # measured capture fractions behind this.
    slab_c = round(cruise_ci + lidar_mount / 2.0, 3)
    e.sub(r'name="box_min_z"\s+value="([0-9.]+)"',
          round(slab_c - zhalf, 3), 'box_min_z (camera_init)')
    e.sub(r'name="box_max_z"\s+value="([0-9.]+)"',
          round(slab_c + zhalf, 3), 'box_max_z (camera_init)')
    e.sub(r'name="traj_server/z_cruise"\s+value="([0-9.]+)"',
          round(cruise_ci, 3), 'traj_server/z_cruise (camera_init)')
    e.sub(r'name="max_vel"\s+value="([0-9.]+)"', flight['max_vel'], 'max_vel')
    e.sub(r'name="max_acc"\s+value="([0-9.]+)"', flight['max_acc'], 'max_acc')
    # The world->map static TF encodes the same spawn pose the guard's camera_to_world uses.
    # These two must never disagree, which is exactly why they are generated together.
    e.sub(r'(?s)name="world_to_map_tf"\s*\n\s*args="([^"]*)"',
          '%s %s %s 1.5707963 0 0 world map' % (shifted(pad['center']['x'], -by),
                                                 shifted(pad['center']['y'], bx),
                                                 shifted(spawn_z, bz)),
          'world_to_map_tf args')
    total += e.flush(args.check)

    # --- Envelope guard -----------------------------------------------------
    # The guard runs one envelope at a time; the mission envelope is the permissive one
    # that must contain the pad, so it is what gets written until the phase-aware guard
    # (mission FSM phase) lands.
    # 2026-11-27 strike fix F2: from the active arena's inner_bounds when it has them (the entry
    # side keeps guard.mission's hand value so the pad stays inside); see guard_world_bounds.
    mi = guard_world_bounds(cfg)
    e = Editor(GUARD_YAML)
    # camera_init's origin in world: the body at spawn (same numbers as world_to_map_tf).
    e.sub(r'spawn_world_x:\s*(-?[0-9.]+)', shifted(pad['center']['x'], -by), 'spawn_world_x')
    e.sub(r'spawn_world_y:\s*(-?[0-9.]+)', shifted(pad['center']['y'], bx), 'spawn_world_y')
    e.sub(r'spawn_world_z:\s*(-?[0-9.]+)', shifted(spawn_z, bz), 'spawn_world_z')
    e.sub(r'body_offset_in_base:\s*\[([^\]]*)\]',
          '%s, %s, %s' % (num(bx), num(by), num(bz)), 'body_offset_in_base')
    e.sub(r'world_x_min:\s*(-?[0-9.]+)', mi['x_min'], 'world_x_min')
    e.sub(r'world_x_max:\s*(-?[0-9.]+)', mi['x_max'], 'world_x_max')
    e.sub(r'world_y_min:\s*(-?[0-9.]+)', mi['y_min'], 'world_y_min')
    e.sub(r'world_y_max:\s*(-?[0-9.]+)', mi['y_max'], 'world_y_max')
    e.sub(r'world_z_min:\s*([0-9.]+)', guard['z_min'], 'world_z_min')
    e.sub(r'world_z_max:\s*([0-9.]+)', guard['z_max'], 'world_z_max')
    e.sub(r'boundary_margin:\s*([0-9.]+)', guard['boundary_margin'], 'boundary_margin')
    e.sub(r'boundary_margin_z:\s*([0-9.]+)', guard['boundary_margin_z'], 'boundary_margin_z')
    # rad/s. Kept in lockstep with nidar/flight so the guard cannot slew faster than the rate
    # the rest of the stack (and FAST-LIO) is sized for.
    e.sub(r'max_yaw_rate:\s*([0-9.]+)', flight['max_yaw_rate'], 'max_yaw_rate')
    e.sub(r'^\s*mission_heartbeat_timeout_s:\s*([0-9.]+)', guard['mission_heartbeat_timeout_s'],
          'mission_heartbeat_timeout_s')
    # Body-frame clearance guard (nidar.guard.clearance).
    cl = guard['clearance']
    e.sub(r'^\s*clearance_enable:\s*(\S+)', str(bool(cl['enable'])).lower(), 'clearance_enable')
    e.sub(r'^\s*clearance_hard_m:\s*([0-9.]+)', cl['hard_m'], 'clearance_hard_m')
    e.sub(r'^\s*clearance_slow_m:\s*([0-9.]+)', cl['slow_m'], 'clearance_slow_m')
    e.sub(r'^\s*clearance_gain:\s*([0-9.]+)', cl['gain'], 'clearance_gain')
    e.sub(r'^\s*clearance_cloud_topic:\s*(\S+)', cl['cloud_topic'], 'clearance_cloud_topic')
    e.sub(r'^\s*clearance_stale_s:\s*([0-9.]+)', cl['stale_s'], 'clearance_stale_s')
    e.sub(r'^\s*clearance_body_half_m:\s*([0-9.]+)', cl['body_half_m'], 'clearance_body_half_m')
    e.sub(r'^\s*clearance_r_min_m:\s*([0-9.]+)', cl['r_min_m'], 'clearance_r_min_m')
    e.sub(r'^\s*clearance_z_min_m:\s*(-?[0-9.]+)', cl['z_min_m'], 'clearance_z_min_m')
    e.sub(r'^\s*clearance_z_max_m:\s*(-?[0-9.]+)', cl['z_max_m'], 'clearance_z_max_m')
    e.sub(r'^\s*clearance_low_alt_m:\s*([0-9.]+)', cl['low_alt_m'], 'clearance_low_alt_m')
    e.sub(r'^\s*clearance_brake_acc_max:\s*([0-9.]+)', cl['brake_acc_max'], 'clearance_brake_acc_max')
    e.sub(r'^\s*clearance_lookahead_s:\s*([0-9.]+)', cl['lookahead_s'], 'clearance_lookahead_s')
    e.sub(r'^\s*clearance_memory_s:\s*([0-9.]+)', cl['memory_s'], 'clearance_memory_s')
    e.sub(r'^\s*clearance_release_m:\s*([0-9.]+)', cl['release_m'], 'clearance_release_m')
    e.sub(r'^\s*clearance_yaw_rate_max:\s*([0-9.]+)', cl['yaw_rate_max'], 'clearance_yaw_rate_max')
    e.sub(r'^\s*clearance_yaw_cap_m:\s*([0-9.]+)', cl['yaw_cap_m'], 'clearance_yaw_cap_m')
    # 2026-11-17 smooth B and 2026-11-18 rear keys (all optional in mission_config.yaml;
    # absent = left as is).
    for key in ('brake_v_dead', 'brake_dead_s_m', 'brake_a_on', 'brake_a_full', 'brake_t_lag_s',
                'brake_tau_s', 'brake_jerk_on', 'brake_jerk_off', 'brake_urgent_ttc_s',
                'brake_ahead_cos0', 'brake_ahead_cos1', 'accel_ramp', 'cap_rise_mps',
                'cap_alpha_up', 'cap_hyst_m', 'pos_lead_s', 'pos_blend_tau_s', 'ff_vel_rate',
                'ff_jerk',
                # 2026-11-18 rear keys (optional as well)
                'rear_cone_deg', 'rear_z_max_m', 'rear_mem_s', 'rear_mem_voxel_m',
                'rear_mem_radius_m', 'rear_mem_max', 'rear_mem_clear_m', 'rear_cap_mps',
                'rear_cap_deg',
                # 2026-11-20 WS-2 keys (optional as well)
                'ws2_enable', 'wall_fit_m', 'cap_knee_m', 'cap_blend_m', 'cap_soft_mps',
                'push_normal', 'pos_protect', 'pos_rate_mps', 'unseen_min_pts',
                'brake_in_stop_s', 'fit_margin_m',
                # 2026-11-21 jerk fix (optional as well)
                'brake_t_min_s',
                # 2026-12-04 squeeze fix (optional as well)
                'brake_squeeze_m', 'brake_squeeze_verr_mps', 'brake_squeeze_t_s',
                # 2026-11-22 stop fix (optional as well)
                'pos_stop', 'pos_stop_acc', 'pos_stop_lat_s', 'pos_stop_margin_m',
                'push_vel', 'push_vel_damp', 'push_vel_max',
                # 2026-11-25 centre: clearance measured from base_link (optional as well)
                'center_on_base',
                # 2026-11-28 strike fix F3: scan-closed push / brake (optional as well)
                'scan_closure', 'scan_window_s', 'scan_close_mps', 'scan_esc_rate',
                'scan_esc_decay', 'push_vel_max_scan'):
        if key not in cl:
            continue
        val = str(bool(cl[key])).lower() if isinstance(cl[key], bool) else cl[key]
        e.sub(r'^\s*clearance_%s:\s*(\S+)' % key, val, 'clearance_' + key)
    e.sub(r'^\s*max_accel_ff_xy:\s*([0-9.]+)', cl['max_accel_ff_xy'], 'max_accel_ff_xy')
    e.sub(r'^\s*max_accel_ff_z:\s*([0-9.]+)', cl['max_accel_ff_z'], 'max_accel_ff_z')
    total += e.flush(args.check)

    # --- Gazebo world -------------------------------------------------------
    ap_ = arena['model_pose']
    sim_speed = float((cfg.get('simulation', {}) or {}).get('speed', 1.0))
    if not 0.1 <= sim_speed <= 4.0:
        sys.exit('nidar.simulation.speed %.2f out of range [0.1, 4]' % sim_speed)
    survivors_cfg = cfg.get('survivors', {}) or {}
    if survivors_cfg.get('enabled', False):
        # Both keys are supported for backwards compatibility with an earlier
        # actor-based generator; new configs use mesh_uri.
        mesh_uri = survivors_cfg.get('mesh_uri',
                                     survivors_cfg.get('skin_uri',
                                     'file:///usr/share/gazebo-11/media/models/sitting.dae'))
        # sitting.dae's mesh origin is at the pelvis (measured Z range -0.859..+0.857),
        # not at the feet, so a pose z=0 sinks the character half a metre. mesh_z_offset
        # lifts the visual so feet touch the ground. Default 0.52 assumes a Z scale of 0.6
        # (see mesh_scale below); recompute if you change either.
        mesh_z_offset = float(survivors_cfg.get('mesh_z_offset', 0.52))
        # Visual scale (x, y, z). Z<1 compresses the figure vertically to simulate
        # a sitting posture without needing an SDF <actor> and skeletal animation.
        scale = survivors_cfg.get('mesh_scale', [1.0, 1.0, 0.6])
        if isinstance(scale, (int, float)):
            scale = [float(scale), float(scale), float(scale)]
        mesh_scale = '%g %g %g' % (float(scale[0]), float(scale[1]), float(scale[2]))
        coll_half = float(survivors_cfg.get('collision_half_extent', 0.15))
        coll_height = float(survivors_cfg.get('collision_height', 0.50))
        # An arena may carry its own placements (rooms differ per mesh); else the global list.
        placements = (arena.get('survivor_placements')
                      or survivors_cfg.get('placements', []) or [])
        check_survivor_placements(arena_key, arena, survivors_cfg, placements)
        survivors_block = '\n'.join(
            SURVIVOR_BLOCK.format(name=s['name'],
                                  x=s['x'], y=s['y'], yaw=s.get('yaw', 0.0),
                                  mesh_uri=mesh_uri,
                                  mesh_z_offset=mesh_z_offset,
                                  mesh_scale=mesh_scale,
                                  coll_diameter=coll_half * 2.0,
                                  coll_height=coll_height,
                                  half_height=coll_height / 2.0)
            for s in placements
        )
        if not survivors_block:
            survivors_block = '    <!-- survivors enabled but no placements listed -->'
    else:
        survivors_block = '    <!-- survivors disabled in mission_config.yaml -->'
    world = WORLD_TEMPLATE.format(
        arena_model=arena['model_name'],
        ax=ap_['x'], ay=ap_['y'], az=ap_['z'],
        aroll=ap_['roll'], apitch=ap_['pitch'], ayaw=ap_['yaw'],
        pad_block=(PAD_BLOCK.format(pad_model=pad['model_name'],
                                    px=pad['center']['x'], py=pad['center']['y'])
                   if pad.get('enabled', True) else
                   '    <!-- launch pad disabled in mission_config.yaml -->'),
        survivors_block=survivors_block,
        config_rel=os.path.relpath(CONFIG, REPO),
        # nidar.simulation.speed: target sim/wall ratio. The step stays 4 ms (sensor timing and
        # PX4 lockstep unchanged); only how many steps Gazebo runs per wall second changes.
        rtf=repr(sim_speed), rtu=int(round(250 * sim_speed)),
    )
    if os.path.exists(WORLD) and open(WORLD).read() == world:
        print('  [OK]   %s already matches' % os.path.relpath(WORLD, REPO))
    else:
        print('  %s' % os.path.relpath(WORLD, REPO))
        print('     %-34s arena=%s pad=%s' % ('regenerated', arena['model_name'],
                                              pad['model_name']))
        total += 1
        if not args.check:
            open(WORLD, 'w').write(world)

    # --- vehicle profiles (own files only) ------------------------------------
    for name in sorted(cfg.get('vehicle_profiles') or {}):
        total += generate_profile(cfg, name, args.check)

    print('%s' % ('-' * 66))
    if args.check:
        print('%d value(s) would change. Run without --check to apply.' % total)
        return 1 if total else 0
    print('%d value(s) applied.' % total)
    print('\nReminders:')
    print('  * Gazebo needs the model path: catkin_ws/src/nidar_sim/models must be on')
    print('    GAZEBO_MODEL_PATH (scripts/setup_env.sh handles this).')
    print('  * Values consumed straight off the ROS param server (EDM, mission')
    print('    manager, detector) need no regeneration - they read the YAML directly.')
    return 0


def check_survivor_placements(arena_key, arena, survivors_cfg, placements):
    """2026-11-28 survivor_rca: refuse a world whose survivors sit near a scoring grid line or
    whose footprint crosses a wall (rules and numbers: survivors.placement_check; helpers in
    survivor_placement.py). Exits non-zero (also under --check) unless enforce is false."""
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import survivor_placement as SP
    pc = dict(survivors_cfg.get('placement_check') or {})
    enforce = bool(pc.pop('enforce', True))
    try:
        dist_fn = SP.arena_entry_dist_fn(arena_key, arena)
    except Exception as exc:  # missing model / unreadable mesh: grid rule still applies
        print('  [WARN] survivor wall check skipped (%s: %s)' % (type(exc).__name__, exc))
        dist_fn = None
    rows, problems = SP.check_placements(
        placements, float(survivors_cfg.get('grid_origin_x', -7.0)),
        float(survivors_cfg.get('grid_origin_y', -7.0)), float(survivors_cfg.get('grid_size', 2.0)),
        pc, dist_fn)
    if not problems:
        print('  [OK]   %d survivor placement(s): >= %.2f m from grid lines, footprint clear of walls'
              % (len(rows), float(pc.get('min_grid_line_m', SP.DEFAULTS['min_grid_line_m']))))
        return
    for line in SP.format_rows(rows):
        print('         ' + line)
    for p in problems:
        print('  [%s] survivor placement: %s' % ('FAIL' if enforce else 'WARN', p))
    if enforce:
        sys.exit('survivor placement check failed for arena %s (fix the placements, or set '
                 'survivors.placement_check.enforce: false)' % arena_key)


PAD_BLOCK = """    <!-- The pad model self-centres (its own origin is the pad centre), so this pose is
         simply launch_pad.center from mission_config.yaml. -->
    <include>
      <name>launch_pad</name>
      <uri>model://{pad_model}</uri>
      <pose>{px} {py} 0 0 0 0</pose>
    </include>"""

# One SDF static <model> per survivor. The mesh (survivors.mesh_uri, since 28 Nov the baked
# seated nidar_sim/models/survivor_seated) is loaded as a plain static <visual>. This is more
# robust than SDF <actor>, which the
# Gazebo classic renderer refuses to draw without a <animation> block that
# references a skeleton -- causing "only 1 of 6 survivors visible" on
# 2026-09-11, run 20260911_094635.
#
# A small box collision keeps the drone from flying through the mannequin
# (which would be geometry-invisible without a collision), but does not
# defeat the drone's own inflation margin.
SURVIVOR_BLOCK = """    <model name="{name}">
      <static>true</static>
      <pose>{x} {y} 0 0 0 {yaw}</pose>
      <link name="body">
        <visual name="visual">
          <pose>0 0 {mesh_z_offset} 0 0 0</pose>
          <geometry>
            <mesh>
              <uri>{mesh_uri}</uri>
              <scale>{mesh_scale}</scale>
            </mesh>
          </geometry>
        </visual>
        <collision name="collision">
          <pose>0 0 {half_height} 0 0 0</pose>
          <geometry>
            <box>
              <size>{coll_diameter} {coll_diameter} {coll_height}</size>
            </box>
          </geometry>
        </collision>
      </link>
    </model>"""

WORLD_TEMPLATE = """<?xml version="1.0" ?>
<!-- GENERATED FILE - do not edit by hand.
     Rendered from {config_rel} by nidar_config/scripts/apply_mission_config.py.
     Change the arena or pad there and re-run the generator. -->
<sdf version="1.6">
  <world name="nidar_competition">

    <include>
      <uri>model://sun</uri>
    </include>

    <!-- Textured indoor floor (nidar_sim/models/venue_floor): same plane and contact as ground_plane;
         the downward optical-flow camera reads zero quality over a flat grey plane. -->
    <include>
      <uri>model://venue_floor</uri>
    </include>

    <include>
      <name>{arena_model}</name>
      <uri>model://{arena_model}</uri>
      <pose>{ax} {ay} {az} {aroll} {apitch} {ayaw}</pose>
    </include>

{pad_block}

{survivors_block}

    <physics name="default_physics" default="true" type="ode">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>{rtf}</real_time_factor>
      <real_time_update_rate>{rtu}</real_time_update_rate>
    </physics>

  </world>
</sdf>
"""


if __name__ == '__main__':
    sys.exit(main())
