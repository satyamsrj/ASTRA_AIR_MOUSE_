#!/usr/bin/env python3
"""True horizontal wall distance in a simulated arena (ground truth, sim only).

Builds a 2 cm distance field from the arena's Gazebo collision geometry (the same loader the
competition spec verifier uses), so any registered arena works. Used by
  - gt_contact_monitor.py   (live: CONTACT when the real prop circle touches a wall)
  - true_clearance_report.py (offline: per-run minimum clearance from groundtruth.npz)

Contact model (P1, 22 Nov 2026): the REAL drone's prop circle, radius 0.2435 m around the
centre (500 mm tip-to-tip, context/competition_specs.yaml real_drone.prop_circle_radius_m).
This is conservative: it ignores the gaps between the four prop discs, so the real frame
touches only at a contact the circle also reports. Walls are taken in the band 0.3..2.0 m
above the floor, where the drone flies; the arenas have full-height vertical walls.
"""
import hashlib
import os
import sys

import cv2
import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..', '..', '..', '..'))
sys.path.insert(0, os.path.join(REPO, 'catkin_ws', 'src', 'nidar_config', 'scripts'))
import verify_competition_specs as V  # noqa: E402  (model_tris, sample_tris, floor_z, MODELS)

RES = 0.02
MARGIN = 1.0                       # field extends this far beyond the walls
SPEC = os.path.join(REPO, 'context', 'competition_specs.yaml')
MISSION = os.path.join(REPO, 'catkin_ws', 'src', 'nidar_config', 'config', 'mission_config.yaml')
CACHE = os.path.expanduser('~/.cache/nidar/clearance')


def prop_radius(model=None):
    """Prop-circle radius about the model origin (base_link). Spec value 0.2435 m (x500/F450);
    for a vehicle profile that declares prop_hub_xy + prop_guard_radius (airmouse2_mid360: hubs at
    +-0.105 -> 0.1485 m, guard 0.1049 m -> 0.2534 m) the larger of the two is used (stricter,
    never smaller). NOTE: collision_radius (0.342) is measured from the Mid-360 IMU, not from
    base_link, so it is NOT the right radius for the base_link pose the monitor sees."""
    r = 0.2435
    try:
        r = float(yaml.safe_load(open(SPEC))['real_drone']['prop_circle_radius_m'])
    except Exception:
        pass
    try:
        cfg = yaml.safe_load(open(MISSION))
        cfg = cfg.get('nidar', cfg)
        v = (cfg.get('vehicle_profiles') or {}).get(model or '', {}).get('vehicle', {})
        if 'prop_hub_xy' in v and 'prop_guard_radius' in v:
            r = max(r, float(v['prop_hub_xy']) * 2 ** 0.5 + float(v['prop_guard_radius']))
    except Exception:
        pass
    return r


def arena_entry(key):
    cfg = yaml.safe_load(open(MISSION))
    cfg = cfg.get('nidar', cfg)
    e = cfg['arenas'][key]
    mn = e.get('model_name', key)
    mp = e.get('model_pose') or {}
    pose = np.array([mp.get(q, 0.0) for q in ('x', 'y', 'z', 'roll', 'pitch', 'yaw')], dtype=float)
    return os.path.join(V.MODELS, mn, 'model.sdf'), pose


def active_arena():
    cfg = yaml.safe_load(open(MISSION))
    cfg = cfg.get('nidar', cfg)
    # the active arena lives at nidar.arena.active (nidar.arenas holds the arena definitions)
    return (cfg.get('arena') or {}).get('active') or cfg['arenas']['active']


def _key(sdf, pose):
    h = hashlib.sha1()
    h.update(sdf.encode()); h.update(pose.tobytes())
    d = os.path.dirname(sdf)
    for root, _, files in os.walk(d):
        for f in sorted(files):
            p = os.path.join(root, f)
            h.update(('%s:%d:%d' % (p, os.path.getsize(p), int(os.path.getmtime(p)))).encode())
    return h.hexdigest()[:16]


class ArenaField(object):
    """dist(x, y) -> horizontal distance (m) from world points to the nearest wall surface."""

    def __init__(self, arena):
        sdf, pose = arena_entry(arena)
        self.arena = arena
        os.makedirs(CACHE, exist_ok=True)
        cf = os.path.join(CACHE, '%s_%s.npz' % (arena, _key(sdf, pose)))
        if os.path.exists(cf):
            z = np.load(cf)
            self.D, self.x0, self.y0 = z['D'], float(z['x0']), float(z['y0'])
            return
        tris = V.model_tris(sdf, pose)
        fz, _ = V.floor_z(tris)
        P = V.sample_tris(tris)
        W = P[(P[:, 2] > fz + 0.30) & (P[:, 2] < fz + 2.0)]
        self.x0, self.y0 = W[:, 0].min() - MARGIN, W[:, 1].min() - MARGIN
        nx = int(np.ceil((W[:, 0].max() + MARGIN - self.x0) / RES)) + 1
        ny = int(np.ceil((W[:, 1].max() + MARGIN - self.y0) / RES)) + 1
        free = np.full((ny, nx), 255, np.uint8)
        free[((W[:, 1] - self.y0) / RES).astype(int), ((W[:, 0] - self.x0) / RES).astype(int)] = 0
        D = cv2.distanceTransform(free, cv2.DIST_L2, cv2.DIST_MASK_PRECISE).astype(np.float32)
        # distance between cell centres -> to the wall surface inside the wall cell (about half a cell)
        self.D = np.maximum(D * RES - RES / 2, 0.0).astype(np.float32)
        np.savez_compressed(cf, D=self.D, x0=self.x0, y0=self.y0)

    def dist(self, x, y):
        x = np.asarray(x, float); y = np.asarray(y, float)
        j = np.clip(np.round((x - self.x0) / RES).astype(int), 0, self.D.shape[1] - 1)
        i = np.clip(np.round((y - self.y0) / RES).astype(int), 0, self.D.shape[0] - 1)
        return self.D[i, j]


if __name__ == '__main__':
    a = sys.argv[1] if len(sys.argv) > 1 else active_arena()
    F = ArenaField(a)
    print(a, 'field', F.D.shape, 'origin', round(F.x0, 3), round(F.y0, 3), 'prop r', prop_radius())
    for p in sys.argv[2:]:
        x, y = map(float, p.split(','))
        print(p, round(float(F.dist(x, y)), 3))
