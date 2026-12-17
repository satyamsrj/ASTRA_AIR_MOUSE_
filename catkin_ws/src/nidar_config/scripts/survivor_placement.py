#!/usr/bin/env python3
"""Survivor placement checks for the sim worlds (pure helpers, no ROS).

Used by apply_mission_config.py (refuses to write a world that breaks a rule) and by
verify_competition_specs.py (one row per arena). Two rules, both from the 28 Nov survivor-miss
study (nidar_analysis/survivor_rca/report.md):

  1. A survivor must be >= min_grid_line_m from every scoring grid line. S3 sat 1.5 cm from the
     y = -5 line, so every geotag (errors 0.04-0.32 m) was a coin toss between two cells.
  2. The survivor's horizontal footprint (a disc of footprint_radius_m around the placement point,
     yaw independent) must stay wall_margin_m clear of every wall. The old T-pose mesh's arms
     crossed the 5 cm walls of the 1 m corridors and the detector confirmed survivors through walls.

Walls: the arena's collision triangles (verify_competition_specs.model_tris) that overlap the
flight band 0.3..2.0 m above the floor, projected to the floor plane. The arenas have vertical
walls, so the projection of a wall triangle is a segment and the horizontal distance from a point
to it is exact. A point inside a non-degenerate projected triangle has distance 0.
"""
import math

import numpy as np

DEFAULTS = {'min_grid_line_m': 0.25, 'footprint_radius_m': 0.35, 'wall_margin_m': 0.05}


def grid_line_distance(x, y, origin_x, origin_y, cell):
    """Distance (m) from (x, y) to the nearest grid line x = origin_x + k*cell or y = origin_y + k*cell."""
    def d1(v, o):
        r = (v - o) % cell
        return min(r, cell - r)
    return min(d1(float(x), float(origin_x)), d1(float(y), float(origin_y)))


def grid_cell(x, y, origin_x, origin_y, cell):
    return int(math.floor((x - origin_x) / cell)), int(math.floor((y - origin_y) / cell))


def wall_triangles_2d(tris, floor_z, band=(0.30, 2.0)):
    """(N, 3, 2) floor-plane projections of the triangles overlapping the band above floor_z."""
    tris = np.asarray(tris, float)
    if not len(tris):
        return np.zeros((0, 3, 2))
    zlo, zhi = tris[:, :, 2].min(1), tris[:, :, 2].max(1)
    m = (zhi > floor_z + band[0]) & (zlo < floor_z + band[1])
    return tris[m][:, :, :2].copy()


def _seg_dist(px, py, a, b):
    ab = b - a
    L2 = np.maximum((ab ** 2).sum(1), 1e-18)
    t = np.clip(((px - a[:, 0]) * ab[:, 0] + (py - a[:, 1]) * ab[:, 1]) / L2, 0.0, 1.0)
    return np.hypot(a[:, 0] + t * ab[:, 0] - px, a[:, 1] + t * ab[:, 1] - py)


def wall_distance(x, y, tri2d):
    """Horizontal distance (m) from (x, y) to the nearest projected wall triangle (inf if none)."""
    T = np.asarray(tri2d, float)
    if not len(T):
        return float('inf')
    a, b, c = T[:, 0], T[:, 1], T[:, 2]
    d = np.minimum(np.minimum(_seg_dist(x, y, a, b), _seg_dist(x, y, b, c)), _seg_dist(x, y, c, a))
    # inside a non-degenerate projected triangle (a sloped / horizontal face over the point)
    cr = lambda p, q: (q[:, 0] - p[:, 0]) * (y - p[:, 1]) - (q[:, 1] - p[:, 1]) * (x - p[:, 0])
    area = (b[:, 0] - a[:, 0]) * (c[:, 1] - a[:, 1]) - (b[:, 1] - a[:, 1]) * (c[:, 0] - a[:, 0])
    s1, s2, s3 = cr(a, b), cr(b, c), cr(c, a)
    inside = (np.abs(area) > 1e-9) & (((s1 >= 0) & (s2 >= 0) & (s3 >= 0)) | ((s1 <= 0) & (s2 <= 0) & (s3 <= 0)))
    d = np.where(inside, 0.0, d)
    return float(d.min())


def check_placements(placements, origin_x, origin_y, cell, params=None, dist_fn=None):
    """Return (rows, problems).

    rows: per survivor dict(name, x, y, cell, grid_d, wall_d) (wall_d None without dist_fn).
    problems: human-readable strings, empty when every survivor passes.
    dist_fn(x, y) -> horizontal distance to the nearest wall; None skips the wall rule.
    """
    p = dict(DEFAULTS)
    p.update({k: float(v) for k, v in (params or {}).items() if k in DEFAULTS})
    rows, problems = [], []
    for s in placements or []:
        name = s.get('name', 'survivor_%s' % s.get('id', '?'))
        x, y = float(s['x']), float(s['y'])
        gd = grid_line_distance(x, y, origin_x, origin_y, cell)
        wd = float(dist_fn(x, y)) if dist_fn is not None else None
        rows.append(dict(name=name, x=x, y=y, cell=grid_cell(x, y, origin_x, origin_y, cell),
                         grid_d=gd, wall_d=wd))
        if gd < p['min_grid_line_m'] - 1e-9:
            problems.append('%s (%.3f, %.3f) is %.3f m from a scoring grid line (< %.2f m)'
                            % (name, x, y, gd, p['min_grid_line_m']))
        if wd is not None and wd - p['footprint_radius_m'] < p['wall_margin_m'] - 1e-9:
            problems.append('%s (%.3f, %.3f): wall %.3f m from the centre, footprint radius %.2f m '
                            '-> clearance %.3f m (< %.2f m)' % (name, x, y, wd, p['footprint_radius_m'],
                                                                wd - p['footprint_radius_m'],
                                                                p['wall_margin_m']))
    return rows, problems


def arena_dist_fn(sdf_path, model_pose):
    """dist_fn for an arena model (loads its collision triangles via verify_competition_specs)."""
    import verify_competition_specs as V
    tris = V.model_tris(sdf_path, np.asarray(model_pose, float))
    if not len(tris):
        return None
    fz, _ = V.floor_z(tris)
    T2 = wall_triangles_2d(tris, fz)
    return lambda x, y: wall_distance(x, y, T2)


def arena_entry_dist_fn(key, entry):
    """dist_fn for an arena entry of mission_config.yaml arenas: (model_name, model_pose)."""
    import os
    import verify_competition_specs as V
    mp = entry.get('model_pose') or {}
    pose = [mp.get(q, 0.0) for q in ('x', 'y', 'z', 'roll', 'pitch', 'yaw')]
    return arena_dist_fn(os.path.join(V.MODELS, entry.get('model_name', key), 'model.sdf'), pose)


def format_rows(rows):
    return ['%-11s (%7.3f, %7.3f) cell %s  grid line %.3f m  wall %s' % (
        r['name'], r['x'], r['y'], r['cell'], r['grid_d'],
        '%.3f m' % r['wall_d'] if r['wall_d'] is not None else 'n/a') for r in rows]
