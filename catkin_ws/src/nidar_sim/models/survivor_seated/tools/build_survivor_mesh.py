#!/usr/bin/env python3
"""Bake a static seated survivor mesh from Gazebo 11's sitting.dae (no download, no new art).

Method (option 2 of the task: bake a non-T-pose from the skeleton's own animation):
  1. Linear-blend skinning of sitting.dae at animation frame FRAME (the seated idle loop;
     every frame is seated, FRAME is the one with the smallest horizontal radius).
  2. Shift so the feet touch z = 0 and the horizontal bounding-box centre (body + seat) is at
     x = y = 0 (the Gazebo model origin = the survivor's placement point).
  3. Add a plain box seat (crate) under the buttocks so the figure does not float; it sits
     between the hanging hands.
  4. Write a static COLLADA (no controller / animation / skeleton), same six materials
     (skin, green sweater, blue jeans, eyes) plus 'seat-crate'.
The mesh is written at true size (scale 1); mission_config survivors.mesh_scale scales it.

Usage: build_survivor_mesh.py OUT.dae
"""
import sys
import xml.etree.ElementTree as ET
import numpy as np

import dae_pose as D

SRC = '/usr/share/gazebo-11/media/models/sitting.dae'
FRAME = 20
SEAT = dict(x0=-0.42, x1=-0.05, y0=-0.17, y1=0.17, top=0.405)   # mesh frame before centring
NS = D.NS


def box(x0, x1, y0, y1, z0, z1):
    """24 vertices (4 per face), 6 normals, 12 triangles as (v, n) index pairs."""
    faces = [  # (normal, 4 corners CCW seen from outside)
        ((1, 0, 0), [(x1, y0, z0), (x1, y1, z0), (x1, y1, z1), (x1, y0, z1)]),
        ((-1, 0, 0), [(x0, y1, z0), (x0, y0, z0), (x0, y0, z1), (x0, y1, z1)]),
        ((0, 1, 0), [(x1, y1, z0), (x0, y1, z0), (x0, y1, z1), (x1, y1, z1)]),
        ((0, -1, 0), [(x0, y0, z0), (x1, y0, z0), (x1, y0, z1), (x0, y0, z1)]),
        ((0, 0, 1), [(x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)]),
        ((0, 0, -1), [(x0, y1, z0), (x1, y1, z0), (x1, y0, z0), (x0, y0, z0)]),
    ]
    V, N, T = [], [], []
    for fi, (n, cs) in enumerate(faces):
        b = len(V)
        V += cs
        N.append(n)
        T += [(b, fi), (b + 1, fi), (b + 2, fi), (b, fi), (b + 2, fi), (b + 3, fi)]
    return np.array(V, float), np.array(N, float), T


def main(out):
    d = D.Dae(SRC)
    V, N = d.pose(FRAME)
    V[:, 2] -= V[:, 2].min()
    s = SEAT
    BV, BN, BT = box(s['x0'], s['x1'], s['y0'], s['y1'], 0.0, s['top'])
    allxy = np.r_[V[:, :2], BV[:, :2]]
    c = (allxy.min(0) + allxy.max(0)) / 2.0
    V[:, :2] -= c
    BV[:, :2] -= c
    nv0, nn0 = len(V), len(N)
    V2 = np.r_[V, BV]
    N2 = np.r_[N, BN]
    comment = ('Static seated survivor baked from Gazebo 11 sitting.dae frame %d by linear-blend '
               'skinning; feet at z=0, footprint centred on the origin; box seat added. '
               'NIDAR survivor_fix 2026-11-28.' % FRAME)
    # positions / normals go through write_static (updates the arrays and strips the skin);
    # counts and the seat primitive are patched in first.
    for src, arr in ((d.pos_src, V2), (d.nrm_src, N2)):
        fa = src.find('%sfloat_array' % NS)
        fa.set('count', str(arr.size))
        src.find('.//%saccessor' % NS).set('count', str(len(arr)))
    mesh = d.geom.find('%smesh' % NS)
    vid = mesh.find('%svertices' % NS).get('id')
    tri = ET.SubElement(mesh, '%striangles' % NS, material='seat-crate', count=str(len(BT) // 3))
    ET.SubElement(tri, '%sinput' % NS, semantic='VERTEX', source='#' + vid, offset='0')
    ET.SubElement(tri, '%sinput' % NS, semantic='NORMAL', source='#' + d.nrm_src.get('id'), offset='1')
    p = ET.SubElement(tri, '%sp' % NS)
    p.text = ' '.join('%d %d' % (v + nv0, n + nn0) for v, n in BT)
    # effect + material
    r = d.root
    eff_lib = r.find('%slibrary_effects' % NS)
    eff = ET.SubElement(eff_lib, '%seffect' % NS, id='seat-crate-effect')
    pc = ET.SubElement(eff, '%sprofile_COMMON' % NS)
    tq = ET.SubElement(pc, '%stechnique' % NS, sid='common')
    lam = ET.SubElement(tq, '%slambert' % NS)
    for tag, col in (('emission', '0 0 0 1'), ('ambient', '0.36 0.27 0.18 1'),
                     ('diffuse', '0.36 0.27 0.18 1')):
        e = ET.SubElement(lam, '%s%s' % (NS, tag))
        ET.SubElement(e, '%scolor' % NS, sid=tag).text = col
    mat_lib = r.find('%slibrary_materials' % NS)
    m = ET.SubElement(mat_lib, '%smaterial' % NS, id='seat-crate-material', name='seat-crate')
    ET.SubElement(m, '%sinstance_effect' % NS, url='#seat-crate-effect')
    bm = r.find('.//%sinstance_controller/%sbind_material/%stechnique_common' % (NS, NS, NS))
    ET.SubElement(bm, '%sinstance_material' % NS, symbol='seat-crate', target='#seat-crate-material')
    d.write_static(out, V2, N2, comment)
    lo, hi = V2.min(0), V2.max(0)
    print('wrote', out)
    print('extents (scale 1): x %.3f..%.3f  y %.3f..%.3f  z %.3f..%.3f' % (lo[0], hi[0], lo[1], hi[1], lo[2], hi[2]))
    print('max horizontal radius from origin: %.3f m' % np.hypot(V2[:, 0], V2[:, 1]).max())
    print('body vertices %d + seat %d; seat x %.3f..%.3f y %.3f..%.3f top %.3f' % (
        nv0, len(BV), BV[:, 0].min(), BV[:, 0].max(), BV[:, 1].min(), BV[:, 1].max(), s['top']))


if __name__ == '__main__':
    main(sys.argv[1])
