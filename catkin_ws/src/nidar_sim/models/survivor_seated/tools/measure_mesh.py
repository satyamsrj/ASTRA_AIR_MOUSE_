#!/usr/bin/env python3
"""Independent re-read of a static COLLADA mesh: index validity, extents, optional render.

Usage: measure_mesh.py MESH.dae [scale] [out.png]
Prints extents at the given uniform scale and the max horizontal radius about the origin.
"""
import sys
import xml.etree.ElementTree as ET
import numpy as np

NS = '{http://www.collada.org/2005/11/COLLADASchema}'


def load(path):
    r = ET.parse(path).getroot()
    assert r.find('.//%scontroller' % NS) is None, 'still skinned'
    mesh = r.find('.//%smesh' % NS)
    srcs = {s.get('id'): np.array(s.find('%sfloat_array' % NS).text.split(), float)
            for s in mesh.findall('%ssource' % NS)}
    vert = mesh.find('%svertices' % NS)
    pos_id = vert.find('%sinput' % NS).get('source')[1:]
    P = srcs[pos_id].reshape(-1, 3)
    tris, mats = [], []
    for prim in list(mesh.findall('%spolylist' % NS)) + list(mesh.findall('%striangles' % NS)):
        ins = prim.findall('%sinput' % NS)
        st = max(int(i.get('offset')) for i in ins) + 1
        ov = [int(i.get('offset')) for i in ins if i.get('semantic') == 'VERTEX'][0]
        for i in ins:
            sid = i.get('source')[1:]
            if sid in srcs:
                stride = 2 if i.get('semantic') == 'TEXCOORD' else 3
                n = len(srcs[sid]) // stride
                idx = np.array(prim.find('%sp' % NS).text.split(), int).reshape(-1, st)[:, int(i.get('offset'))]
                assert idx.max() < n, (sid, idx.max(), n)
        idx = np.array(prim.find('%sp' % NS).text.split(), int).reshape(-1, st)[:, ov]
        vc = prim.find('%svcount' % NS)
        counts = (np.array(vc.text.split(), int) if vc is not None
                  else np.full(len(idx) // 3, 3))
        assert counts.sum() == len(idx)
        k = 0
        for c in counts:
            for j in range(1, c - 1):
                tris.append((idx[k], idx[k + j], idx[k + j + 1]))
                mats.append(prim.get('material'))
            k += c
    return P, np.array(tris), mats


if __name__ == '__main__':
    P, T, M = load(sys.argv[1])
    s = float(sys.argv[2]) if len(sys.argv) > 2 else 1.0
    Q = P * s
    used = np.unique(T)
    Q = Q[used]
    lo, hi = Q.min(0), Q.max(0)
    print('vertices %d (used %d), triangles %d, materials %s' % (len(P), len(used), len(T), sorted(set(M))))
    print('scale %.2f: x %.3f..%.3f (%.3f)  y %.3f..%.3f (%.3f)  z %.3f..%.3f (%.3f)' % (
        s, lo[0], hi[0], hi[0] - lo[0], lo[1], hi[1], hi[1] - lo[1], lo[2], hi[2], hi[2] - lo[2]))
    print('max horizontal radius about origin: %.3f m; z mid %.3f m' % (
        np.hypot(Q[:, 0], Q[:, 1]).max(), (lo[2] + hi[2]) / 2))
    if len(sys.argv) > 3:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        from mpl_toolkits.mplot3d.art3d import Poly3DCollection
        col = {'skin-mat': (0.8, 0.55, 0.39), 'sweater-green': (0.1, 0.4, 0.1), 'jeans-blue': (0.1, 0.15, 0.5),
               'seat-crate': (0.36, 0.27, 0.18)}
        fig = plt.figure(figsize=(14, 5))
        for k, (el, az) in enumerate(((10, -60), (5, 0), (5, 90))):
            ax = fig.add_subplot(1, 3, k + 1, projection='3d')
            pc = Poly3DCollection(P[T] * s, facecolors=[col.get(m, (0.9, 0.9, 0.9)) for m in M],
                                  edgecolor='none')
            ax.add_collection3d(pc)
            ax.set_xlim(-0.65, 0.65); ax.set_ylim(-0.65, 0.65); ax.set_zlim(0, 1.3)
            ax.view_init(el, az); ax.set_box_aspect((1, 1, 1.3 / 1.3))
            ax.set_title('elev %d azim %d' % (el, az))
        plt.savefig(sys.argv[3], dpi=70)
