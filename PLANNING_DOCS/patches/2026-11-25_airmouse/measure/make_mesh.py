"""Visual mesh for Gazebo: AirMouse.STL -> body FLU metres (base_link origin), prop blades removed
(the rotor links draw their own spinning discs), decimated by vertex clustering (numpy only).
Usage: python3 make_mesh.py <grid_mm> <out.stl>"""
import sys, struct
import numpy as np
from stl_load import load
CX, CZ, Y0 = 203.75, 213.67, 99.3          # hub centre (STL x, z) and base_link height (STL y), mm
HUBS = [(99.05, 108.94), (308.45, 108.76), (98.93, 318.42), (308.59, 318.56)]
g = float(sys.argv[1]); out = sys.argv[2]
n, m = load()
T = np.asarray(m['v'], dtype=np.float64)                      # (n, 3, 3) STL mm
C = T.mean(1)
blade = np.zeros(n, bool)
for hx, hz in HUBS:
    r = np.hypot(C[:, 0] - hx, C[:, 2] - hz)
    blade |= (r > 18) & (r < 90.5) & (C[:, 1] > 87.0) & (C[:, 1] < 93.0)
T = T[~blade]
print('removed %d prop-blade triangles, %d left' % (blade.sum(), len(T)))
# STL (mm, Y up, nose -Z) -> body FLU (m): x = -(Z - CZ), y = -(X - CX), z = Y - Y0 (det +1)
B = np.stack([-(T[..., 2] - CZ), -(T[..., 0] - CX), T[..., 1] - Y0], -1) / 1000.0
V = B.reshape(-1, 3)
cell = np.floor(V / (g / 1000.0)).astype(np.int64)
_, cid, cnt = np.unique(cell, axis=0, return_inverse=True, return_counts=True)
cid = cid.ravel()
rep = np.zeros((cnt.size, 3)); np.add.at(rep, cid, V); rep /= cnt[:, None]
F = cid.reshape(-1, 3)
ok = (F[:, 0] != F[:, 1]) & (F[:, 1] != F[:, 2]) & (F[:, 0] != F[:, 2])
F = F[ok]
key = np.sort(F, axis=1)
_, first = np.unique(key, axis=0, return_index=True)
F = F[np.sort(first)]
P = rep[F]
N = np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0]); L = np.linalg.norm(N, axis=1)
P, N = P[L > 0], N[L > 0] / L[L > 0, None]
print('grid %.2f mm -> %d triangles; bbox %s .. %s' % (g, len(P), np.round(P.reshape(-1, 3).min(0), 4), np.round(P.reshape(-1, 3).max(0), 4)))
rec = np.zeros(len(P), dtype=np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')]))
rec['n'] = N; rec['v'] = P
with open(out, 'wb') as f:
    f.write(b'AirMouse visual mesh, body FLU metres, base_link origin, nose +x'.ljust(80, b' '))
    f.write(struct.pack('<I', len(P))); f.write(rec.tobytes())
