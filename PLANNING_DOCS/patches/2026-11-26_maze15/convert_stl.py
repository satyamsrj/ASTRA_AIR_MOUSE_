"""Convert the user's maze STL (mm, Y up) to metres, Z up, for Gazebo.

(x, y, z)_mm  ->  (x, -z, y) / 1000  : a +90 deg rotation about X (proper rotation, det +1),
so facet winding / outward normals stay valid. Mesh-z = 15 m (the side with the opening)
becomes y = -15 m (the SOUTH side). Vertices snapped to 0.1 mm to drop float32 noise.
"""
import struct, sys
import numpy as np
src, dst = sys.argv[1], sys.argv[2]
d = open(src, 'rb').read()
n = struct.unpack('<I', d[80:84])[0]
assert len(d) == 84 + 50 * n, 'not a clean binary STL'
rec = np.frombuffer(d[84:], dtype=np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]))
V = np.array(rec['v'], dtype=float).reshape(-1, 3, 3)
R = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]], float)   # Rx(+90)
assert abs(np.linalg.det(R) - 1) < 1e-12
W = np.round((V @ R.T) / 1000.0, 4)
N = np.cross(W[:, 1] - W[:, 0], W[:, 2] - W[:, 0])
a = np.linalg.norm(N, axis=1)
assert (a > 1e-10).all(), 'degenerate facet after snapping'
N /= a[:, None]
# winding check against the source's stored normals, rotated
n0 = np.array(rec['n'], dtype=float) @ R.T
agree = (np.einsum('ij,ij->i', N, n0) > 0.9).mean()
hdr = b'NIDAR maze15 arena: metres, Z up (from "Arena 15x15m New.STL", mm, Y up)'
hdr = hdr[:80].ljust(80, b' ')
out = np.zeros(n, dtype=rec.dtype)
out['n'] = N.astype('<f4'); out['v'] = W.reshape(-1, 9).astype('<f4')
open(dst, 'wb').write(hdr + struct.pack('<I', n) + out.tobytes())
P = W.reshape(-1, 3)
print('facets', n, 'normals agreeing with source', '%.3f' % agree)
print('bbox min', P.min(0), 'max', P.max(0))
