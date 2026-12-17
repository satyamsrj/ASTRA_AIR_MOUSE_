"""Slice the LiDAR region along the tilted axis d (STL mm). u = across (along -Z rotated), v = STL x."""
import numpy as np, sys
from stl_load import SCR, load
C = np.load(SCR + '/cent.npy').astype(float)
X, Y, Z = C[:, 0], C[:, 1], C[:, 2]
n, m = load()
p = np.radians(float(sys.argv[1]) if len(sys.argv) > 1 else 14.2)
idx = np.where((Y > 120) & (Z < 200) & (Z > 90) & (X > 150) & (X < 260))[0]
V = np.asarray(m['v'][idx], dtype=np.float64).reshape(-1, 3)
d = np.array([0, np.cos(p), -np.sin(p)])      # housing axis (up, leaning to -Z)
eu = np.array([0, np.sin(p), np.cos(p)])      # across, +Z side
h = V @ d; u = V @ eu; v = V[:, 0]
print('vertex count', len(h))
for lo in np.arange(np.floor(h.min()), h.max() + 1, 4):
    s = (h >= lo) & (h < lo + 4)
    if s.sum() < 10: continue
    print('h %6.1f n=%6d  u[%7.1f,%7.1f] (w %5.1f c %6.1f)  x[%6.1f,%6.1f] (w %5.1f c %6.1f)' % (lo, s.sum(), u[s].min(), u[s].max(), u[s].max() - u[s].min(), (u[s].max() + u[s].min()) / 2, v[s].min(), v[s].max(), v[s].max() - v[s].min(), (v[s].max() + v[s].min()) / 2))
