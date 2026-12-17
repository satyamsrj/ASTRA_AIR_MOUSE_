"""Mid-360 bottom/top along the 14.2 deg axis and its optical origin in STL mm (+47 mm above bottom)."""
import numpy as np
from stl_load import SCR, load
C = np.load(SCR + '/cent.npy').astype(float); A = np.load(SCR + '/area.npy').astype(float)
N = np.load(SCR + '/norm.npy').astype(float)
n, m = load()
p = np.radians(14.2)
d = np.array([0, np.cos(p), -np.sin(p)]); eu = np.array([0, np.sin(p), np.cos(p)])
h = C @ d; u = C @ eu; x = C[:, 0]
foot = (np.abs(u - 179.7) < 33) & (np.abs(x - 203.7) < 33) & (C[:, 1] > 120)
for sgn, name in ((1, '+d (upward) faces'), (-1, '-d (downward) faces')):
    f = foot & (N @ d * sgn > 0.999)
    hh, ee = np.histogram(h[f], bins=np.arange(100, 190, 0.5), weights=A[f])
    print(name, ' '.join('%.1f:%.0f' % (a, b) for a, b in zip(ee, hh) if b > 100))
idx = np.where(foot & (h > 118))[0]
V = np.asarray(m['v'][idx], dtype=np.float64).reshape(-1, 3)
print('housing vertex h max %.2f' % (V @ d).max())
