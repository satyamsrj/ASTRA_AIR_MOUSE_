"""Zoomed views of the centre body (|x-c|<60, |z-c|<120)."""
import numpy as np, matplotlib
matplotlib.use('Agg'); import matplotlib.pyplot as plt
from stl_load import SCR
C = np.load(SCR + '/cent.npy').astype(float)
X, Y, Z = C[:, 0], C[:, 1], C[:, 2]
cx, cz = 203.75, 213.67
box = (np.abs(X - cx) < 60) & (np.abs(Z - cz) < 125)
fig, ax = plt.subplots(2, 3, figsize=(24, 14))
for a, (lo, hi) in zip(ax[0], ((76, 100), (100, 125), (125, 150))):
    s = box & (Y >= lo) & (Y < hi); k = max(1, s.sum() // 80000)
    a.scatter(Z[s][::k], X[s][::k], s=0.5, c=Y[s][::k], cmap='jet'); a.set_title('Z(horiz)-X(vert) top view, y %d-%d' % (lo, hi))
    a.set_aspect('equal'); a.grid(True); a.set_xticks(np.arange(80, 350, 10), minor=True)
for a, (lo, hi) in zip(ax[1], ((-60, -20), (-20, 20), (20, 60))):
    s = box & (X - cx >= lo) & (X - cx < hi); k = max(1, s.sum() // 80000)
    a.scatter(Z[s][::k], Y[s][::k], s=0.5, c=(X[s][::k]), cmap='jet'); a.set_title('Z-Y side, x-c %d..%d' % (lo, hi))
    a.set_aspect('equal'); a.grid(True)
plt.tight_layout(); plt.savefig(SCR + '/centre.png', dpi=55)
