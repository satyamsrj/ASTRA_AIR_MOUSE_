"""Slice views (X-Z top view per Y band, and Z-Y side view of the centre strip) -> PNG in the scratch dir."""
import numpy as np, matplotlib
matplotlib.use('Agg'); import matplotlib.pyplot as plt
from stl_load import SCR
C = np.load(SCR + '/cent.npy').astype(float)
X, Y, Z = C[:, 0], C[:, 1], C[:, 2]
bands = [(0, 40), (40, 76), (76, 125), (125, 150), (150, 175), (175, 225)]
fig, ax = plt.subplots(2, 4, figsize=(24, 12))
for a, (lo, hi) in zip(ax.ravel(), bands):
    s = (Y >= lo) & (Y < hi); k = max(1, s.sum() // 60000)
    a.scatter(X[s][::k], Z[s][::k], s=0.3, c=Y[s][::k], cmap='viridis'); a.set_title('X-Z, y %d-%d' % (lo, hi))
    a.set_aspect('equal'); a.set_xlim(0, 410); a.set_ylim(0, 420); a.grid(True)
s = np.abs(X - 203.7) < 40; k = max(1, s.sum() // 80000)
ax[1, 2].scatter(Z[s][::k], Y[s][::k], s=0.3); ax[1, 2].set_title('Z-Y, |x-c|<40'); ax[1, 2].set_aspect('equal'); ax[1, 2].grid(True)
s = np.abs(Z - 213.7) < 40; k = max(1, s.sum() // 80000)
ax[1, 3].scatter(X[s][::k], Y[s][::k], s=0.3); ax[1, 3].set_title('X-Y, |z-c|<40'); ax[1, 3].set_aspect('equal'); ax[1, 3].grid(True)
plt.tight_layout(); plt.savefig(SCR + '/slices.png', dpi=60)
