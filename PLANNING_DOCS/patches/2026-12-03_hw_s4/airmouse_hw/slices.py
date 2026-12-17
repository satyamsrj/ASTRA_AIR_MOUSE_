import numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt, os
SCR = os.path.dirname(os.path.abspath(__file__)); C = np.load(SCR + '/cent.npy').astype(float); X, Y, Z = C.T
bands = [(0, 8), (8, 30), (30, 50), (50, 62), (62, 80), (80, 95), (95, 115), (115, 152)]
fig, ax = plt.subplots(2, 4, figsize=(28, 14))
for a, (lo, hi) in zip(ax.ravel(), bands):
    s = (Y >= lo) & (Y < hi) & (abs(X - 226) < 110) & (abs(Z - 224) < 150); k = max(1, s.sum() // 60000)
    a.scatter(X[s][::k], Z[s][::k], s=0.4, c=Y[s][::k], cmap='viridis'); a.set_title('X-Z (top), Y %d-%d' % (lo, hi), fontsize=18)
    a.set_aspect('equal'); a.set_xlim(120, 335); a.set_ylim(70, 380); a.grid(True); a.minorticks_on(); a.grid(True, which='minor', alpha=0.25)
plt.tight_layout(); plt.savefig(SCR + '/slices.png', dpi=40)
