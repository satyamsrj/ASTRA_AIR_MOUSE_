import numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt, os
SCR = os.path.dirname(os.path.abspath(__file__)); C = np.load(SCR + '/cent.npy').astype(float); X, Y, Z = C.T
fig, ax = plt.subplots(1, 3, figsize=(30, 10))
k = max(1, len(C) // 250000)
ax[0].scatter(X[::k], Z[::k], s=0.2, c=Y[::k], cmap='viridis'); ax[0].set_title('TOP? X-Z coloured by Y')
ax[1].scatter(X[::k], Y[::k], s=0.2, c=Z[::k], cmap='viridis'); ax[1].set_title('X-Y coloured by Z')
ax[2].scatter(Z[::k], Y[::k], s=0.2, c=X[::k], cmap='viridis'); ax[2].set_title('Z-Y coloured by X')
for a in ax: a.set_aspect('equal'); a.grid(True); a.minorticks_on(); a.grid(True, which='minor', alpha=0.2)
plt.tight_layout(); plt.savefig(SCR + '/views.png', dpi=45)
