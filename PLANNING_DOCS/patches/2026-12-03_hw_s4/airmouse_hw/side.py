import numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt, os
SCR = os.path.dirname(os.path.abspath(__file__)); C = np.load(SCR + '/cent.npy').astype(float); X, Y, Z = C.T
fig, ax = plt.subplots(3, 1, figsize=(26, 24))
s = (abs(X - 226) < 6); k = max(1, s.sum() // 90000)
ax[0].scatter(Z[s][::k], Y[s][::k], s=1, c=X[s][::k]); ax[0].set_title('Z-Y section |X-226|<6', fontsize=20)
s = (abs(X - 226) < 45) & (Y < 70); k = max(1, s.sum() // 90000)
ax[1].scatter(Z[s][::k], Y[s][::k], s=1, c=X[s][::k]); ax[1].set_title('Z-Y, |X-226|<45, Y<70 (lower body)', fontsize=20)
s = (abs(Z - 135) < 40) & (Y > 60); k = max(1, s.sum() // 90000)
ax[2].scatter(X[s][::k], Y[s][::k], s=1, c=Z[s][::k]); ax[2].set_title('X-Y, |Z-135|<40, Y>60 (LiDAR seen from the front)', fontsize=20)
for a in ax: a.set_aspect('equal'); a.grid(True); a.minorticks_on(); a.grid(True, which='minor', alpha=0.3)
ax[0].set_xlim(60, 390); ax[1].set_xlim(60, 390); ax[2].set_xlim(150, 300)
plt.tight_layout(); plt.savefig(SCR + '/side.png', dpi=38)
