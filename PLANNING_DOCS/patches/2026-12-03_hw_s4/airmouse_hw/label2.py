import numpy as np, os, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
SCR = os.path.dirname(os.path.abspath(__file__)); C = np.load(SCR+'/cent.npy').astype(float); X, Y, Z = C.T
fig, ax = plt.subplots(1, 2, figsize=(22, 11)); k = max(1, len(C)//200000)
ax[0].scatter(X[::k], Z[::k], s=0.2, c=Y[::k], cmap='viridis')
L = [((226, 130), (20, 60), 'A  Mid-360, tilted 20 deg'), ((226, 160), (20, 175), 'B  part at height 51-57 mm, 41x65 mm'),
     ((226, 280), (300, 380), 'C  two-board stack at 45-58 mm, ~42x45 mm  (FC?)'), ((190, 320), (20, 430), 'D  99x85 mm board at 61-70 mm  (Jetson?)'),
     ((226, 235), (300, 240), 'E  6S2P cells, 95-135 mm')]
for xy, txt_xy, t in L: ax[0].annotate(t, xy, xytext=txt_xy, fontsize=12, color='red', arrowprops=dict(arrowstyle='->', color='red'))
ax[0].plot(226.5, 224.4, 'k+', ms=25, mew=2); ax[0].annotate('motor centre', (226.5, 224.4), xytext=(250, 200), fontsize=11)
ax[0].annotate('-Z end: nose?', (226, 15), fontsize=15, color='blue', ha='center')
ax[0].set_aspect('equal'); ax[0].set_title('TOP (STL X across, Z along)', fontsize=15); ax[0].set_xlim(0, 460); ax[0].set_ylim(0, 450)
s = abs(X - 226) < 50; k2 = max(1, s.sum()//150000)
ax[1].scatter(Z[s][::k2], Y[s][::k2], s=0.3, c=X[s][::k2]); ax[1].set_aspect('equal'); ax[1].set_title('SIDE (Z along, height up), |X-226|<50', fontsize=15)
for (z, y), t in (((130, 125), 'A'), ((160, 54), 'B'), ((280, 51), 'C'), ((300, 66), 'D'), ((235, 115), 'E')): ax[1].annotate(t, (z, y), fontsize=16, color='red', weight='bold')
ax[1].annotate('<- nose?', (60, 150), fontsize=14, color='blue'); ax[1].set_xlim(50, 400); ax[1].grid(True)
plt.tight_layout(); plt.savefig(SCR + '/airmouse_parts.png', dpi=60)
