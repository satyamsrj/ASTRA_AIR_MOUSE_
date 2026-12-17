import numpy as np, os, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
SCR = os.path.dirname(os.path.abspath(__file__))
C = np.load(SCR+'/cent.npy').astype(float); A = np.load(SCR+'/area.npy').astype(float); X, Y, Z = C.T
hubs = []
for qx in (120, 330):
    for qz in (120, 330):
        m = (abs(X-qx) < 20) & (abs(Z-qz) < 20) & (Y > 18) & (Y < 34)   # motor bells between props and arm
        hubs.append([np.average(X[m], weights=A[m]), np.average(Z[m], weights=A[m])])
hubs = np.array(hubs); cx, cz = hubs.mean(0); print('hubs (X,Z):', hubs.round(2).tolist()); print('hub centre X %.2f Z %.2f; half-spacing X %.2f Z %.2f' % (cx, cz, *(np.ptp(hubs, 0)/2)))
r = np.hypot(X-cx, Z-cz); print('max horizontal radius from centre %.1f mm' % r.max())
for (hx, hz) in hubs[:1]:
    rr = np.hypot(X-hx, Z-hz); pm = (Y > 8) & (Y < 18)
    print('prop blade tip radius about hub %.1f mm (Y 8-18); guard ring radius %.1f mm' % (rr[pm & (rr < 100)].max(), np.percentile(rr[(rr > 95) & (rr < 120)], 50)))
print('prop plane Y %.1f..%.1f, arm plate Y 35-42, lowest point Y %.1f' % (Y[(Y>8)&(Y<18)].min(), Y[(Y>8)&(Y<18)].max(), Y.min()))
# labelled top view
fig, ax = plt.subplots(figsize=(12, 12)); k = max(1, len(C)//200000)
ax.scatter(X[::k], Z[::k], s=0.2, c=Y[::k], cmap='viridis')
lab = [((226, 128), 'A  Mid-360 (tilted 20 deg toward -Z)'), ((226, 158), 'B  plate/box Y 51-57 (X 206-247, Z 126-191)'),
       ((226, 280), 'C  stack Y 45-58 (X 205-247, Z 257-302)'), ((226, 305), 'D  board Y 61-70, 99x85 mm (Jetson?)'), ((226, 235), 'E  6S2P cells Y 95-135')]
for (x, z), t in lab: ax.annotate(t, (x, z), xytext=(x+60, z+(15 if t[0] in 'AC' else -15)), fontsize=11, color='red', arrowprops=dict(arrowstyle='->', color='red'))
ax.annotate('-Z  (nose? LiDAR end)', (226, 40), fontsize=14, color='blue', ha='center')
ax.plot(cx, cz, 'r+', ms=20); ax.set_aspect('equal'); ax.set_title('Air_Mouse.STL top view (X-Z, Y up)'); ax.grid(True)
plt.tight_layout(); plt.savefig(SCR + '/labelled_top.png', dpi=70)
