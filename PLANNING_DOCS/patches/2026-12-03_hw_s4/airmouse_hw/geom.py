import numpy as np, os
SCR = os.path.dirname(os.path.abspath(__file__))
C = np.load(SCR+'/cent.npy').astype(float); A = np.load(SCR+'/area.npy').astype(float); N = np.load(SCR+'/norm.npy').astype(float)
T = np.load(SCR+'/tri.npy').astype(float); V = T.reshape(-1, 3)
X, Y, Z = C.T; cx, cz = 226.52, 224.37
# B (FC) extents
m = (abs(X-226) < 30) & (Z > 118) & (Z < 225) & (Y > 44) & (Y < 62)
print('B region: X %.1f..%.1f Z %.1f..%.1f Y %.1f..%.1f' % (X[m].min(), X[m].max(), Z[m].min(), Z[m].max(), Y[m].min(), Y[m].max()))
for s, nm in ((1, 'up'), (-1, 'down')):
    q = m & (N[:,1]*s > 0.95); lv = np.round(Y*2)/2; 
    for y in np.unique(lv[q]):
        k = q & (lv == y)
        if A[k].sum() > 150: print('  B face %-4s Y %5.1f area %6.0f  X %.1f..%.1f Z %.1f..%.1f' % (nm, y, A[k].sum(), X[k].min(), X[k].max(), Z[k].min(), Z[k].max()))
# guards: rings around each hub, outer radius & heights
hubs = [(121.52,119.37),(121.52,329.37),(331.52,119.37),(331.52,329.37)]
vx, vy, vz = V.T
for hx, hz in hubs[:2]:
    r = np.hypot(vx-hx, vz-hz); ring = (r > 95) & (r < 125)
    print('hub (%.1f,%.1f): ring vertices r %.1f..%.1f (p99 %.1f), Y %.1f..%.1f' % (hx, hz, r[ring].min(), r[ring].max(), np.percentile(r[ring], 99), vy[ring].min(), vy[ring].max()))
    pr = (vy > 8) & (vy < 19) & (r < 95); print('   prop blades: tip r %.1f, Y %.1f..%.1f' % (r[pr].max(), vy[pr].min(), vy[pr].max()))
R = np.hypot(vx-cx, vz-cz); print('max radius from motor centre %.1f mm (Y at max %.1f)' % (R.max(), vy[np.argmax(R)]))
print('floor (lowest vertex) Y %.2f; landing feet' % vy.min())
