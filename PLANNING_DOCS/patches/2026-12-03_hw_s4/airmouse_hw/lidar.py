import numpy as np, os
SCR = os.path.dirname(os.path.abspath(__file__))
C = np.load(SCR+'/cent.npy').astype(float); A = np.load(SCR+'/area.npy').astype(float); N = np.load(SCR+'/norm.npy').astype(float)
X, Y, Z = C.T
s = (abs(X-226) < 45) & (Z > 85) & (Z < 180) & (Y > 70)
print('LiDAR region tris', s.sum(), 'bbox X %.1f..%.1f Y %.1f..%.1f Z %.1f..%.1f' % (X[s].min(), X[s].max(), Y[s].min(), Y[s].max(), Z[s].min(), Z[s].max()))
# dominant flat-face normals (area weighted, rounded to 1 deg bins)
n = N[s]; a = A[s]; key = np.round(n * 50).astype(int)
u, inv = np.unique(key, axis=0, return_inverse=True); w = np.bincount(inv, weights=a)
order = np.argsort(-w)[:12]
for i in order:
    m = inv == i; nn = (n[m] * a[m, None]).sum(0); nn /= np.linalg.norm(nn)
    c = (C[s][m] * a[m, None]).sum(0) / a[m].sum()
    tilt = np.degrees(np.arctan2(nn[2], nn[1])) if abs(nn[1]) > 0.3 else float('nan')
    print('  normal (%6.3f %6.3f %6.3f) area %7.0f  centroid (%.1f %.1f %.1f)  tilt-about-X %.1f deg' % (*nn, w[i], *c, tilt))
