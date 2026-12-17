"""Guard ring: radial extent and height span; prop tip radius (STL mm)."""
import numpy as np
from stl_load import SCR, load
C = np.load(SCR + '/cent.npy').astype(float); A = np.load(SCR + '/area.npy').astype(float)
X, Y, Z = C[:, 0], C[:, 1], C[:, 2]
hubs = np.load(SCR + '/hubs.npy'); c0 = hubs.mean(0)
n, m = load()
for cx, cz in hubs[:1]:
    r = np.hypot(X - cx, Z - cz)
    far = ((X - cx) * (cx - c0[0]) + (Z - cz) * (cz - c0[1])) > 0      # outer half of the guard
    g = far & (r > 88) & (r < 102)
    hy, he = np.histogram(Y[g], bins=np.arange(60, 130, 1), weights=A[g])
    print('guard ring (outer half, r 88-102) y-hist:', ' '.join('%d:%.0f' % (a, b) for a, b in zip(he, hy) if b > 5))
    print('  ring r range %.1f..%.1f' % (r[g].min(), r[g].max()))
    # exact vertices for the outer half
    idx = np.where(g)[0]
    V = np.asarray(m['v'][idx], dtype=np.float64).reshape(-1, 3)
    rv = np.hypot(V[:, 0] - cx, V[:, 2] - cz)
    print('  vertex r max %.2f, y range of those vertices %.1f..%.1f' % (rv.max(), V[:, 1].min(), V[:, 1].max()))
    b = (Y > 85) & (Y < 94) & (r < 89.5) & (r > 20)
    idx = np.where(b)[0]; V = np.asarray(m['v'][idx], dtype=np.float64).reshape(-1, 3)
    rv = np.hypot(V[:, 0] - cx, V[:, 2] - cz)
    print('blade vertex r max %.2f (y %.1f..%.1f)' % (rv.max(), V[:, 1].min(), V[:, 1].max()))
    bell = (r < 18)
    hy, he = np.histogram(Y[bell], bins=np.arange(60, 130, 1), weights=A[bell])
    print('hub r<18 y-hist:', ' '.join('%d:%.0f' % (a, b) for a, b in zip(he, hy) if b > 5))
# global vertex max horizontal radius from the hub centre
V = np.asarray(m['v'][::1], dtype=np.float32).reshape(-1, 3)
R = np.hypot(V[:, 0] - c0[0], V[:, 2] - c0[1])
i = np.argmax(R); print('global max horizontal r from hub centre %.2f mm at STL (%.1f, %.1f, %.1f)' % (R[i], *V[i]))
