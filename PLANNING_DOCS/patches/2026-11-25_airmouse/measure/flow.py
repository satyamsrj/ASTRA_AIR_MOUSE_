"""MTF-01P under the frame: the two round apertures near STL (x 199/209, z 168) and the lens face height."""
import numpy as np
from stl_load import SCR, load
C = np.load(SCR + '/cent.npy').astype(float); A = np.load(SCR + '/area.npy').astype(float)
N = np.load(SCR + '/norm.npy').astype(float)
X, Y, Z = C[:, 0], C[:, 1], C[:, 2]
n, m = load()
s = (np.abs(X - 204) < 25) & (np.abs(Z - 168) < 25) & (Y > 90) & (Y < 113)
idx = np.where(s)[0]; V = np.asarray(m['v'][idx], dtype=np.float64).reshape(-1, 3)
print('unit bbox x[%.1f,%.1f] y[%.1f,%.1f] z[%.1f,%.1f]' % (V[:, 0].min(), V[:, 0].max(), V[:, 1].min(), V[:, 1].max(), V[:, 2].min(), V[:, 2].max()))
f = s & (N[:, 1] < -0.99)
hh, ee = np.histogram(Y[f], bins=np.arange(90, 114, 0.5), weights=A[f])
print('downward faces y:', ' '.join('%.1f:%.0f' % (a, b) for a, b in zip(ee, hh) if b > 2))
for x0 in (199, 209):
    cx, cz = x0, 168.
    for _ in range(6):
        q = (np.hypot(X - cx, Z - cz) < 5) & s
        w = A[q]; cx, cz = (X[q] * w).sum() / w.sum(), (Z[q] * w).sum() / w.sum()
    q = (np.hypot(X - cx, Z - cz) < 5) & s
    print('aperture centre x %.2f z %.2f, its parts y %.1f..%.1f' % (cx, cz, Y[q].min(), Y[q].max()))
# anything else facing forward (-Z) or down in the body: camera candidates
f = (N[:, 2] < -0.99) & (Y > 20) & (np.abs(X - 204) < 60) & (Z < 130)
print('forward(-Z)-facing flat faces in front region: area %.0f' % A[f].sum())
if f.sum():
    hz, ez = np.histogram(Z[f], bins=np.arange(90, 140, 2), weights=A[f]); print('  z:', ' '.join('%d:%.0f' % (a, b) for a, b in zip(ez, hz) if b > 20))
