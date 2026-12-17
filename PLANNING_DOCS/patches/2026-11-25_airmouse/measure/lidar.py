"""Mid-360 housing: find its axis from flat-face normals, then its faces along the axis (STL mm)."""
import numpy as np
from stl_load import SCR
C = np.load(SCR + '/cent.npy').astype(float); A = np.load(SCR + '/area.npy').astype(float)
N = np.load(SCR + '/norm.npy').astype(float)
X, Y, Z = C[:, 0], C[:, 1], C[:, 2]
c0 = np.load(SCR + '/hubs.npy').mean(0)
reg = (Y > 140)
print('region y>140: bbox x[%.1f,%.1f] y[%.1f,%.1f] z[%.1f,%.1f]' % (X[reg].min(), X[reg].max(), Y[reg].min(), Y[reg].max(), Z[reg].min(), Z[reg].max()))
# top-most part: dome
s = Y > 195
print('y>195: x[%.1f,%.1f] z[%.1f,%.1f]; top point y %.1f at x %.1f z %.1f' % (X[s].min(), X[s].max(), Z[s].min(), Z[s].max(), Y.max(), X[np.argmax(Y)], Z[np.argmax(Y)]))
# area-weighted normal clusters in the dome neighbourhood
s = (Y > 150) & (Z < c0[1] - 20)
print('lidar-side region (y>150, z<c-20): x[%.1f,%.1f] y[%.1f,%.1f] z[%.1f,%.1f] area %.0f' % (X[s].min(), X[s].max(), Y[s].min(), Y[s].max(), Z[s].min(), Z[s].max(), A[s].sum()))
# histogram of normal directions (big flat faces)
n = N[s]; a = A[s]
# quantise normals
q = np.round(n * 20).astype(int)
keys, inv = np.unique(q, axis=0, return_inverse=True)
w = np.bincount(inv.ravel(), weights=a)
for i in np.argsort(w)[-12:][::-1]:
    k = keys[i] / 20.0
    print('  normal ~ (%5.2f %5.2f %5.2f) area %7.0f' % (k[0], k[1], k[2], w[i]))
