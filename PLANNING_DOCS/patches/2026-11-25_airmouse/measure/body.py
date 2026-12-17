"""Centre body layers: area per STL-y band and its x/z extent (|x-c|<60, |z-c|<125), STL mm."""
import numpy as np
from stl_load import SCR
C = np.load(SCR + '/cent.npy').astype(float); A = np.load(SCR + '/area.npy').astype(float)
X, Y, Z = C[:, 0], C[:, 1], C[:, 2]
cx, cz = 203.75, 213.67
box = (np.abs(X - cx) < 60) & (np.abs(Z - cz) < 125)
for lo in range(0, 225, 5):
    s = box & (Y >= lo) & (Y < lo + 5)
    if A[s].sum() < 50: continue
    px = np.percentile(X[s], [1, 99]); pz = np.percentile(Z[s], [1, 99])
    print('y %3d-%3d area %7.0f  x[%6.1f,%6.1f]  z[%6.1f,%6.1f]  zc(area) %.1f' % (lo, lo + 5, A[s].sum(), px[0], px[1], pz[0], pz[1], (Z[s] * A[s]).sum() / A[s].sum()))
