import numpy as np, os
SCR = os.path.dirname(os.path.abspath(__file__))
C = np.load(SCR+'/cent.npy').astype(float); A = np.load(SCR+'/area.npy').astype(float); N = np.load(SCR+'/norm.npy').astype(float)
X, Y, Z = C.T
# face-down surfaces in the body core, below the arm plate top, excluding prop discs (Y 8-18)
s = (N[:,1] < -0.95) & (abs(X-226) < 60) & (abs(Z-225) < 125) & (Y > 18) & (Y < 70)
print('face-down area by Y level (mm^2), body core:')
for y in np.unique(np.round(Y[s])):
    m = s & (np.round(Y) == y)
    if A[m].sum() > 150:
        print('  Y %5.1f  area %7.0f  X %6.1f..%6.1f  Z %6.1f..%6.1f' % (y, A[m].sum(), X[m].min(), X[m].max(), Z[m].min(), Z[m].max()))
# small isolated parts: cluster face-down triangles Y 18-40 in 4 mm grid
s2 = (abs(X-226) < 70) & (abs(Z-225) < 130) & (Y > 18) & (Y < 34)
P = C[s2]; print('triangles Y 18-34 in core:', len(P))
if len(P):
    g = np.round(P[:, [0, 2]] / 4).astype(int); keys, inv = np.unique(g, axis=0, return_inverse=True)
    print('  X-Z occupied cells (4 mm):', len(keys)); 
    xs, zs = keys[:,0]*4, keys[:,1]*4
    for zz in range(int(zs.min()), int(zs.max())+1, 20):
        row = xs[(zs >= zz) & (zs < zz+20)]
        if len(row): print('   Z %d-%d: X %s' % (zz, zz+20, np.unique((row//10)*10)))
