"""Frame survey in STL coords (mm, Y up): Y-histogram, motor hubs, guards, gear."""
import numpy as np
from stl_load import SCR
C = np.load(SCR + '/cent.npy').astype(float); A = np.load(SCR + '/area.npy').astype(float)
X, Y, Z = C[:, 0], C[:, 1], C[:, 2]
print('== area per Y bin (all)')
h, e = np.histogram(Y, bins=np.arange(0, 230, 10), weights=A)
for hh, ee in zip(h, e): print('  y %3d-%3d %9.0f' % (ee, ee + 10, hh))
print('== motor hubs: refine centre of small-radius parts near the 4 guesses')
hubs = []
for gx, gz in ((100, 110), (310, 110), (100, 320), (310, 320)):
    cx, cz = gx, gz
    for _ in range(5):
        s = (np.hypot(X - cx, Z - cz) < 16) & (Y > 70) & (Y < 125)
        w = A[s]; cx, cz = (X[s] * w).sum() / w.sum(), (Z[s] * w).sum() / w.sum()
    s = (np.hypot(X - cx, Z - cz) < 16)
    print('  hub (%.2f, %.2f)  y[%.1f, %.1f]' % (cx, cz, Y[s].min(), Y[s].max()))
    hy, he = np.histogram(Y[s], bins=np.arange(60, 130, 2), weights=A[s])
    print('    y-hist', ' '.join('%d:%.0f' % (a, b) for a, b in zip(he, hy) if b > 20))
    hubs.append((cx, cz))
hubs = np.array(hubs); c0 = hubs.mean(0)
print('hub centre (x, z) = %.2f, %.2f; hub-to-centre %s; spacing x %.1f z %.1f' % (
    c0[0], c0[1], np.round(np.hypot(*(hubs - c0).T), 2), hubs[1, 0] - hubs[0, 0], hubs[2, 1] - hubs[0, 1]))
np.save(SCR + '/hubs.npy', hubs)
print('== guards: radial profile from each hub (outer ring radius)')
for (cx, cz) in hubs:
    r = np.hypot(X - cx, Z - cz)
    s = (r > 80) & (r < 130)
    hr, er = np.histogram(r[s], bins=np.arange(80, 130, 1), weights=A[s])
    top = er[np.argsort(hr)[-4:]]
    print('  hub (%.0f,%.0f) top radial bins %s; max r of parts within 130: %.1f; guard y range [%.1f, %.1f]' % (
        cx, cz, sorted(top), r[(r < 130) & (np.hypot(X - c0[0], Z - c0[1]) > 150)].max(),
        Y[(r > 95) & (r < 106)].min(), Y[(r > 95) & (r < 106)].max()))
R0 = np.hypot(X - c0[0], Z - c0[1])
print('max horizontal radius from hub centre: %.1f mm (vertex-centroid based)' % R0.max())
print('== lowest parts (y<15)')
s = Y < 15
for q in ((X > c0[0]) & (Z > c0[1]), (X > c0[0]) & (Z < c0[1]), (X < c0[0]) & (Z > c0[1]), (X < c0[0]) & (Z < c0[1])):
    ss = s & q
    if ss.sum(): print('   quadrant dx %.1f dz %.1f ymin %.1f n %d' % (X[ss].mean() - c0[0], Z[ss].mean() - c0[1], Y[ss].min(), ss.sum()))
