"""Prop plane / prop radius / guard rings around one hub (STL mm)."""
import numpy as np
from stl_load import SCR
C = np.load(SCR + '/cent.npy').astype(float); A = np.load(SCR + '/area.npy').astype(float)
X, Y, Z = C[:, 0], C[:, 1], C[:, 2]
hubs = np.load(SCR + '/hubs.npy'); c0 = hubs.mean(0)
for cx, cz in hubs:
    r = np.hypot(X - cx, Z - cz); far = np.hypot(X - c0[0], Z - c0[1]) > np.hypot(cx - c0[0], cz - c0[1]) - 5
    # blades: 30 < r < 92, thin in y
    s = (r > 30) & (r < 92) & far
    hy, he = np.histogram(Y[s], bins=np.arange(60, 130, 1), weights=A[s])
    print('hub (%.0f,%.0f) outer-half blade/guard y-hist:' % (cx, cz), ' '.join('%d:%.0f' % (a, b) for a, b in zip(he, hy) if b > 30))
    # prop blade tips: points within y 84-94 with r<93
    sb = (r < 93) & (Y > 84) & (Y < 95)
    print('   max r in y 84-95 with r<93: %.1f' % r[sb].max())
    for ylo, yhi in ((75, 82), (82, 86), (86, 95), (95, 110), (110, 122)):
        ss = (Y >= ylo) & (Y < yhi) & (r < 130) & far
        if ss.sum():
            hr, er = np.histogram(r[ss], bins=np.arange(0, 130, 2), weights=A[ss])
            print('   y %3d-%3d r-hist(top) %s  rmax %.1f' % (ylo, yhi, ' '.join('%d:%.0f' % (er[i], hr[i]) for i in np.argsort(hr)[-5:]), r[ss].max()))
    break
# blades for all hubs: maximum blade tip radius = max r among y 86-92 inside 92 mm
