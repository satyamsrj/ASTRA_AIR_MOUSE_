import numpy as np, os
V = np.load(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'tri.npy')).astype(float).reshape(-1, 3); vx, vy, vz = V.T
CX, CZ = 226.52, 224.37
for hx, hz in [(121.52,119.37),(331.52,329.37)]:
    dx, dz = vx-hx, vz-hz; r = np.hypot(dx, dz); out = np.array([hx-CX, hz-CZ]); out /= np.linalg.norm(out)
    away = (dx*out[0] + dz*out[1]) / np.maximum(r, 1e-9) > 0.9           # rim on the far side of the hub
    m = away & (r > 80) & (r < 140)
    h, e = np.histogram(r[m], bins=np.arange(80, 141, 2)); print('hub', (hx, hz), 'outward radial profile (r: count):', [(int(e[i]), int(h[i])) for i in range(len(h)) if h[i]])
    g = m & (r > 98); print('   guard rim r %.1f..%.1f  Y %.1f..%.1f' % (r[g].min(), r[g].max(), vy[g].min(), vy[g].max()))
