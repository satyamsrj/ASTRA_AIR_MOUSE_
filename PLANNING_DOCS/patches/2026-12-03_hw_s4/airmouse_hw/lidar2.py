import numpy as np, os
SCR = os.path.dirname(os.path.abspath(__file__))
C = np.load(SCR+'/cent.npy').astype(float); A = np.load(SCR+'/area.npy').astype(float); N = np.load(SCR+'/norm.npy').astype(float)
X, Y, Z = C.T
ax = np.array([0, 0.940, -0.342]); ax /= np.linalg.norm(ax)
s = (abs(X-226) < 45) & (Z > 85) & (Z < 180) & (Y > 70)
P = C[s]; t = P @ ax; top = t.max()
print('top along axis t=%.2f' % top)
cap = P[t > top - 10]; r = cap - np.outer(cap @ ax, ax); c0 = r.mean(0)
print('axis line point (perp centroid of cap):', c0.round(2), ' cap tris', len(cap))
# sphere fit of the cap for a better centre
M = np.c_[2*cap, np.ones(len(cap))]; b = (cap**2).sum(1); sol = np.linalg.lstsq(M, b, rcond=None)[0]
cen = sol[:3]; R = np.sqrt(sol[3] + cen @ cen); print('dome sphere centre', cen.round(2), 'R %.2f' % R)
# profile along the axis: radial extent of the housing per 2 mm slab (points near the axis line)
def radial(p): q = p - cen; return np.linalg.norm(q - np.outer(q @ ax, ax), axis=1)
rr = radial(P)
for tt in np.arange(top - 80, top + 1, 4):
    m = (t > tt - 2) & (t <= tt + 2) & (rr < 50)
    if m.sum(): print('  t %6.1f (top-%4.1f)  n %6d  r95 %5.1f  rmax %5.1f' % (tt, top - tt, m.sum(), np.percentile(rr[m], 95), rr[m].max()))
# faces perpendicular to the axis (normal = -ax: facing down along the axis)
for sign, name in ((-1, 'down'), (1, 'up')):
    m = (N[s] @ ax * sign > 0.99)
    tv = t[m]; h, e = np.histogram(tv, bins=np.arange(top - 90, top + 2, 1), weights=A[s][m])
    big = [(e[i], h[i]) for i in range(len(h)) if h[i] > 200]
    print('  faces facing %s along axis (t, area):' % name, [(round(a, 1), round(b)) for a, b in big])
