"""Mid-360: exact tilt from the flat faces, then slice along the axis to find bottom face, top, centre."""
import numpy as np
from stl_load import SCR, load
C = np.load(SCR + '/cent.npy').astype(float); A = np.load(SCR + '/area.npy').astype(float)
N = np.load(SCR + '/norm.npy').astype(float)
X, Y, Z = C[:, 0], C[:, 1], C[:, 2]
s = (Y > 150) & (Z < 190)
for ref in ((0, 0.95, -0.25), (0, -0.95, 0.25), (0, 0.25, 0.95), (0, -0.25, -0.95)):
    ref = np.array(ref) / np.linalg.norm(ref)
    f = s & (N @ ref > 0.995)
    w = A[f]; mn = (N[f] * w[:, None]).sum(0); mn /= np.linalg.norm(mn)
    print('faces ~%s: n=%d area %.0f mean normal (%.4f %.4f %.4f) tilt from +Y/-Y about X: %.2f deg' % (
        np.round(ref, 2), f.sum(), w.sum(), *mn, np.degrees(np.arctan2(-mn[2], mn[1])) if mn[1] > 0 else np.degrees(np.arctan2(mn[2], -mn[1]))))
