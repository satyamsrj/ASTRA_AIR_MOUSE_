import sys, math, numpy as np, io, contextlib
sys.path.insert(0, '.')
import test_flight_envelope_guard as T
class X(T.GuardLogicTest):
    def runTest(self): pass
x = X()
def door_pts_world(half_w=0.475, wall_y=1.0, thick=0.15, step=0.025):
    xs = np.arange(-2.0, 2.0 + 1e-9, step); xs = xs[np.abs(xs) >= half_w]
    ys = np.arange(wall_y, wall_y + thick + 1e-9, step)
    faces = [np.stack([xs, np.full_like(xs, wall_y)], 1), np.stack([xs, np.full_like(xs, wall_y + thick)], 1)]
    for sx in (-half_w, half_w):
        faces.append(np.stack([np.full_like(ys, sx), ys], 1))
    return np.concatenate(faces)
def run(margin, off=0.0, v=0.5, steps=600):
    x.setUp(); x.smooth_on(True, ws2=True); x.g.clearance_fit_margin_m = margin
    W = door_pts_world()
    def scan(p):
        b = np.stack([W[:, 1] - p[1], -(W[:, 0] - p[0])], 1)
        r = np.hypot(b[:, 0], b[:, 1]); x.scan_pts(b[(r >= 0.2) & (r <= 2.0)])
    walls = lambda p: [('x', float(np.hypot(W[:, 0] - p[0], W[:, 1] - p[1]).min()))]
    fuel = lambda t, p: ((off, p[1] + 0.4), (0.0, v))
    with contextlib.redirect_stderr(io.StringIO()):
        r = x.closed_loop(fuel, walls, (0.0, v), steps, scan_fn=scan, noise=0.0)
    x.tearDown(); return r['dmin'], r['sent'][-1]
for m in (0.0, 0.12):
    for off in (0.0, 0.03, 0.06):
        print(m, off, run(m, off))
