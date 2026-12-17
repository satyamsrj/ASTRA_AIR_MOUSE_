import sys, math, numpy as np, io, contextlib
sys.path.insert(0, '/home/developer/NIDAR/catkin_ws/src/nidar_safety/test')
import test_flight_envelope_guard as T
feg = T.feg; clr = feg.clr; rospy = T.rospy
class X(T.GuardLogicTest):
    def runTest(self): pass
    def on(self, ws2, rear=False, items={}):
        cfg = self.smooth_on(True, rear=rear)
        for k in feg.FlightEnvelopeGuard._WS2_PARAMS:
            setattr(self.g, k, cfg[k])
        self.g.clearance_ws2_enable = ws2
        for k, v in items.items(): setattr(self.g, k, v)
    def loop(self, fuel, walls_fn, v0, steps, noise=0.0, vnoise=0.0, seed=1):
        g = self.g; rng = np.random.default_rng(seed)
        p, v, ar = np.zeros(2), np.array(v0, dtype=float), np.zeros(2)
        dmin, A, P = 9.0, [], []
        for i in range(steps):
            self.t += 0.01
            g.last_vision_time = g.last_range_time = rospy.Time.from_sec(self.t)
            self.world_pose(p[0], p[1], 1.5)
            vm = v + (rng.uniform(-vnoise, vnoise, 2) if vnoise else 0.0)
            self.set_vel(vm[1], -vm[0])
            walls = walls_fn(p); dmin = min(dmin, min(d for _, d in walls))
            if i % 10 == 0:
                self.scan_pts(self.walls_body(walls, rng, noise))
            pf, vf = fuel(i * 0.01, p)
            m = self.cmd(pf[0], pf[1], 1.5); m.velocity.x, m.velocity.y = vf[1], -vf[0]
            g.fuel_cb(m)
            t = self.all_sent[-1]
            psp = np.array([-t.position.y, t.position.x]); vff = np.array([-t.velocity.y, t.velocity.x]); aff = np.array([-t.acceleration_or_force.y, t.acceleration_or_force.x])
            a = aff + 1.8 * (vff + 0.95 * (psp - p) - v)
            n = math.hypot(*a)
            if n > 4.6: a = a * 4.6 / n
            ar += (a - ar) * 0.01 / 0.06; v = v + ar * 0.01; p = p + v * 0.01
            A.append(ar.copy()); P.append(p.copy())
        A = np.array(A); j = np.diff(A, axis=0) / 0.01
        k = np.ones(20) / 20
        js = np.stack([np.convolve(j[:, 0], k, 'same'), np.convolve(j[:, 1], k, 'same')], 1)
        return dict(dmin=dmin, jrms=float(np.sqrt(np.mean((js ** 2).sum(1)))), prog=float(P[-1][1] - P[0][1]))
x = X()
def run(ws2, scen, items={}, seed=3):
    x.setUp(); x.on(ws2, items=items)
    with contextlib.redirect_stderr(io.StringIO()):
        r = x.loop(*scen, seed=seed)
    x.tearDown(); return r
w = 2 * math.pi * 0.3
def corridor(half):
    return (lambda t, p: ((0.12 * math.sin(w * t), p[1] + 0.3), (0.12 * w * math.cos(w * t), 0.5)),
            lambda p: [('right', half - p[0]), ('left', half + p[0])], (0.0, 0.5), 800, 0.02, 0.05)
def along(dw):
    return (lambda t, p: ((p[0] + 0.03, p[1] + 0.4), (0.0, 0.6)), lambda p: [('right', dw - p[0])], (0.0, 0.6), 600, 0.02, 0.03)
def approach(ang, v0=1.0):
    a = math.radians(ang); u = np.array([math.sin(a), math.cos(a)])
    return (lambda t, p: (tuple(p + 0.5 * u), tuple(v0 * u)), lambda p: [('front', 1.33 - p[1])], tuple(v0 * u), 500, 0.02, 0.03)
def weave_wall(dw):   # FUEL weaving toward/away from one wall
    return (lambda t, p: ((p[0] + 0.2 + 0.12 * math.sin(math.pi * t), p[1] + 0.5), (0.0, 0.5)), lambda p: [('right', dw - p[0])], (0.0, 0.5), 800, 0.02, 0.03)
SC = {'corr0.60': corridor(0.6), 'corr0.55': corridor(0.55), 'corr0.50': corridor(0.5), 'along0.5': along(0.5), 'weave0.6': weave_wall(0.6), 'appr0': approach(0), 'appr30': approach(30), 'appr60': approach(60)}
if __name__ == '__main__':
    V = {'old': (False, {}), 'new': (True, {})}
    for name, sc in SC.items():
        print('%-9s ' % name + ' | '.join('%s d=%.3f j=%.2f' % (k, r['dmin'], r['jrms']) for k, (w2, it) in V.items() for r in [run(w2, sc, it)]))
