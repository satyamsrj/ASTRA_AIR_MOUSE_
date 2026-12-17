"""AirMouse mass budget, CoM and inertia (ASSUMED masses: the STL has none; total 2.80 kg as the F450).
Positions measured from AirMouse.STL, body FLU, nose = STL -Z (see airmouse_notes.md):
    x = -(Z - 213.67) mm, y = -(X - 203.75) mm, z = Y - 1.1 mm (above the gear feet = ground)."""
import numpy as np
h = 0.1048                       # hub offset per axis (hubs 0.1482 m from centre)
G = 0.0011                       # STL y of the gear feet
def zg(y_mm): return y_mm / 1000.0 - G
# (name, mass kg, centre (x, y, z above ground) m, box dims m or None, kind)
#   kind: 'base' -> base_link inertial;  'link' -> its own SDF link (not in base_link)
C = [
    ('battery (ASSUMED in the under-frame bay, STL y 20-80; slid 19 mm aft so the vehicle CoM sits on the thrust centre, as a builder balances it)', 0.88, (-0.0191, 0.0, zg(50)), (0.069, 0.063, 0.055), 'base'),
    ('companion computer / top-rear box (STL y 145-178)',     0.30, (-0.061, 0.0, zg(162)), (0.080, 0.095, 0.033), 'base'),
    ('LiDAR bracket (14.2 deg plate)',                        0.06, (0.069, 0.0, zg(156)), (0.09, 0.07, 0.008), 'base'),
    ('FC + ESCs + wiring + receivers',                        0.21, (0.0, 0.0, zg(127)), (0.09, 0.045, 0.02), 'base'),
    ('frame plates + arms (STL y 110-120) + misc',            0.36, (0.0, 0.0, zg(116)), (0.225, 0.09, 0.01), 'base'),
    ('under-frame bay / gear struts',                         0.10, (0.0, 0.0, zg(50)), (0.069, 0.063, 0.055), 'base'),
]
C += [('gear foot', 0.025, (sx * 0.055, sy * 0.055, zg(20)), None, 'base') for sx in (1, -1) for sy in (1, -1)]
C += [('motor (inverted, STL y 95-120)', 0.050, (sx * h, sy * h, zg(108)), None, 'base') for sx in (1, -1) for sy in (1, -1)]
# prop guard: two rings (y 76-80 and 109-113), r 0.094 mean; thin-ring inertia added below
GUARD_M, GUARD_R = 0.040, 0.094
C += [('prop guard', GUARD_M, (sx * h, sy * h, zg(98)), None, 'guard') for sx in (1, -1) for sy in (1, -1)]
# separate SDF links (masses as in the F450 SDF)
C += [('prop (rotor link)', 0.010, (sx * h, sy * h, zg(90)), None, 'link') for sx in (1, -1) for sy in (1, -1)]
C += [('Mid-360 (link)', 0.265, (0.0761, 0.0, zg(189.0)), (0.065, 0.065, 0.060), 'link'),
      ('A8 mini camera (link, PLACEMENT ASSUMED)', 0.095, (0.105, 0.0043, zg(112) - 0.0113 - 0.035), None, 'link'),
      ('FC imu_link', 0.015, (0.0, 0.0, zg(127)), None, 'link'),
      ('MTF-01P flow + range (links)', 0.015, (0.0456, 0.0, zg(104)), None, 'link')]
M = sum(c[1] for c in C)
com = sum(c[1] * np.array(c[2]) for c in C) / M
print('total mass %.3f kg  vehicle CoM (x, y, z above ground) %s' % (M, np.round(com, 4)))
base = [c for c in C if c[4] in ('base', 'guard')]
mb = sum(c[1] for c in base); cb = sum(c[1] * np.array(c[2]) for c in base) / mb
I = np.zeros(3)
for n, m, p, d, kind in base:
    q = np.array(p) - cb
    I += m * np.array([q[1]**2 + q[2]**2, q[0]**2 + q[2]**2, q[0]**2 + q[1]**2])
    if d: a, b, c = d; I += m / 12 * np.array([b*b + c*c, a*a + c*c, a*a + b*b])
    if kind == 'guard': I += m * GUARD_R**2 * np.array([0.5, 0.5, 1.0])
print('base_link mass %.3f, its CoM %s, inertial offset from vehicle CoM %s' % (mb, np.round(cb, 4), np.round(cb - com, 4)))
print('base_link I about its CoM: ixx %.5f iyy %.5f izz %.5f' % tuple(I))
# whole-vehicle inertia about the vehicle CoM (for the gain scaling)
It = np.zeros(3)
for n, m, p, d, kind in C:
    q = np.array(p) - com
    It += m * np.array([q[1]**2 + q[2]**2, q[0]**2 + q[2]**2, q[0]**2 + q[1]**2])
    if d: a, b, c = d; It += m / 12 * np.array([b*b + c*c, a*a + c*c, a*a + b*b])
    if kind == 'guard': It += m * GUARD_R**2 * np.array([0.5, 0.5, 1.0])
print('vehicle I about vehicle CoM: ixx %.5f iyy %.5f izz %.5f' % tuple(It))
