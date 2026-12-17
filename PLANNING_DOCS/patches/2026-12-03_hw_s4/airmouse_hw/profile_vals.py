import numpy as np, os, sys, math, copy, yaml
SCR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, '/home/developer/NIDAR/catkin_ws/src/nidar_config/scripts'); import apply_mission_config as amc
C = np.load(SCR+'/cent.npy').astype(float); A = np.load(SCR+'/area.npy').astype(float); N = np.load(SCR+'/norm.npy').astype(float)
V = np.load(SCR+'/tri.npy').astype(float).reshape(-1, 3); X, Y, Z = C.T
CX, CZ, YB = 226.52, 224.37, 52.5                     # motor centre (STL X, Z); FC board centre height
ax = np.array([0, 0.940, -0.342]); ax /= np.linalg.norm(ax)
s = (abs(X-226) < 45) & (Z > 85) & (Z < 180) & (Y > 70); t = C @ ax
cap = C[s & (t > t[s].max() - 10)]; c0 = (cap - np.outer(cap @ ax, ax)).mean(0)
dn = s & (N @ ax < -0.99) & (t > 40.5) & (t < 42.5); tb = np.average(t[dn], weights=A[dn])
O = c0 + (tb + 47.0) * ax
tilt = math.degrees(math.atan2(-ax[2], ax[1]))
print('LiDAR bottom face t %.2f (area %.0f), optical origin STL %s, tilt %.2f deg' % (tb, A[dn].sum(), O.round(2), tilt))
def bl(p): return (-(p[2]-CZ)/1000, -(p[0]-CX)/1000, (p[1]-YB)/1000)
ox, oy, oz = bl(O); print('optical origin in base_link: x %.4f y %.4f z %.4f' % (ox, oy, oz))
fc = (226.5, 52.5, 173.0); print('FC (B) centre in base_link: x %.4f y %.4f z %.4f' % bl(np.array(fc)))
print('Jetson (D) centre in base_link: x %.4f y %.4f z %.4f' % bl(np.array([226.6, 66.0, 304.0])))
vx, vy, vz = V.T
hubs = [(121.52,119.37),(121.52,329.37),(331.52,119.37),(331.52,329.37)]
gr, gtop = [], []
for hx, hz in hubs:
    r = np.hypot(vx-hx, vz-hz); ring = (r > 95) & (r < 112) & (vy < 50); gr.append(r[ring].max()); gtop.append(vy[ring].max())
print('guard outer r about hub %.1f mm, guard top Y %.1f (z %.4f in base_link)' % (max(gr), max(gtop), (max(gtop)-YB)/1000))
print('floor Y %.2f -> base_link %.4f m above the feet' % (vy.min(), (YB - vy.min())/1000))
cfg = yaml.safe_load(open(amc.CONFIG))['nidar']
m3 = copy.deepcopy(cfg['lidar_mid360']); m3.update(mount_height=round(oz, 4), mount_x=round(ox, 4), mount_y=0.0, mount_pitch_deg=round(tilt, 1))
bx, by, bz = amc.mid360_body(m3); print('odometry body (Mid-360 IMU) in base_link: %.5f %.5f %.5f -> EKF2_EV_POS %.5f %.5f %.5f' % (bx, by, bz, bx, -by, -bz))
h = 0.105; R = max(gr)/1000
reach = max(math.hypot(sx*h - bx, sy*h - by) for sx in (-1, 1) for sy in (-1, 1)) + R
print('reach from odometry body: %.4f m; from base_link: %.4f m; inflation margin 0.40 - reach = %.4f' % (reach, math.hypot(h, h) + R, 0.40 - reach))
