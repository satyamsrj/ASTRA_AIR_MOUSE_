import numpy as np, os, sys
P = "/home/developer/NIDAR/Air_Mouse.STL"; SCR = os.path.dirname(os.path.abspath(__file__))
if __name__ == '__main__':
    n = int(np.fromfile(P, dtype='<u4', count=1, offset=80)[0])
    dt = np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')])
    t = np.asarray(np.memmap(P, dtype=dt, mode='r', offset=84, shape=(n,))['v'], dtype=np.float64)
    C = t.mean(1); cr = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]); A = 0.5 * np.linalg.norm(cr, axis=1)
    np.save(SCR + '/cent.npy', C.astype(np.float32)); np.save(SCR + '/area.npy', A.astype(np.float32))
    np.save(SCR + '/norm.npy', (cr / (2 * A[:, None] + 1e-12)).astype(np.float32)); np.save(SCR + '/tri.npy', t.astype(np.float32))
    v = t.reshape(-1, 3); print('tris', n, 'bbox', v.min(0).round(1), v.max(0).round(1), 'centre', ((v.min(0)+v.max(0))/2).round(1))
    h, e = np.histogram(C[:, 1], bins=30, weights=A); print('area by Y (mm):'); [print('  %6.1f-%6.1f %8.0f' % (e[i], e[i+1], h[i])) for i in range(30)]
