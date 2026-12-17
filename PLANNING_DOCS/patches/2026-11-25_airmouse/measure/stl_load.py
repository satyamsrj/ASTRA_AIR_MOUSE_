"""AirMouse.STL loader (binary, mm, Y up). Writes cent.npy / area.npy / norm.npy to the scratch dir."""
import numpy as np, os, sys
P = "/home/developer/NIDAR/AirMouse.STL"
SCR = os.environ.get('AM_SCR', '/tmp/claude-1000/-home-developer-NIDAR/19d05aae-c8cb-47ad-b936-bc4065a72f85/scratchpad/am')
def load():
    n = int(np.fromfile(P, dtype='<u4', count=1, offset=80)[0])
    dt = np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')])
    m = np.memmap(P, dtype=dt, mode='r', offset=84, shape=(n,))
    return n, m
if __name__ == '__main__':
    os.makedirs(SCR, exist_ok=True)
    n, m = load()
    print('tris', n, 'size check', 84 + 50 * n, os.path.getsize(P))
    t = np.asarray(m['v'], dtype=np.float64)
    C = t.mean(1); cr = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    A = 0.5 * np.linalg.norm(cr, axis=1); N = cr / (2 * A[:, None] + 1e-12)
    np.save(SCR + '/cent.npy', C.astype(np.float32)); np.save(SCR + '/area.npy', A.astype(np.float32))
    np.save(SCR + '/norm.npy', N.astype(np.float32))
    v = t.reshape(-1, 3)
    print('bbox', v.min(0), v.max(0), 'centre', (v.min(0) + v.max(0)) / 2)
