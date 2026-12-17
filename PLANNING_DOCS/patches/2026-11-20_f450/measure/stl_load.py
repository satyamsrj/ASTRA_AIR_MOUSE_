import numpy as np, sys, os
P = "/home/developer/NIDAR/F450  main assembly.STL"
def load():
    n = np.fromfile(P, dtype='<u4', count=1, offset=80)[0]
    dt = np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')])
    m = np.memmap(P, dtype=dt, mode='r', offset=84, shape=(n,))
    return n, m
if __name__ == '__main__':
    n, m = load()
    print('tris', n, 'size check', 84 + 50*n, os.path.getsize(P))
    v = np.asarray(m['v'][::50]).reshape(-1, 3)
    print('bbox (subsampled)', v.min(0), v.max(0))
    # save a centroid + area array for later
    V = m['v']
    C = np.empty((n, 3), np.float32); A = np.empty(n, np.float32)
    step = 2_000_000
    for i in range(0, n, step):
        t = np.asarray(V[i:i+step], dtype=np.float64)
        C[i:i+step] = t.mean(1)
        A[i:i+step] = 0.5*np.linalg.norm(np.cross(t[:,1]-t[:,0], t[:,2]-t[:,0]), axis=1)
    np.save('cent.npy', C); np.save('area.npy', A)
    print('full bbox', C.min(0), C.max(0))
