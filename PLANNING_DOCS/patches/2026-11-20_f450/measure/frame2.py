import numpy as np
C=np.load('cent.npy'); A=np.load('area.npy').astype(float)
X=C[:,0]-322.55; Y=-(C[:,2]-322.55); Z=C[:,1]; R=np.hypot(X,Y)
s0=(np.abs(X)<130)&(np.abs(Y)<130)
for lo in range(50,260,6):
    s=s0&(Z>=lo)&(Z<lo+6)
    if s.sum()==0: continue
    w=A[s]
    # robust extents (1-99 pct weighted by count)
    px=np.percentile(X[s],[1,99]); py=np.percentile(Y[s],[1,99])
    print('z %3d-%3d area %7.0f x[%6.1f,%6.1f] y[%6.1f,%6.1f]  xc %.1f'%(lo,lo+6,w.sum(),px[0],px[1],py[0],py[1],(X[s]*w).sum()/w.sum()))
