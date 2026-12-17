import numpy as np
from stl_load import load
n,m=load()
C=np.load('cent.npy'); A=np.load('area.npy')
X=C[:,0]-322.55; Y=-(C[:,2]-322.55); Z=C[:,1]
s=(Z>85)&(Z<111)&(X>65)&(X<95)&(np.abs(Y)<20)
idx=np.nonzero(s)[0]
V=np.asarray(m['v'][idx],dtype=np.float64)
P=np.stack([V[...,0]-322.55, -(V[...,2]-322.55), V[...,1]],-1).reshape(-1,3)
print('bbox',P.min(0),P.max(0))
for lo in np.arange(94,111,1.0):
    q=(P[:,2]>=lo)&(P[:,2]<lo+1)
    if q.sum()<5: continue
    print('z %5.1f n=%6d x[%6.1f,%6.1f] y[%6.1f,%6.1f]'%(lo,q.sum(),P[q,0].min(),P[q,0].max(),P[q,1].min(),P[q,1].max()))
# lowest region: z<100 xy clusters
q=P[:,2]<101
import collections
H,xe,ye=np.histogram2d(P[q,0],P[q,1],bins=[np.arange(65,96,2),np.arange(-20,21,2)])
print('xy occupancy z<101 (rows x 65..95 step2, cols y -20..20 step 2)')
for i,row in enumerate(H): print('%4.0f '%xe[i]+''.join('#' if v>0 else '.' for v in row))
