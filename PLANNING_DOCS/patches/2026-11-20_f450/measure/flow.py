import numpy as np
from stl_load import load
n,m=load()
C=np.load('cent.npy'); A=np.load('area.npy')
X=C[:,0]-322.55; Y=-(C[:,2]-322.55); Z=C[:,1]
s=(Z>90)&(Z<135)&(X>30)&(X<140)&(np.abs(Y)<50)
idx=np.nonzero(s)[0]; print('tris',len(idx))
V=np.asarray(m['v'][idx],dtype=np.float64)
Vb=np.stack([V[...,0]-322.55, -(V[...,2]-322.55), V[...,1]],-1)
P=Vb.reshape(-1,3)
print('bbox',P.min(0),P.max(0))
for lo in range(90,135,2):
    q=(P[:,2]>=lo)&(P[:,2]<lo+2)
    if q.sum()<5: continue
    print('z %3d n=%6d x[%6.1f,%6.1f] y[%6.1f,%6.1f]'%(lo,q.sum(),P[q,0].min(),P[q,0].max(),P[q,1].min(),P[q,1].max()))
N=np.cross(Vb[:,1]-Vb[:,0],Vb[:,2]-Vb[:,0]); N/=np.linalg.norm(N,axis=1,keepdims=True)+1e-12
a=A[idx]; c=Vb.mean(1)
for name,sel in (('down faces',N[:,2]<-0.99),('up faces',N[:,2]>0.99)):
    h=c[sel,2]; hh,ee=np.histogram(h,bins=np.arange(88,136,1.0),weights=a[sel]); print(name)
    for q_,w in zip(ee,hh):
        if w>20:
            ss=sel.copy(); ss[sel]=(h>=q_)&(h<q_+1)
            print('  z=%.0f area %.0f x[%.1f,%.1f] y[%.1f,%.1f]'%(q_,w,c[ss,0].min(),c[ss,0].max(),c[ss,1].min(),c[ss,1].max()))
