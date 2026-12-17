import numpy as np
from stl_load import load
n,m=load()
A=np.load('area.npy'); idx=np.load('top_idx.npy')
V=np.asarray(m['v'][idx],dtype=np.float64)
Vb=np.stack([V[...,0]-322.55, -(V[...,2]-322.55), V[...,1]],-1)
a=A[idx].astype(float)
N=np.cross(Vb[:,1]-Vb[:,0],Vb[:,2]-Vb[:,0]); N/=np.linalg.norm(N,axis=1,keepdims=True)+1e-12
c=Vb.mean(1)
p=np.radians(20); d=np.array([np.sin(p),0,np.cos(p)]); ex=np.array([np.cos(p),0,-np.sin(p)]); ey=np.array([0,1,0])
def clusters(sel,proj,name):
    h=c[sel]@proj; w=a[sel]
    hh,ee=np.histogram(h,bins=np.arange(h.min()-1,h.max()+2,1.0),weights=w)
    print(name)
    for q,ww in zip(ee,hh):
        if ww>150: 
            ss=sel.copy(); ss[sel]=(h>=q)&(h<q+1)
            print('   %7.1f area %6.0f  ext_x[%.1f,%.1f] ext_y[%.1f,%.1f]'%(q,ww,(c[ss]@ex).min(),(c[ss]@ex).max(),(c[ss]@ey).min(),(c[ss]@ey).max()))
clusters(N@d>0.99, d, '+d faces (along axis)')
clusters(N@d<-0.99, d, '-d faces')
clusters(N@ex>0.99, ex, '+ex faces (front sides)')
clusters(N@ex<-0.99, ex, '-ex faces')
clusters(N@ey>0.99, ey, '+y faces')
clusters(N@ey<-0.99, ey, '-y faces')
