import numpy as np
from stl_load import load
n,m=load()
A=np.load('area.npy'); idx=np.load('top_idx.npy')
V=np.asarray(m['v'][idx],dtype=np.float64)
Vb=np.stack([V[...,0]-322.55, -(V[...,2]-322.55), V[...,1]],-1).reshape(-1,3)
p=np.radians(20); d=np.array([np.sin(p),0,np.cos(p)]); ex=np.array([np.cos(p),0,-np.sin(p)])
u=Vb@ex; v=Vb[:,1]; h=Vb@d
print('vertex count',len(h))
for lo in range(200,345,5):
    s=(h>=lo)&(h<lo+5)
    if s.sum()<10: continue
    print('h %3d-%3d n=%7d  u[%7.1f,%7.1f] (w %.1f, c %.1f)  v[%6.1f,%6.1f] (w %.1f, c %.1f)'%(lo,lo+5,s.sum(),u[s].min(),u[s].max(),u[s].max()-u[s].min(),(u[s].max()+u[s].min())/2,v[s].min(),v[s].max(),v[s].max()-v[s].min(),(v[s].max()+v[s].min())/2))
