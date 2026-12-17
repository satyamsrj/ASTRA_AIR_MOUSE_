import numpy as np
C=np.load('cent.npy'); A=np.load('area.npy').astype(float)
X=C[:,0]-322.55; Y=-(C[:,2]-322.55); Z=C[:,1]; R=np.hypot(X,Y); az=np.degrees(np.arctan2(Y,X))
print('== centre column r<80: area per z bin (mm2)')
s=R<80
h,e=np.histogram(Z[s],bins=np.arange(0,360,10),weights=A[s])
for hh,ee in zip(h,e): print('  z %3d-%3d %8.0f'%(ee,ee+10,hh))
print('== motors: r 190..250 near +-45/135 deg')
for a0 in (45,135,-45,-135):
    s=(R>180)&(R<260)&(np.abs(((az-a0)+180)%360-180)<12)
    if s.sum()==0: continue
    w=A[s]; print(' az %4d: z[%.1f,%.1f] area-w z %.1f  r mean %.1f  cx %.1f cy %.1f'%(a0,Z[s].min(),Z[s].max(),(Z[s]*w).sum()/w.sum(),(R[s]*w).sum()/w.sum(),(X[s]*w).sum()/w.sum(),(Y[s]*w).sum()/w.sum()))
print('== motor shaft axes: find circular parts r 200..240 per arm, z histogram')
for a0 in (45,):
    s=(R>190)&(R<250)&(np.abs(((az-a0)+180)%360-180)<10)
    h,e=np.histogram(Z[s],bins=np.arange(100,260,5),weights=A[s])
    for hh,ee in zip(h,e): print('  z %3d %8.0f'%(ee,hh))
print('== lowest parts (z<20): bbox and xy')
s=Z<20; print('  x[%.1f,%.1f] y[%.1f,%.1f]'%(X[s].min(),X[s].max(),Y[s].min(),Y[s].max()))
for q in ((X>0)&(Y>0),(X>0)&(Y<0),(X<0)&(Y>0),(X<0)&(Y<0)):
    ss=s&q
    if ss.sum(): print('   quadrant x %.1f y %.1f zmin %.1f'%(X[ss].mean(),Y[ss].mean(),Z[ss].min()))
