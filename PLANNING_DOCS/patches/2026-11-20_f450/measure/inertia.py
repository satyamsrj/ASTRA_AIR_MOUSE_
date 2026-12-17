import numpy as np
# (name, mass kg, centre xyz in STL-ground frame (m, z above ground at STL y=0), box dims (m) or None=point)
r=0.220/np.sqrt(2)
C=[('battery 6S2P 50S (12x69 g + wrap)',0.88,(0.0025,0.003,0.086),(0.125,0.070,0.048)),
   ('Mid-360',0.265,(0.027,0.0,0.325),(0.065,0.065,0.060)),
   ('LiDAR bracket',0.06,(0.0,0.0,0.25),(0.14,0.14,0.01)),
   ('companion/deck z 200-240',0.30,(0.0,0.0,0.215),(0.10,0.09,0.03)),
   ('FC+ESC+wiring+receivers',0.26,(0.0,0.0,0.161),(0.09,0.045,0.02)),
   ('frame plates+arms (F450 ~0.28)+misc 0.32',0.60,(0.0,0.0,0.15),(0.30,0.30,0.01)),
   ('battery plate/standoffs',0.10,(0.0,0.0,0.12),(0.10,0.10,0.02)),
   ('landing gear',0.10,(0.0,0.0,0.07),None),
   ('MTF-01P',0.0,(0.083,0,0.10),None)]
motors=[('motor F90 (50 g)',0.050,(sx*r,sy*r,0.170),None) for sx in (1,-1) for sy in (1,-1)]
props=[('7in prop',0.008,(sx*r,sy*r,0.193),None) for sx in (1,-1) for sy in (1,-1)]
gear=[('gear foot',0.025,(sx*0.125,sy*0.125,0.07),None) for sx in (1,-1) for sy in (1,-1)]
allc=[c for c in C if c[0]!='landing gear']+motors+props+gear
M=sum(c[1] for c in allc); com=sum(c[1]*np.array(c[2]) for c in allc)/M
print('total mass %.3f kg  CoM %s'%(M,np.round(com,4)))
# inertia about CoM; props are separate rotor links in the SDF -> exclude from base_link
base=[c for c in allc if c[0]!='7in prop']
mb=sum(c[1] for c in base); cb=sum(c[1]*np.array(c[2]) for c in base)/mb
I=np.zeros(3)
for n,m,p,d in base:
    q=np.array(p)-cb
    I+=m*np.array([q[1]**2+q[2]**2,q[0]**2+q[2]**2,q[0]**2+q[1]**2])
    if d: a,b,c=d; I+=m/12*np.array([b*b+c*c,a*a+c*c,a*a+b*b])
print('base_link (no props) mass %.3f CoM %s'%(mb,np.round(cb,4)))
print('I about CoM ixx %.5f iyy %.5f izz %.5f'%tuple(I))
