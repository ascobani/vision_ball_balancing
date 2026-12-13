import sys; sys.path.insert(0,'/home/claude/work')
import numpy as np
from kin import *
PHI_ABS=(PHI0+LIM[0], PHI0+LIM[1])
def ok(z,r,p,tmin=20):
    ph,(x,y,yaw)=ik(z,r,p)
    if not np.all(np.isfinite(ph)): return False
    if np.any(ph<PHI_ABS[0]) or np.any(ph>PHI_ABS[1]): return False
    Bw=balls(z,r,p,x,y,yaw)
    for k in range(3):
        ta=transmission_angle(k,ph[k],Bw)
        if ta<tmin or ta>180-tmin: return False
    return True
def mintilt(z,step=15):
    res=[]
    for a in range(0,360,step):
        lo,hi=0,45
        for _ in range(18):
            m=(lo+hi)/2
            if ok(z,m*np.sin(np.radians(a)),m*np.cos(np.radians(a))): lo=m
            else: hi=m
        res.append(lo)
    return min(res),max(res)
best=None
for z in np.arange(55,102,3):
    if not ok(z,0,0): print(z,'neutral infeasible'); continue
    mn,mx=mintilt(z); ph,_=ik(z,0,0)
    print(f'z={z:6.1f}  crank={ph[0]:6.1f}  tilt min {mn:5.1f}  max {mx:5.1f}')
    if best is None or mn>best[1]: best=(z,mn)
print('best',best)
