import sys; sys.path.insert(0,'/home/claude/work')
import numpy as np, json
from kin import *
out={}
ph,_=ik(Z0,0,0); out['phi_neutral']=float(ph[0]); print('neutral phis',ph.round(3),'PHI0',round(PHI0,3),'L2',round(L2,3))
# 1) max tilt per direction at neutral height
dirs=np.arange(0,360,5); maxt=[]
for a in dirs:
    lo,hi=0,40
    for _ in range(30):
        m=(lo+hi)/2
        roll=m*np.sin(np.radians(a)); pitch=m*np.cos(np.radians(a))
        if ok(Z0,roll,pitch): lo=m
        else: hi=m
    maxt.append(lo)
maxt=np.array(maxt); print('max tilt per direction: min %.1f deg, max %.1f deg'%(maxt.min(),maxt.max()))
out['max_tilt_min']=float(maxt.min()); out['max_tilt_max']=float(maxt.max())
# 2) servo angle vs tilt about X and Y
T=np.linspace(-18,18,73)
PH=ik(Z0,0,0)[0][0]; cr=np.array([ik(Z0,t,0)[0]-PH for t in T]); cp=np.array([ik(Z0,0,t)[0]-PH for t in T])
# 3) parasitic motion & approx error over ±12 deg grid
err=0; par=[0,0,0]; tmin=180; tmax=0
for r in np.linspace(-15,15,13):
    for p in np.linspace(-15,15,13):
        pe,(x,y,yaw)=ik(Z0,r,p); pa,_=ik(Z0,r,p,exact=False)
        err=max(err,np.nanmax(abs(pe-pa))) if np.all(np.isfinite(pe)) else err; par=[max(par[0],abs(x)),max(par[1],abs(y)),max(par[2],abs(np.degrees(yaw)) if False else abs(yaw))]
        Bw=balls(Z0,r,p,x,y,yaw)
        for k in range(3):
            ta=transmission_angle(k,pe[k],Bw); tmin=min(tmin,ta); tmax=max(tmax,ta)
print('approx-IK max error over ±15°: %.2f deg servo'%err); print('parasitic max |x|,|y| mm, |yaw| deg',np.round(par,3))
print('crank-Link1 angle range %.1f..%.1f deg'%(tmin,tmax))
out.update(approx_err=float(err),par=[float(v) for v in par],trans=(float(tmin),float(tmax)))
# 4) servo resolution: platform tilt per 1 deg servo near neutral
p1,_=ik(Z0,1,0); p2,_=ik(Z0,0,1)
sens=max(np.max(abs(p1-PH)),np.max(abs(p2-PH)))
print('servo deg per 1 deg tilt: %.2f'%sens); out['servo_per_tilt']=float(sens)
# 5) static torque: platform+ring+panel+ball ~ 150 g, ball at platform edge (60 mm) worst case
m=0.15; g=9.81
def q2phi(q): return ik(q[0],q[1],q[2])[0]
worst=0
for r in (-12,0,12):
  for p in (-12,0,12):
    q=np.array([Z0,r,p],float); J=np.zeros((3,3)); h=1e-3
    for j in range(3):
        dq=np.zeros(3); dq[j]=h; J[:,j]=(q2phi(q+dq)-q2phi(q-dq))/(2*h)   # deg per (mm or deg)
    J=np.radians(J)                                                       # rad per (mm, deg)
    # generalized forces: weight on z (N per mm -> N*mm), moment from ball offset 60 mm, 30 g ball
    Fz=-m*g; Mtilt=0.03*g*60/np.degrees(1)  # N*mm per deg
    Q=np.array([Fz, Mtilt, Mtilt])
    tau=np.linalg.solve(J.T, Q)   # N*mm
    worst=max(worst,np.max(abs(tau)))
print('worst static servo torque %.1f N*mm = %.3f kg*cm (MG90S stall ~18 kg*mm=1.8 kg*cm)'%(worst,worst/98.1))
out['torque_kgcm']=float(worst/98.1)
json.dump(out,open('sim_results.json','w'),indent=1)
# plots
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
fig,ax=plt.subplots(1,3,figsize=(17,5))
a=ax[0]; th=np.radians(dirs); a.remove(); a=fig.add_subplot(1,3,1,projection='polar')
a.plot(np.append(th,th[0]),np.append(maxt,maxt[0]),'b-'); a.fill(np.append(th,th[0]),np.append(maxt,maxt[0]),alpha=.15)
a.set_title('Yöne göre ulaşılabilen max eğim (°)\n(servo çarpışma sınırları içinde)',fontsize=10)
for k,c in zip(range(3),['C0','C1','C2']):
    ax[1].plot(T,cr[:,k],c,label=f'Servo {"ABC"[k]}'); ax[2].plot(T,cp[:,k],c,label=f'Servo {"ABC"[k]}')
for a,t in ((ax[1],'X ekseni etrafında eğim (roll)'),(ax[2],'Y ekseni etrafında eğim (pitch)')):
    lo,hi=PHI_ABS[0]-PH,PHI_ABS[1]-PH
    a.axhspan(lo,hi,color='g',alpha=.06); a.axhline(lo,color='r',ls=':'); a.axhline(hi,color='r',ls=':')
    a.set_xlabel('Platform eğimi (°)'); a.set_ylabel('Krank açısı, nötrden fark (°)'); a.set_title(t); a.grid(alpha=.3); a.legend()
plt.tight_layout(); plt.savefig('kinematik_grafikler.png',dpi=80)
