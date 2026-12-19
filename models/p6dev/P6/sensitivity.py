"""Remove only the simulated range reactions to probe dependence. Diagnostic only."""
from core import *
from multiprocessing import Pool
def sensitivity(a):
 k,disable=a
 m=load();m.geom_friction[m.geom_contype>0,0]=.75;d=setup(m,k)
 arm={'hips':[3,13],'neck':[6],'both':[3,6,13]}[disable]
 old=m.jnt_range.copy()
 # Moving the artificial constraint out of the way is diagnostic, never a working range.
 for j in arm:
  if j==13:m.jnt_range[j,1]+=30*RAD
  else:m.jnt_range[j,0]-=30*RAD
 U=np.load(D/'verified'/(k+'.npz'))['ctrl']
 peak=np.zeros(15);first=None
 for i,u in enumerate(U):
  d.ctrl[:]=u
  for j in range(20):
   limit(m,d);mj.mj_step(m,d)
   q=d.qpos[7:];peak=np.maximum(peak,np.maximum(old[1:,0]-q,q-old[1:,1])/RAD)
   if first is None and max(peak)>.3:first=(20*i+j)*.001
   if max(peak)>2:break
  if max(peak)>2:break
 return dict(case=k,removed=disable,crossed_03s=first,breach_2deg=bool(max(peak)>2),end_s=(20*i+j+1)*.001,axis=m.actuator(int(peak.argmax())).name,max_deg=max(peak))
if __name__=='__main__':
 with Pool(3)as p:res=p.map(sensitivity,[(k,g) for k in POSES for g in ('hips','neck','both')])
 save(D/'verified/stop_dependence.json',res)
 for y in res:print(y['case'],y['removed'],y['axis'],round(y['max_deg'],3),y['end_s'],flush=True)
