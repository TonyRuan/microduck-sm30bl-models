from first import *
import contextlib
import verify,copy,os,math
from itertools import product
P=Path(__file__).resolve().parent
def cfg(m,p):
 x0,h,d,imp,shape,*other=p
 for s in ('left','right'):
  for j in range(48):
   g=m.geom(f'{s}_sole_{j:02d}')
   x=g.pos[0]*1000;g.pos[2]+=h*.001*max((x0-x)/(28.53+x0),0)**shape
   if d!=2 and (not other or x < other[0]):
    g.solref[0]=d*.001;g.solimp[:2]=[imp,min(.995,(imp+1)/2)]
   if abs(g.pos[2]+.039797952)>.005:raise ValueError(p)
def quick(p,sec=6):
 global e
 if e is None:e=Test('balance','tuned',1.,0)
 m,d,r=e.model,e.data,e.r;m.geom_pos[:]=oldpos;m.geom_solref[:]=oldref;m.geom_solimp[:]=oldimp;cfg(m,p)
 mj.mj_resetDataKeyframe(m,d,0);mj.mj_forward(m,d);r.reset(d)
 act,q,v,demand=np.empty((4,sec*1000,15));end='time';lo,hi=e.envelope.T
 log=[]
 for j in range(sec*50):
  old=d.ctrl.copy();target=np.clip(r.act(d)-r.preload,r.lower,r.upper)+r.preload
  d.ctrl[:]=old+np.clip(np.clip(target,*m.actuator_ctrlrange.T)-old,-np.radians(120)*.02,np.radians(120)*.02)
  k=j*20
  for i in range(20):
   mj.mj_step(m,d);a=k+i;q[a]=d.qpos[7:];v[a]=d.actuator_velocity;act[a]=d.actuator_force
  if np.any((q[k:a+1]<lo)|(q[k:a+1]>hi)):end='bound';break
  if j%2==0:
   e._measure();log.append((e.com,e.pos,e.force,e.slip,e.yaw,e.tilt))
   if e.tilt>.60 or abs(e.yaw)>.75 or e.com[2]<.72*e.origin[2] or e.other>2:end='posture';break
 if not log or end!='time':return dict(p=p,sec=a*.001,end=end)
 c,xyz,f,sl,y,ti=map(np.asarray,zip(*log));cap=m.actuator_forcerange[:,1];sat=abs(act)>cap-1.e-6;ta=sat[:,[4,14]];rms=(np.mean(act**2,0))**.5
 return dict(p=p,sec=sec,end=end,ds=c[-1,0]-e.origin[0],dy=c[-1,1]-e.origin[1],yaw=max(abs(y)),slip=np.mean(sl[f>3])*1000,sat=100*sat.any(1).mean(),ank=100*ta.any(1).mean(),vmax=max(abs(v[:,4])),rms=max(rms),arms=max(rms[[4,14]]),work=(v*act).clip(0).sum()*.001)
def init():
 global e,oldpos,oldref,oldimp
 e=Test('balance','tuned',1.,0);m=e.model
 oldpos=m.geom_pos.copy();oldref=m.geom_solref.copy();oldimp=m.geom_solimp.copy()
def scan():
 configs=[(-10,0,2,.97,1)]+list(product([-22,-18,-15,-12,-8,-2],[.5,1,2,4],[2],[.97],[1,2]))+[(-10,0,d,imp,1)for d in [3,4,6,8,10,12,15]for imp in [.97,.85,.65]]
 configs+=[(-15,h,d,imp,1)for h in [1,3]for d in [4,6,8]for imp in [.97,.85,.65]]
 with mp.Pool(2,initializer=init)as w:
  for r in w.imap(quick,configs):
   print(json.dumps(r),flush=True)
if __name__=='__main__':scan()
