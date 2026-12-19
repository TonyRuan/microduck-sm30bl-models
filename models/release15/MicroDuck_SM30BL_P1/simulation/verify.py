"""Replay position targets on a completely free base and log demand at each physics step."""
import os
from foot import sole_vertices,swing_events
from feedback import TrimPolicy
from pathlib import Path
import numpy as np, mujoco as mj, json, multiprocessing as mp,sys
D=Path(__file__).resolve().parent;O=D.parent/'checks';O.mkdir(exist_ok=True)
read=lambda p:json.loads(p.read_text())
def save(p,z):p.write_text(json.dumps(z,indent=2,ensure_ascii=False,allow_nan=False,default=lambda v:v.tolist())+'\n')
class Test:
 def __init__(self,case,profile,ratio,lag,mu=.75,payload=0,jitter=0):
  self.model=m=mj.MjModel.from_xml_path(str(D/(case+'.xml')))
  self.data=d=mj.MjData(m);self.measurement=mj.MjData(m)
  m.actuator_forcerange[:]*=ratio
  if payload:
   # Offset in grams applied to the trunk CoM, holding the radius of gyration constant.
   m.body_inertia[1]*=1+(payload*.001/m.body_mass[1]);m.body_mass[1]+=payload*.001;mj.mj_setConst(m,d)
  self.torso=1;self.ground=m.geom('ground').id
  if mu!=.75:m.geom_friction[:,0]=mu
  self.tags=[m.actuator(i).name for i in range(15)]
  self.site_ids=[m.site(s+'_sole').id for s in ('left','right')]
  self.visual=[sole_vertices(m,s) for s in ('left','right')]
  self.foot={i:j for i in range(m.ngeom)for j,s in enumerate(('left','right')) if m.geom(i).name.startswith(s+'_sole_') or m.geom(i).name==s+'_foot_shell'}
  self.spatial=np.empty((2,6));self.buffer=np.empty(6)
  assert m.jnt_type[0]==mj.mjtJoint.mjJNT_FREE and not m.neq and not m.nmocap
  self.envelope=np.deg2rad([read(D/'bounds.json')[k] for k in self.tags])
  self.r=r=TrimPolicy(m,D/(profile+'.json'));self.period=r.p[0];self.dt=.02
  r.pitch_trim=12.7 if case in ('balance','narrow','pose')else 14.
  mj.mj_resetDataKeyframe(m,d,0);d.qvel[1]+=jitter;mj.mj_forward(m,d);r.reset(d)
  self.up=d.xmat[1].reshape(3,3)[:,2].copy()
  self.origin=d.subtree_com[1].copy();self.step_count=0;self._measure()
 def sample(self):return [self.data.qpos.copy(),self.data.ctrl.copy(),self.com,self.pos,self.clear,self.force,self.slip,self.yaw,self.tilt]
 def _measure(self):
     m,d = self.model,self.measurement
     mj.mj_copyState(m,self.data,d,mj.mjtState.mjSTATE_INTEGRATION)
     mj.mj_forward(m,d)
     self.clear = np.array([d.geom_xpos[g,2]+np.min(v@d.geom_xmat[g].reshape(3,3)[2]) for g,v in self.visual])
     for s,site in enumerate(self.site_ids):
         mj.mj_objectVelocity(m,d,mj.mjtObj.mjOBJ_SITE,site,self.spatial[s],0)
     self.force=np.zeros(2); self.slip=np.zeros(2); self.other=0.
     for i,c in enumerate(d.contact):
         a,b=c.geom
         if self.ground!=a and self.ground!=b:
             continue
         mj.mj_contactForce(m,d,i,self.buffer)
         f=max(0.,self.buffer[0])
         side=self.foot.get(b if self.ground==a else a)
         if side is None:
             self.other+=f
             continue
         r=c.pos-d.site_xpos[self.site_ids[side]]
         wx,wy,wz,vx,vy,_=self.spatial[side]
         self.slip[side]+=f*np.hypot(vx+wy*r[2]-wz*r[1],vy+wz*r[0]-wx*r[2])
         self.force[side]+=f
     self.slip/=np.maximum(self.force,1e-8)
     self.com=d.subtree_com[self.torso].copy()
     self.rot=d.xmat[self.torso].reshape(3,3).copy()
     self.pos=d.site_xpos[self.site_ids].copy()
     self.tilt=float(np.arccos(np.clip(self.rot[:,2]@self.up,-1,1)))
     self.yaw=float(np.arctan2(self.rot[1,0],self.rot[0,0]))
     self.phase=2*np.pi*self.step_count*self.dt/self.period

def run(job,save_trace=False,seconds=20,seed=None):
 case,profile,ratio,lag,mu,grams,jitter=job
 e=Test(*job);m,d,r=e.model,e.data,e.r
 log=[e.sample()];q,v,act,demand=np.empty((4,seconds*1000,15));end='time';lo,hi=e.envelope.T
 if seed is None:seed=8765+abs(lag)
 rng=np.random.default_rng(seed)
 for j in range(seconds*50):
  delay=lag if lag>=0 else int(rng.integers(0,1-lag))
  old=d.ctrl.copy()
  target=np.clip(r.act(d)-r.preload,r.lower,r.upper)+r.preload
  target=old+np.clip(np.clip(target,*m.actuator_ctrlrange.T)-old,-np.radians(120)*.02,np.radians(120)*.02)
  for i in range(20):
   if i==delay:d.ctrl[:]=target
   mj.mj_step(m,d);k=j*20+i;q[k]=d.qpos[7:];v[k]=d.actuator_velocity;act[k]=d.actuator_force
   demand[k]=(d.ctrl-d.actuator_length)*m.actuator_gainprm[:,0]+v[k]*m.actuator_biasprm[:,2]
  e.step_count+=1;e._measure();log.append(e.sample())
  V=q[k-19:k+1]
  if e.tilt>.60 or abs(e.yaw)>.75 or e.com[2]<.72*e.origin[2]:end='tilt, yaw or height'
  elif e.other>2:end='nonfoot'
  elif np.any((V<lo)|(V>hi)):end='bound '+e.tags[np.argwhere((V<lo)|(V>hi))[0][1]]
  if end!='time':break
 assert not d.warning.number.any()
 q,v,act,demand=[a[:k+1] for a in (q,v,act,demand)];cap=m.actuator_forcerange[:,1]
 np.testing.assert_allclose(np.clip(demand,-cap,cap),act,atol=1e-9)
 qpos,ctrl,com,sole,clear,loads,slip,yaw,tilt=map(np.asarray,zip(*log));t=np.arange(len(com))*.02
 events=swing_events(t,sole,clear,loads);fwd=[a for a in events if a['foot_swing_dx_mm']>1]
 steps=[a['side']for a in fwd];alt=sum(a!=b for a,b in zip(steps,steps[1:]));lifts=[a['fully_clear_mm'] for a in fwd]
 rms=np.sqrt(np.mean(act**2,0));sat=abs(act)>cap-1.e-6;power=act*v
 names=e.tags;legs=np.r_[0:5,10:15];steady=act[min(1600,len(act)//2):]
 result=dict(case=case,profile=profile,seed=seed,mu=mu,g=grams,vy=jitter,ratio=ratio,lag=lag,sec=t[-1],stop=end,mass=m.body_mass.sum(),dx=com[-1,0]-com[0,0],dy=com[-1,1]-com[0,1],drift=max(abs(com[:,1]-com[0,1])),yaw=max(abs(yaw))*180/np.pi,tilt=max(abs(tilt))*180/np.pi,forward=[steps.count(x)for x in ('left','right')],alternations=alt,lift=np.median(lifts) if lifts else 0,low=min(lifts) if lifts else 0,slip=slip[loads>3].mean()*1e3 if np.any(loads>3)else None,rms=max(rms),steady_rms=max(np.mean(steady**2,0)**.5),axis=names[rms.argmax()],sum2=rms@rms,sat=100*sat.any(1).mean(),sat_legs=100*sat[:,legs].any(1).mean(),peak=abs(act).max(),p99=max(np.quantile(abs(demand),.99,axis=0)),requested_peak=abs(demand).max(),peak_speed=abs(v).max(),drive_speed=abs(v[power>0]).max(),braking_W=-power.min(),positive_work_J=power.clip(0).sum()*.001)
 print(case,profile,ratio,lag,mu,grams,jitter,end,t[-1],*[round(float(result[k]),4)for k in ('dx','dy','rms','sat','lift','slip','p99')],result['alternations'],flush=True)
 if save_trace:
  file=case+'_'+profile;result['events']=events
  result['axes']={n:dict(rms=rms[i],sat=100*sat[:,i].mean(),peak=max(abs(act[:,i])),p99=np.quantile(abs(demand[:,i]),.99),speed=max(abs(v[:,i])),angles_deg=np.rad2deg([q[:,i].min(),q[:,i].max()]))for i,n in enumerate(names)}
  save(O/(file+'.json'),result)
  np.savez_compressed(O/(file+'.npz'),t=t,qpos=qpos,ctrl=ctrl[1:],com=com,sole=sole,clear=clear,loads=loads,slip=slip,yaw=yaw,tilt=tilt,torque=act,requested=demand,angles=q,vel=v,actuators=e.tags)
  result.pop('events')
 return result

def randomized(seed):
 return run(('balance','tuned',1.,-10,.75,0,0),seconds=60,seed=seed)
def run_one(args):
 job,seconds=args
 save_trace=(seconds==20 and job[2:]==(1.,0,.75,0,0))
 return run(job,save_trace,seconds)
if __name__=='__main__':
 cases=[(1.,0),(1.,5),(1.,10),(.85,0),(.9,5),(.75,0),(1.,-5),(1.,-10),(.9,-5)]
 variations=[(ratio,lag,.75,0,0)for ratio,lag in cases]+[(1.,0,mu,0,0)for mu in [.5,1.]]+[(1.,0,.75,w,0)for w in [-30,30]]+[(1.,0,.75,0,v)for v in [-.03,.03]]
 long=[(r,l,.75,0,0) for r,l in cases[:5]+[(1.,-10)]]
 with mp.Pool(5)as pool:
  for outputs,seconds,items in [('walk_tests',20,variations),('long',60,long)]:
   data=pool.map(run_one,[(('balance','tuned',*q),seconds)for q in items],chunksize=1)
   save(O/(outputs+'.json'),data)
  save(O/'jitter.json',pool.map(randomized,range(8775,8795),chunksize=1))
