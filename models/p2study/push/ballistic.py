"""P1 open-loop vertical pulse, no externally applied force or state edits after reset."""
import os, sys, json
from pathlib import Path
import numpy as np, mujoco as mj
D=Path(__file__).resolve().parent
S=D.parents[1]/'release15/MicroDuck_SM30BL_P1/simulation'
G=9.80665
DEG=np.pi/180
NOLOAD=73*2*np.pi/60
CAP=G*.1
class Test:
 def __init__(self,xml,ratio=1.,eff=1.,derate=1.,mod=None):
  m=self.m=mj.MjModel.from_xml_path(str(xml));d=self.d=mj.MjData(m)
  assert m.nu==15 and m.opt.timestep==.001 and m.nq==22 and not m.neq and not m.nmocap
  self.names=[m.actuator(i).name for i in range(15)]
  self.r=np.ones(15);self.r[[4,14]]=ratio
  self.e=np.ones(15);self.e[[4,14]]=eff
  if mod:mod(m,d)
  m.dof_armature[6:]*=self.r**2
  m.actuator_gainprm[:,0]*=self.r**2*self.e
  m.actuator_biasprm[:,1:3]*=(self.r**2*self.e)[:,None]
  self.cap=np.minimum(m.actuator_forcerange[:,1],CAP)*self.r*self.e*derate
  self.stall=CAP*3*self.r*self.e
  self.noload=NOLOAD/self.r
  self.lim=m.jnt_range[1:]
  self.bounds=np.deg2rad(list(json.loads((S/'bounds.json').read_text()).values()))
  self.ground=m.geom('ground').id
  self.support=[i for i in range(m.ngeom)if m.geom(i).name.startswith(('left_sole_','right_sole_'))]
  assert len(self.support)>0
  self.radius=m.geom_size[self.support,0]
  mj.mj_resetDataKeyframe(m,d,0);mj.mj_forward(m,d)
  self.z0=d.subtree_com[1].copy()
  self.up=d.xmat[1].reshape(3,3)[:,2].copy()
  self.neutral=d.qpos[7:].copy()
  self.ctrl=self.neutral+(d.ctrl-self.neutral)/(self.r**2*self.e)
  self.bias=self.ctrl-self.neutral
  self.settle=240
  d.ctrl[:]=self.ctrl;mj.mj_step(m,d,nstep=self.settle)
  self.qsettled=d.qpos.copy()
  self.seed=np.zeros(mj.mj_stateSize(m,mj.mjtState.mjSTATE_INTEGRATION))
  mj.mj_getState(m,d,self.seed,mj.mjtState.mjSTATE_INTEGRATION)
 def profile(self,x,rate):
  seg=np.array([4,3,2,1,2,1,1,1,1,1,1,1,1,2,2,2,2])
  cols=[2,3,4,5]
  inc=np.zeros((sum(seg),15));inc[:,cols]=np.repeat(np.clip(x.reshape(-1,4),-1.,1.),seg,axis=0)
  inc[:,12:15]=-inc[:,2:5]
  max_delta=rate*DEG*.02/self.r
  off=np.cumsum(inc*max_delta,0)
  off=np.clip(off,self.bounds[:,0]-self.neutral,self.bounds[:,1]-self.neutral)
  recovery=np.sign(off[-1])*np.maximum(abs(off[-1])-np.arange(1,17)[:,None]*max_delta,0)
  return np.clip(self.ctrl+np.vstack([off,recovery]),*self.m.actuator_ctrlrange.T)
 def run(self,u,tail=0,mode='hold',exact=False):
  m,d=self.m,self.d
  mj.mj_setState(m,d,self.seed,mj.mjtState.mjSTATE_INTEGRATION)
  if tail:u=np.concatenate([u,np.tile(self.ctrl,(tail,1))])
  cmd=np.repeat(u,20,axis=0)
  if mode=='linear':
   dU=np.diff(np.vstack([self.ctrl,u]),axis=0)
   cmd-=np.repeat(dU,20,axis=0)*np.tile(np.arange(19,-1,-1)*.05,len(u))[:,None]
  N=len(cmd);q=np.empty((N,22));vel=np.empty((N,15));tau=np.empty((N,15));P=np.empty((N,7));tilt=np.empty(N)
  support=np.array(self.support);noload=self.noload;cap=self.cap;stall=self.stall;bounds=m.actuator_forcerange
  feet=0
  if exact:
   meshes=[]
   for side in ('left','right'):
    g=m.geom('vis_'+side+'_foot').id;mesh=m.geom_dataid[g];a=m.mesh_vertadr[mesh]
    meshes.append((g,m.mesh_vert[a:a+m.mesh_vertnum[mesh]].astype(float)))
  for i in range(N):
   d.ctrl[:]=cmd[i];vi=d.qvel[6:]
   bounds[:,1]=np.minimum(cap,np.maximum(0.,stall*(1.-vi/noload)))
   bounds[:,0]=-np.minimum(cap,np.maximum(0.,stall*(1.+vi/noload)))
   q[i]=d.qpos;vel[i]=vi
   mj.mj_step(m,d);mj.mj_subtreeVel(m,d)
   tau[i]=d.actuator_force
   P[i,:3]=d.subtree_com[1]-self.z0;P[i,3:6]=d.subtree_linvel[1]
   P[i,6]=np.min(d.geom_xpos[support,2]-self.radius)
   tilt[i]=self.up@d.xmat[1].reshape(3,3)[:,2]
   if exact:
    P[i,6]=min(d.geom_xpos[g,2]+np.min(v@d.geom_xmat[g].reshape(3,3)[2]) for g,v in meshes)
    if d.ncon:
     P[i,6]=min(P[i,6],0.)
     for c in d.contact:
      if self.ground not in c.geom or not any(j in self.support for j in c.geom):feet+=1
  return q,vel,tau,P,tilt,feet
 def score(self,u,tail=0,mode='hold',exact=False,trace=None):
  q,v,tau,p,tilt,feet=self.run(u,tail,mode,exact)
  if trace:np.savez_compressed(trace,qpos=q,vel=v,tau=tau,p=p,tilt=tilt,u=u,settle=self.settle)
  air=p[:,6]>0
  events=[]
  for j,k in np.flatnonzero(np.diff(np.r_[False,air,False].astype(int))).reshape(-1,2):
   if j==0 or k>=len(air):continue
   z=p[j:k,2];vz=p[j,5];rise=1000*(max(z)-z[0])
   lift=np.max(p[j:k,6])*1000
   t=np.arange(k-j)*.001
   err=1000*max(abs(z-z[0]-vz*t+G*t*t*.5))
   events.append(dict(start_ms=int(j),flight_ms=int(k-j),takeoff_m_s=vz,rise_mm=rise,clearance_mm=lift,apex_vs_stand_mm=1000*max(z),ballistic_error_mm=err))
  best=max(events,key=lambda e:e['rise_mm']+.02*e['flight_ms'],default=dict(rise_mm=0,clearance_mm=0,flight_ms=0,takeoff_m_s=0))
  angle=np.arccos(np.clip(tilt,-1.,1.));xy=np.linalg.norm(p[:,:2],axis=1)
  modes=np.max(np.maximum(q[:,7:]-self.bounds[:,1],self.bounds[:,0]-q[:,7:]),axis=0)
  vsm=np.abs(v)*self.r;pos=tau*v>0
  peak=max(np.max(vsm),0)
  m=max(modes.max(),0)
  quality=5*best['rise_mm']+3*min(best['clearance_mm'],5)+.15*best['flight_ms']+10*max(best['takeoff_m_s'],0)+9*np.max(p[:,5])+3*min(0.,np.max(p[:,6])*1e3)
  quality-= .1*np.max(xy)*1000+150*max(max(angle)-.10,0)+200*max(angle[-1]-.025,0)+300*m+15*max(peak-NOLOAD,0)+6*np.linalg.norm(p[-1,3:6])
  stats=dict(kg=self.m.body_mass.sum(),score=quality,drift_mm=1000*xy.max(),end_mm=1000*xy[-1],max_tilt_deg=max(angle)/DEG,end_tilt_deg=angle[-1]/DEG,end_v_m_s=np.linalg.norm(p[-1,3:6]),out_deg=m/DEG,worst_axis=self.names[int(np.argmax(modes))],speed_rad_s=peak,drive_speed_rad_s=np.max(vsm[pos]),other_contacts=feet,jump=best,n_flights=len(events))
  if exact:
   stats['events']=events
   stats['axes']={name:dict(range_deg=[q[:,i+7].min()/DEG,q[:,i+7].max()/DEG],peak_Nm=np.max(abs(tau[:,i])),sat_ms=int((abs(tau[:,i])>self.cap[i]-1e-6).sum()),max_speed=np.max(vsm[:,i]))for i,name in enumerate(self.names)}
  return stats
def search(t,rate,name,ng,base=None):
 import cma
 start=np.array([[.40,.75,.35,0],[.35,.7,.35,0],[0,0,0,0],[0,0,0,0],[-.5,-1,-.5,0],[-.5,-1,-.5,0],[-.5,-1,-.5,0],[-.5,-1,-.5,0],[-.5,-1,-.5,0],[-.5,-1,-.5,0],[-.45,-1,-.5,0],[-.45,-1,-.5,0],[.3,1,.4,0],[.5,1,.5,0],[.45,1,.5,0],[-.1,-.4,-.3,0],[-.2,-.45,-.3,0]])
 start[:3]*=120./rate
 if base:start=np.load(base)['x'].reshape(start.shape)
 c=cma.CMAEvolutionStrategy(start.ravel(),.19 if not base else .08,dict(popsize=15,seed=3581,verbose=-9))
 best=-1e9
 for generation in range(ng):
  population=c.ask();zs=[]
  if generation==0:population[0]=start.ravel()
  for x in population:
   u=t.profile(x,rate);a=t.score(u);z=a['score'];zs.append(-z)
   if z>best:
    best=z;print(generation,*[round(a[k],3)for k in ['score','out_deg','max_tilt_deg','speed_rad_s','end_tilt_deg']],a['jump'],flush=True)
    np.savez(D/(name+'.npz'),x=x,u=u,rate=rate)
  c.tell(population,zs)
if __name__=='__main__':
 import argparse
 p=argparse.ArgumentParser()
 p.add_argument('name');p.add_argument('--xml',type=Path,default=S/'balance.xml');p.add_argument('--rate',type=float,default=240);p.add_argument('--ng',type=int,default=0);p.add_argument('--base');p.add_argument('--ratio',type=float,default=1);p.add_argument('--eff',type=float,default=1);p.add_argument('--derate',type=float,default=1)
 a=p.parse_args()
 t=Test(a.xml,a.ratio,a.eff,a.derate)
 if a.ng:search(t,a.rate,a.name,a.ng,a.base)
 f=D/(a.name+'.npz') if a.ng or not a.base else a.base
 x=np.load(f)['x']
 u=t.profile(x,a.rate)
 for mode in ['hold','linear']:
  path=D/(a.name+'_'+mode)
  stats=t.score(u,tail=72,mode=mode,exact=True,trace=path.with_suffix('.npz'))
  path.with_suffix('.json').write_text(json.dumps(stats,indent=2,allow_nan=False)+'\n');print(mode,{k:v for k,v in stats.items() if k!='axes'})
