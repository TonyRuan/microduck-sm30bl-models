"""P1 open-loop vertical pulse, no externally applied force or state edits after reset."""
import os, sys, json
from pathlib import Path
import numpy as np, mujoco as mj
D=Path(__file__).resolve().parent
S=D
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

def profile(t,x,rate):
 q0=t.neutral
 v=rate*.02
 # knee command increments vs symmetric crouch, add plantarflexion at end.
 k0,k1,k2,ah,aa,pulse,boost,late,delay,time2,pitch,anklet=x
 tt=np.arange(44)
 knots=[-1,5,6.5,6.51+delay,6.51+delay+time2,6.51+delay+time2+1,26,42]
 knee=np.interp(tt,knots,[0,k0,k0,k1,k2,k2,0,0])
 hip=np.interp(tt,knots,[0,k0*ah,k0*ah,k1*ah+pitch,k2*ah,k2*ah,0,0])
 ankle=np.interp(tt,[-1,5,6.5,6.5+delay-late,6.5+delay,6.5+delay+time2,26,42],[0,k0*aa,k0*aa,k1*aa+anklet,k1*aa+pulse,k2*aa-boost,0,0])
 off=np.zeros((len(tt),15));off[:,2:5]=np.column_stack([hip,knee,ankle]);off[:,12:15]=-off[:,2:5]
 off=np.clip(off*DEG,t.bounds[:,0]-q0,t.bounds[:,1]-q0)
 prev=np.zeros(15)
 for i in range(len(tt)):
  prev=off[i]=prev+np.clip(off[i]-prev,-v*DEG/t.r,v*DEG/t.r)
 return np.clip(t.ctrl+off,*t.m.actuator_ctrlrange.T)
def search(t,rate,name,ng,base=None):
 import cma
 lo=np.array([0,-16,0,.25,.05,0,0,1,4,1,-4,-8]);hi=np.array([30,0,24,.8,.85,25,25,4,11,6,4,8])
 x0=np.array([24,-7,14,.51,.46,14,10,2,7,3,0,0.]) if not base else base['x']
 c=cma.CMAEvolutionStrategy((x0-lo)/(hi-lo),.17 if not base else .10,dict(popsize=13,seed=3917,bounds=[0,1],verbose=-9))
 best=-1e9
 for generation in range(ng):
  population=c.ask();zs=[]
  if generation==0:population[0]=(x0-lo)/(hi-lo)
  for z in population:
   x=lo+(hi-lo)*z
   u=profile(t,x,rate);a=t.score(u[:31]);v=a['score'];zs.append(-v)
   if v>best:
    best=v;print(generation,*[round(a[k],3)for k in ['score','out_deg','max_tilt_deg','speed_rad_s','end_tilt_deg']],a['jump'],flush=True)
    np.savez(name+'.npz',x=x,u=u,rate=rate)
  c.tell(population,zs)

def variant(xml,kk=0.,kz=-36.9,ak=0.,az=3.7,gram=0.,short=0.,save=0.,heel=0.,ratio=1.,eff=1.,derate=1.):
 def mod(m,d):
  for idx,sig in [(0,1),(10,-1)]:
   if kk:
    m.jnt_stiffness[4+idx]+=kk
    m.qpos_spring[10+idx]=kz*DEG*sig
   if ak:
    m.jnt_stiffness[5+idx]+=ak
    m.qpos_spring[11+idx]=az*DEG*sig
   if gram:
    b=idx+5
    m.body_inertia[b]*=1+(gram*.001/m.body_mass[b]);m.body_mass[b]+=gram*.001
   if save:
    b=idx+6
    m.body_inertia[b]*=1-(save*.001/m.body_mass[b]);m.body_mass[b]-=save*.001
   if short:
    for b in [idx+4,idx+5]:
     m.body_pos[b+1,[0,2]]*=1.-short
     m.body_ipos[b,[0,2]]*=1.-short
     m.body_inertia[b]*=(1.-short)**2
  if any((gram,kk,ak,save,short)):
   mj.mj_setConst(m,d);mj.mj_resetDataKeyframe(m,d,0);mj.mj_forward(m,d)
   if short:m.key_qpos[0,2]-=d.site_xpos[1,2]
   mj.mj_resetDataKeyframe(m,d,0);mj.mj_forward(m,d)
   cm=d.subtree_com[1];y=d.site_xpos[1:,1]+np.array([-1,1])*.0097
   w=(cm[1]-y[1])/(y[0]-y[1]);ext=np.zeros(m.nv)
   for s,wi,yy in zip(('left','right'),(w,1-w),y):mj.mj_applyFT(m,d,-m.opt.gravity*m.body_mass.sum()*wi,np.zeros(3),np.array([cm[0],yy,0]),m.body(s+'_ankle_link').id,ext)
   hold=(d.qfrc_bias-d.qfrc_spring-ext)[6:];m.key_ctrl[0]=m.key_qpos[0,7:]+hold.round(5)/m.actuator_gainprm[:,0]
 return Test(xml,ratio=ratio,eff=eff,derate=derate,mod=mod)

def stroke(t):
 m=t.m;d=t.d
 mj.mj_resetDataKeyframe(m,d,0);mj.mj_forward(m,d)
 pts=d.xpos[[4,5,6]][:,[0,2]].copy()
 v=np.diff(pts,axis=0);l1,l2=np.linalg.norm(v,axis=1);x,z=pts[-1]-pts[0];phi0=np.arctan2(v[:,0],-v[:,1]);key=d.qpos.copy()
 stand=d.site_xpos[1:].copy();vh=[];qs=[]
 def qdrop(drop):
  zz=z+drop;L=np.hypot(x,zz);phi=np.arctan2(x,-zz)
  f=phi-np.arccos((L*L+l1*l1-l2*l2)/(2*L*l1));g=phi+np.arccos((L*L+l2*l2-l1*l1)/(2*L*l2));a,b=phi0-[f,g]
  q=key.copy();q[2]-=drop;q[9:12]+=[a,a-b,-b];q[19:22]-=[a,a-b,-b];return q
 for i in np.arange(-5.,21.01,.025):
  s=i*.001
  q=qdrop(s)
  if not ((q[7:]>=t.bounds[:,0])&(q[7:]<=t.bounds[:,1])).all():continue
  d.qpos[:]=q;mj.mj_forward(m,d)
  assert np.max(abs(d.site_xpos[1:]-stand))<1.e-7
  dq=np.delete((qdrop(s-1.e-7)-qdrop(s+1.e-7))/(2.e-7),3)
  J=np.zeros((3,m.nv));mj.mj_jacSubtreeCom(m,d,J,1)
  vmax=1/np.max(abs(dq[6:])/t.noload)
  j=np.argmax(abs(dq[6:])/t.noload)
  vh.append(dict(drop_mm=i,axis=t.names[j],com_gain=(J@dq)[2],torso_speed=vmax,com_speed=vmax*(J@dq)[2],ballistic_mm=1000*(vmax*(J@dq)[2])**2/(2*G),knee=q[10]/DEG,ankle=q[11]/DEG))
 return dict(low=vh[-1],high=vh[0],stand=min(vh,key=lambda z:abs(z['drop_mm'])),fastest=max(vh,key=lambda z:z['com_speed']))
def main():
 import argparse,hashlib
 p=argparse.ArgumentParser(description='Replay selected armature-limited jumps in MuJoCo, simulation only.')
 p.add_argument('run',help='case name from results.csv')
 p.add_argument('--xml',required=True,type=Path,help='matching MJCF with assets')
 p.add_argument('--trace',type=Path,help='write .npz traces to a new directory')
 p.add_argument('--search',type=Path,help='repeat CMA search, saving to an unused output stem')
 p.add_argument('--vertical',action='store_true',help='kinematic-only speed screen')
 a=p.parse_args();case=json.loads((D/'runs'/(a.run+'.json')).read_text())
 if hashlib.sha256(a.xml.read_bytes()).hexdigest()!=case['xml_sha256']:
  print('XML digest differs from recorded input. Replaying as a new variant.')
 t=variant(a.xml,**case['opts'])
 if a.vertical:print('Fixed foot vertical path',stroke(t))
 rate=case['rate']
 if a.search:
  if Path(str(a.search)+'.npz').exists():raise FileExistsError('Select a fresh search name.')
  ng=case['generations']
  seed=json.loads((D/'runs/p1_seed.json').read_text())['x']
  search(t,rate,str(a.search),ng,dict(x=np.asarray(seed)) if ng==38 else None)
  x=np.load(str(a.search)+'.npz')['x']
 else:x=np.asarray(case['x'])
 u=profile(t,x,rate)
 assert np.max(abs(np.diff(np.vstack([t.ctrl,u]),axis=0)))<=rate*DEG*.02+1.e-8
 if a.trace:a.trace.mkdir(parents=True,exist_ok=False)
 for mode in ['hold','linear']:
  result=t.score(u,tail=72,mode=mode,exact=True,trace=(a.trace/(mode+'.npz') if a.trace else None))
  expected=case[mode]
  print(mode,'observed',result['jump'],'recorded',expected['jump'])
  print('tilt / out / nonsole contacts / peak speed',*[result[k] for k in ['end_tilt_deg','out_deg','other_contacts','speed_rad_s']])
  if a.trace:(a.trace/(mode+'.json')).write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
if __name__=='__main__':main()
