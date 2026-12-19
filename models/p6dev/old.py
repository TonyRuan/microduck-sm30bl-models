"""Blind-to-case routing from measured tilt after a free fall. No base commands."""
from core import *
from safety import *
from multiprocessing import Pool
import argparse
sys.path.insert(0,str(D/'policies'))
MODELS={}
def model(g,mu):
 if g not in MODELS:MODELS[g]=load('balance',g)
 m=MODELS[g];m.geom_friction[m.geom_contype>0,0]=mu
 m.actuator_forcerange[:]=[-LIMIT,LIMIT];return m
def standing(m,d):
 err,z,v,w=metrics(m,d)
 return bool(err<.0872 and abs(z-m.key_qpos[0,2])<.012 and v<.06 and w<.45)
class Recovery:
 def __init__(self,m,lag,cap,plan,tries):
  self.lag=lag;self.cap=cap;self.plan=plan;self.tries=tries;self.adapt=None
  self.m=m;self.route=[];self.phase='idle';self.pi=None
 def enter(self,d,kind):
  self.route.append(kind);self.phase=kind;self.pi=None
  if kind=='front':from front_policy import Controller
  elif kind=='back':from back_policy import Controller
  elif kind=='left' and self.plan=='edge':from edge import Controller
  elif kind in ('left','right'):from side_policy import Controller
  else:return
  self.pi=Controller(self.m);self.pi.reset(d)
  if self.plan and kind in ('front','back'):
   from planner import Adapt
   name='back' if kind=='back'else self.pi.kind
   if self.plan in ('edge','refine'):
    from refine import Refine
    self.pi=Refine(name);self.pi.reset(d);return
   if self.plan=='calibrated':
    from calibrate import Calibrated
    self.pi=Calibrated(name);self.pi.reset(d);return
   if self.plan=='online':
    from mpc import Online
    self.pi=Online(name);self.pi.reset(d);return
   self.pi=Adapt(self.m,name,self.lag,self.cap,self.plan,self.tries);self.pi.kind=name;self.pi.reset(d)
   self.adapt=dict(log=self.pi.log,best=self.pi.best,seconds=self.pi.seconds)
   if self.pi.failed:self.phase='stop' 
 def reset(self,d):
  self.route=[]
  if standing(self.m,d):self.enter(d,'upright')
  elif metrics(self.m,d)[0]<.6:self.enter(d,'uncertain')
  else:self.enter(d,fallen(self.m,d))
 def act(self,d):
  if not self.pi:return self.m.key_ctrl[0].copy()
  if self.phase in ('left','right'):
   if self.pi.failed:self.enter(d,'stop');return self.m.key_ctrl[0].copy()
   elif self.pi.done:self.enter(d,'back')
  u=self.pi.act(d)
  if self.plan in ('calibrated','refine','edge') and getattr(self.pi,'log',{}):self.adapt=self.pi.log
  if self.plan in ('online','calibrated','refine','edge') and getattr(self.pi,'failed',False):self.phase='stop'
  return u
def run(args,out=None):
 name=args['case'];m=model(args.get('g',235),args.get('mu',.75))
 cap=LIMIT*args.get('ratio',1.);lag=args.get('lag',0)
 wait=round(args.get('wait',2.)*50);after=round(args.get('after',6.)*50);walk=round(args.get('walk',0)*50)
 brace=args.get('brace',False);policy=args.get('policy',True)
 release=name.startswith('push')
 start=0
 if release:
  d=neutral(m);start=round(args.get('at',3.4)*50);w=Walk(m,read(D/'simulation/balance.gait.json'))
  for i in range(start):
   if i<80:
    s=min((i+1)/50,1.);u=m.key_ctrl[0]+(w.goal-m.key_ctrl[0])*s*s*(3-2*s)
   else:
    if i==80:w.reset(d)
    u=w.act(d)
   next20(m,d,u,lag,cap)
  d.qvel[:2]+=args['dv']
 else:d=setup(m,name,args.get('pitch',0),args.get('roll',0),args.get('drop',.002))
 if brace and name in ('fl','fr'):
  from side_policy import SideBrace
  br=SideBrace(m);br.reset(d)
 elif brace:
  k=name if name in ['ff','fb','fl','fr'] else args.get('fall_dir','ff')
  br=Brace(m,read(D/'policies/brace.json')[k]['params'],k);br.reset(d)
 agent=Recovery(m,lag,cap,args.get("plan"),args.get("tries",2));cm=contactmap(m);buf=np.zeros(6);N=wait+after+walk;T=N*20
 q=np.empty((T,22));vel=np.empty((T,21));ctrl=np.empty((N,15));torque=np.empty((T,15));com=np.empty((T,3));load=np.zeros((T,5))
 stops=np.zeros((T,15));ok=np.zeros(N,bool);phases=[];stages=[];u0=m.key_ctrl[0].copy();q0=d.qpos.copy()
 up=fwd(m.key_qpos[0,3:7]);branch=None;passed=False;rise_start=None;measure=None
 if args.get("relax"):
  from release_load import Relax
  relax=Relax()
 for i in range(N):
  if i<wait:
   u=br.act(d)if brace else u0;stage='brace' if brace else 'settle'
  elif i<wait+after:
   if i==wait:
    if policy:agent.reset(d)
    measure=dict(up=fwd(d.qpos[3:7]),height=d.qpos[2],omega=d.qvel[3:6].copy())
   u=agent.act(d)if policy else u0
   stage=agent.phase if policy else 'passive'
   if stage=='stop' and args.get('relax'):
    u=relax.act(m,d,u,i)
    if relax.on:stage='rest'
   if agent.pi and agent.phase in ('front','back')and rise_start is None:
    rise_start=i;branch=getattr(agent.pi,'kind',agent.phase)
  else:
   j=i-wait-after
   if j==0:
    if not np.all(ok[i-50:i]):break
    w=Walk(m,read(D/'simulation/balance.gait.json'))
   if j<80:
    s=min((j+1)/50,1.);u=u0+(w.goal-u0)*s*s*(3-2*s);stage='prepare'
   else:
    if j==80:w.reset(d)
    u=w.act(d);stage='walk'
  assert np.isfinite(u).all()
  phases.append(stage);ctrl[i]=u
  for j in range(20):
   if j==lag:d.ctrl[:]=u
   t=20*i+j;vel[t]=d.qvel;limit(m,d,cap);mj.mj_step(m,d)
   torque[t]=d.actuator_force;q[t]=d.qpos;com[t]=d.subtree_com[1]
   for row in np.flatnonzero(d.efc_type==int(mj.mjtConstraint.mjCNSTR_LIMIT_JOINT)):
    jid=d.efc_id[row]
    if jid>=1:stops[t,jid-1]=abs(d.efc_force[row])
   for b,(s,k)in enumerate(d.contact.geom):
    if s*k:continue
    mj.mj_contactForce(m,d,b,buf);load[t,cm[s+k]-1]+=buf[0]
  ok[i]=standing(m,d)and np.all(load[t,:2]>3) and load[t,2:].sum()<1
 N=len(phases);T=N*20;cut=wait*20;finish=(wait+after)*20;X=q[:T,7:];tau=torque[:T];v=vel[:T,6:]
 err=np.maximum(0,np.maximum(m.jnt_range[1:,0]-X,X-m.jnt_range[1:,1]))/RAD
 lim=np.minimum(cap,LIMIT*np.clip(3*(1-np.sign(tau)*v/SPEED),.0001,1))
 sat=(abs(tau)>lim-1e-6)
 def stage_info(lo,hi):
  s=slice(lo,hi)
  def peak(z):return np.max(np.convolve(z,np.full(5,.2),'valid'))
  return dict(max_ctrl_step_deg=abs(np.diff(ctrl[lo//20:hi//20],axis=0)).max()/RAD,limit_ms=int(sat[s].any(1).sum()),neck_ms=int(sat[s,5].sum()),work_J=np.maximum(0,v[s]*tau[s]).sum()*.001,neck_work_J=np.maximum(0,v[s,5]*tau[s,5]).sum()*.001,
   stop_Nm=stops[s].max(),stop_ms=int((stops[s].max(1)>.01).sum()),stop_axis=m.actuator(int(stops[s].max(0).argmax())).name,peak5_ground=peak(load[s].sum(axis=1)),peak5_head=peak(load[s,2]),max_deg=err[s].max(),axis=m.actuator(int(err[s].max(0).argmax())).name,
   max_speed=abs(v[s]).max(),drive_speed=np.where(v[s]*tau[s]>.001,abs(v[s]),0.).max(),nonmouth_max=np.delete(err[s],9,axis=1).max(),
   max_head=load[s,2].max(),rms_torque=np.sqrt(np.mean(tau[s]**2,0)).max(),motor_ms=sat[s].sum(0))
 r=stage_info(cut,finish);over=stage_info(0,cut)
 passed=bool(ok[wait+after-50:wait+after].all());fallen0=bool(np.min(q[:cut,2])<.15 or np.max(load[:cut,2:])>3)
 settle=None
 if passed:
  erridx=np.where(~ok[wait:wait+after])[0];settle=(erridx[-1]+1)*.02 if len(erridx)else 0.
 result=dict(**args,planner=agent.adapt,route=agent.route,entry=measure,branch=branch,down=fallen0,stable=passed,getup=passed and fallen0,settle=settle,rise_start=rise_start,
  within=bool(fallen0 and passed and r['max_deg']<=.01 and r['drive_speed']<SPEED+1e-6),fall=over,rise=r,elapsed=T/1000.,walk_m=(com[T-1,:2]-com[finish-1,:2]).tolist()if T>finish else None)
 if args.get('relax'):result['rest_tick']=relax.switch
 if out is not None:
  out=Path(out);out.mkdir(exist_ok=True,parents=True)
  tag=args.get('tag',name);np.savez_compressed(out/(tag+'.npz'),q0=q0,qpos=q[:T],torque=tau,vel=vel[:T],com=com[:T],ctrl=ctrl[:N],stop=stops[:T],touch=load[:T],ok=ok[:N],phase=phases)
  save(out/(tag+'.json'),result)
 return result
def variants(case):
 yield dict(case=case)
 for k,vs in dict(pitch=[-2,2],roll=[-2,2],g=[200,230,240,300],wait=[1.8,2.2],mu=[.55,.9],ratio=[.9],lag=[3,7]).items():
  for v in vs:yield dict(case=case,**{k:v})
def evaluate(args):
 job,out=args
 a=run(job,out)
 print(job,a['route'],a['branch'],int(a['getup']),int(a['within']),*[round(a['rise'][s],3)for s in ['max_deg','peak5_head','limit_ms','max_speed']],flush=True)
 return a
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--plan',choices=['matched','blind','online','calibrated','refine','edge']);p.add_argument('cases',nargs='+');p.add_argument('--jobs',type=int,default=3);p.add_argument('--matrix',action='store_true');p.add_argument('--seconds',type=float,default=6);p.add_argument('--out',type=Path,default=D/'replay')
 a=p.parse_args();a.out.mkdir(exist_ok=True,parents=True)
 jobs=[({**job,'after':a.seconds,'plan':a.plan},a.out if len(job)==1 else None) for c in a.cases for job in (variants(c) if a.matrix else [dict(case=c)])]
 with Pool(a.jobs)as p:
  results=list(p.imap(evaluate,jobs,chunksize=1))
 save(a.out/'tests.json',results)
