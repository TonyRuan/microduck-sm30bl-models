"""Classify release orientation, simulate through fall and recovery. No base commands."""
from core import *
from controller import Controller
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
def run(args,out=None):
 name=args['case'];seat=args.get('seat',False)
 if seat:
  from probe.seat import apparatus,support,indexes
  m=apparatus(args);bounds=model(235,.75).jnt_range.copy()
 else:m=model(args.get('g',235),args.get('mu',.75))
 if not seat:bounds=m.jnt_range
 cap=LIMIT*args.get('ratio',1.);lag=args.get('lag',0)
 wait=100;after=round(args.get('after',10.5)*50);walk=round(args.get('walk',0)*50)
 d=setup(m,name,args.get('pitch',0),args.get('roll',0),args.get('drop',.002))
 if args.get('preview'):
  from predict import Preview
  agent=Preview(m,d,lag,cap)
 else:agent=Controller(m,d,seat=seat and args.get('tuned',False))
 cm=contactmap(m);buf=np.zeros(6);N=wait+after+walk;T=N*20
 q=np.empty((T,22));vel=np.empty((T,21));ctrl=np.empty((N,15));torque=np.empty((T,15));com=np.empty((T,3));load=np.zeros((T,5))
 stops=np.zeros((T,15));ok=np.zeros(N,bool);phases=[];stages=[];u0=m.key_ctrl[0].copy();q0=d.qpos.copy()
 up=fwd(m.key_qpos[0,3:7]);branch=None;passed=False;rise_start=None;measure=None
 for i in range(N):
  if i<wait+after:
   if i==wait:measure=dict(up=fwd(d.qpos[3:7]),height=d.qpos[2],omega=d.qvel[3:6].copy())
   u,stage=agent.act(d)
   if args.get('drop_at',-1)<=i<args.get('drop_at',-1)+args.get('miss',0):
    u=d.ctrl.copy();stage='bus_hold'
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
   t=20*i+j;vel[t]=d.qvel;limit(m,d,cap)
   if seat:stops[t,indexes]=support(args,d)
   mj.mj_step(m,d)
   torque[t]=d.actuator_force;q[t]=d.qpos;com[t]=d.subtree_com[1]
   for row in np.flatnonzero(d.efc_type==int(mj.mjtConstraint.mjCNSTR_LIMIT_JOINT)):
    jid=d.efc_id[row]
    if jid>=1:stops[t,jid-1]=abs(d.efc_force[row])
   for b,(s,k)in enumerate(d.contact.geom):
    if s*k:continue
    mj.mj_contactForce(m,d,b,buf);load[t,cm[s+k]-1]+=buf[0]
  ok[i]=standing(m,d)and np.all(load[t,:2]>3) and load[t,2:].sum()<1
 N=len(phases);T=N*20;cut=wait*20;finish=(wait+after)*20;X=q[:T,7:];tau=torque[:T];v=vel[:T,6:]
 err=np.maximum(0,np.maximum(bounds[1:,0]-X,X-bounds[1:,1]))/RAD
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
 result=dict(**args,retries=getattr(agent,'retries',0),by125=bool(fallen0 and ok[575:625].all()),selection=getattr(agent,'log',None),aborted=bool(agent.abort),route=agent.route,entry=measure,turn_start=agent.info["turn_start"],down=fallen0,stable=passed,getup=passed and fallen0,settle=settle,rise_start=agent.info["rise_start"],
  within=bool(fallen0 and passed and r['max_deg']<=.01 and r['drive_speed']<SPEED+1e-6),fall=over,rise=r,elapsed=T/1000.,walk_m=(com[T-1,:2]-com[finish-1,:2]).tolist()if T>finish else None)
 if out is not None:
  out=Path(out);out.mkdir(exist_ok=True,parents=True)
  tag=args.get('tag',name);np.savez(out/(tag+'.npz'),q0=q0,qpos=q[:T],com=com[:T].astype('f'),ctrl=ctrl[:N],stop=stops[:T].max(1).astype('f'),touch=load[:T].astype('f'),ok=ok[:N],phase=phases,torque=tau,vel=v)
  save(out/(tag+'.json'),result)
 return result
def evaluate(job):
 args,out=job
 a=run(args,out)
 print(args.get('tag',args['case']),a['route'],int(a['aborted']),int(a['getup']),a['settle'],*[round(a['rise'][s],3)for s in ['max_deg','peak5_head','stop_Nm','limit_ms','max_speed']],a['walk_m'],flush=True)
 return a
def trials(mode):
 if mode=='nominal':return [dict(case=c)for c in POSES]+[dict(case='back',after=7.,walk=7.,tag='afterwalk')]
 rng=np.random.default_rng(667017)
 if mode=='aligned':return [dict(a,preview=True,after=12.)for a in trials('stress')]
 if mode=='blind':rng=np.random.default_rng(61678058)
 if mode in ('stress','blind'):
  return [dict(case=c,g=int(rng.integers(230,241)),mu=rng.uniform(.66,.84),ratio=rng.uniform(.95,1.),lag=int(rng.integers(1,5)),pitch=rng.uniform(-2,2),roll=rng.uniform(-1.5,1.5),tag=c+str(i))for c in POSES for i in range(5)]
 return [dict(case=c,**{k:v})for c in POSES for k,v in [('lag',2),('g',230),('g',240),('mu',.7),('ratio',.95),('pitch',1.),('pitch',-1.)]]
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--mode',choices=['nominal','stress','single','aligned','blind'],default='nominal');p.add_argument('--jobs',type=int,default=4);p.add_argument('--out',type=Path,default=D/'verified')
 a=p.parse_args();a.out.mkdir(exist_ok=True,parents=True)
 with Pool(a.jobs)as p:results=list(p.imap(evaluate,[(job,a.out if a.mode=='nominal'else None)for job in trials(a.mode)],chunksize=1))
 save(a.out/(a.mode+'.json'),results)
