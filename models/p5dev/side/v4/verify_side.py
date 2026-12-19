"""Independent floating-base replay and held-out tests. Does not issue hardware commands."""
import argparse, hashlib, json, sys
from pathlib import Path
import numpy as np, mujoco as mj
from side_policy import Controller,SideBrace,up
HERE=Path(__file__).resolve().parent
def find():
 for base in HERE.parents:
  for p in (base,base/'p4dev'/'MicroDuck_SM30BL_P4'):
   if (p/'simulation/balance.xml').exists():return p
 raise FileNotFoundError('Supply the P4 or P5 root directory')
def digest(f):return hashlib.sha256(f.read_bytes()).hexdigest()
def plain(v):
 if isinstance(v,np.ndarray):return v.tolist()
 return v.item()
def write(f,x):f.write_text(json.dumps(x,ensure_ascii=False,indent=1,allow_nan=False,default=plain)+'\n')
SCALE=np.pi/180.
LIMIT=.980665
WMAX=73.*2*np.pi/60.
def release(m,c,pitch,roll,drop):
 d=mj.MjData(m);mj.mj_resetDataKeyframe(m,d,0)
 p,r={'left':(0,-90),'right':(0,90),'fl':(-12,-47),'fr':(-12,47)}[c]
 p=(p+pitch)*SCALE/2;r=(r+roll)*SCALE/2
 d.qpos[3:7]=[np.cos(p)*np.cos(r),np.cos(p)*np.sin(r),np.sin(p)*np.cos(r),-np.sin(p)*np.sin(r)]
 d.qpos[:3]=0;mj.mj_forward(m,d)
 d.qpos[2]=drop-min(c.dist for c in d.contact if m.geom('ground').id in c.geom)
 mj.mj_forward(m,d)
 return d
def stats(m,x):
 q=x[:,:22];vel=x[:,22:43];torque=x[:,43:58];f=x[:,58]
 e=np.maximum(m.jnt_range[1:,0]-q[:,7:],q[:,7:]-m.jnt_range[1:,1])/SCALE
 e=np.maximum(e.max(0),0)
 return dict(ms=len(q),force_5ms_N=np.convolve(f,np.ones(5)*.2,'valid').max(),force_1ms_N=f.max(),max_speed_rad_s=np.abs(vel[:,6:]).max(),max_driving_rad_s=np.where(vel[:,6:]*torque>.001,np.abs(vel[:,6:]),0.).max(),max_excess_deg=e.max(),excess_joint=m.actuator(e.argmax()).name if e.max()>0 else None,limit_ms=int((abs(torque)>LIMIT-1.e-6).any(1).sum()))
def episode(m,case,brace=False,rest=2000,pitch=0.,roll=0.,drop=.002,lag=0,mu=.75):
 d=release(m,case,pitch,roll,drop)
 m.geom_friction[m.geom_contype>0,0]=mu
 pi=Controller(m);b=SideBrace(m);b.reset(d);x=np.zeros((11000,59));u=np.zeros((550,15));phase=[]
 hold=d.ctrl.copy()
 t=0
 for i in range(len(u)):
  if i*20==rest:
   pi.reset(d);entry=up(d.qpos[3:7])
  if i*20<rest:
   goal=b.act(d)if brace else hold;phase.append('brace'if brace else 'passive')
  else:
   goal=pi.act(d);phase.append(pi.phase)
  u[i]=goal
  for j in range(20):
   if j==lag:d.ctrl[:]=goal
   speed=d.qvel[6:]/WMAX
   m.actuator_forcerange[:,0]=-np.minimum(LIMIT,LIMIT*np.clip((1+speed)*3,.0001,1.))
   m.actuator_forcerange[:,1]= np.minimum(LIMIT,LIMIT*np.clip((1-speed)*3,.0001,1.))
   mj.mj_step(m,d)
   x[t,:22]=d.qpos;x[t,22:43]=d.qvel;x[t,43:58]=d.actuator_force;x[t,58]=d.qfrc_constraint[2];t+=1
  if pi.failed or pi.done:break
 x=x[:t];u=u[:len(phase)];p=next((i for i,a in enumerate(phase) if a=='lever'),-1)
 result=dict(done=bool(pi.done),phase=pi.phase,up_entry=entry,up_end=up(d.qpos[3:7]),qvel_end_norm=np.linalg.norm(d.qvel),first_lever_ms=p*20,retry_count=pi.retries,pre=stats(m,x[:rest]),transfer=stats(m,x[rest:]))
 return result,x,u,phase
def settings(n):
 if not n:
  for c in ('left','right','fl','fr'):
   yield dict(case=c)
   if c in ('fl','fr'):yield dict(case=c,brace=True)
  return
 rng=np.random.default_rng(331925)
 for k in range(n):
  for c in ('left','right','fl','fr'):
   yield dict(case=c,brace=c in ('fl','fr'),rest=int(rng.choice([1200,1600,1800,2000,2200,2400])),pitch=float(rng.uniform(-3,3)),roll=float(rng.uniform(-3,3)),drop=float(rng.uniform(.0005,.004)),lag=int(rng.integers(0,6)),mu=float(rng.uniform(.62,.88)))
def main():
 a=argparse.ArgumentParser();a.add_argument('--root',type=Path);a.add_argument('--out',type=Path,default=HERE/'replay')
 a.add_argument('--random',type=int,default=0);a.add_argument('--stride',type=int,default=1)
 args=a.parse_args();out=args.out;out.mkdir(exist_ok=True,parents=True)
 root=args.root or find();xml=root/'simulation/balance.xml'
 m=mj.MjModel.from_xml_path(str(xml));assert m.opt.timestep==.001 and m.nu==15
 if args.stride:
  sys.path.insert(0,str(root/'geom'));from cadcheck import Guard
  g=Guard(xml=xml,groups=True)
 records=[]
 for j,p in enumerate(settings(args.random)):
  v,x,u,modes=episode(m,**p);name=p['case']+('_brace'if p.get('brace')else'')
  if args.stride:
   stride=args.stride;cad=g.audit(x[::stride,:22],ground=not args.random)
   hits=sorted(set(i*stride for values in cad['hits'].values()for i in values))
   v['cad_pre']=sum(i<p.get('rest',2000)for i in hits);v['cad_transfer']=len(hits)-v['cad_pre'];v['hit_pairs']=list(cad['hits'])
   if not args.random:write(out/(name+'_cad.json'),cad)
  if not args.random:np.savez_compressed(out/(name+'.npz'),qpos=x[:,:22],qvel=x[:,22:43],tau=x[:,43:58],force_z=x[:,58],control50=u,stages=modes)
  records.append(dict(settings=p,**v))
  print(j,name,v['done'],round(v['up_end'][2],4),round(v['pre']['force_5ms_N'],1),round(v['transfer']['force_5ms_N'],1),round(v['pre']['max_excess_deg'],3),round(v['transfer']['max_excess_deg'],3),v.get('cad_pre'),v.get('cad_transfer'),flush=True)
  write(out/('random.json' if args.random else 'nominal.json'),dict(xml_sha256=digest(xml),policy_sha256=digest(HERE/'side_policy.py'),params_sha256=digest(HERE/'side_params.json'),mujoco=mj.__version__,mass_kg=m.body_mass.sum(),cad_stride=args.stride,records=records))
if __name__=='__main__':main()
