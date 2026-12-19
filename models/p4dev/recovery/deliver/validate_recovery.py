"""Offline verification of the removable rocker assembly. Requires NumPy and MuJoCo."""
from pathlib import Path
from multiprocessing import Pool
import json, argparse, hashlib
import xml.etree.ElementTree as ET
import numpy as np
import mujoco as mj
from coach import Controller, RAD

ROOT=Path(__file__).resolve().parent
XML=ROOT.parent/'simulation/trainer.xml'
if not XML.exists(): XML=ROOT.parent/'MicroDuck_SM30BL_P4/simulation/trainer.xml'
DEFAULT=ROOT/'results'
POSES={'ff':(28,0),'fb':(-41,0),'prone':(90,0),'back':(-90,0),
       'fl':(-12,-47),'fr':(-12,47),'left':(0,-90),'right':(0,90)}
WMAX=73*2*np.pi/60
TMAX=.980665

def save(path,data):
 path.write_text(json.dumps(data, indent=1, ensure_ascii=False, allow_nan=False,
                            default=lambda a:a.tolist())+'\n')

def up(q):
 w,x,y,z=np.asarray(q).T
 return np.array([2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]).T

def setup(m,case,extra=0,roll=0,drop=.002):
 """The reference joint configuration is rotated and released from the specified clearance."""
 d=mj.MjData(m)
 mj.mj_resetDataKeyframe(m,d,0)
 if case!='stand':
  p,r=POSES[case]
  p=(p+extra)*RAD/2
  r=(r+roll)*RAD/2
  d.qpos[3:7]=[np.cos(p)*np.cos(r),np.cos(p)*np.sin(r),np.sin(p)*np.cos(r),-np.sin(p)*np.sin(r)]
  d.qpos[:3]=0
  mj.mj_forward(m,d)
  h=min(c.dist for c in d.contact if m.geom('ground').id in c.geom)
  d.qpos[2]=drop-h
 mj.mj_forward(m,d)
 return d

def build(xml=XML,battery_g=235,mu=.75,rail_solref=.003):
 """Change battery mass in torso CAD coordinates. Preserve the nominal command preload."""
 if battery_g==235:
  m=mj.MjModel.from_xml_path(str(xml))
 else:
  tree=ET.parse(xml)
  tree.find("compiler").set("meshdir",str(xml.parent.resolve()))
  b=tree.find('.//body[@name="torso"]/inertial')
  parts=json.loads(xml.with_suffix('.mass.json').read_text())
  old=next(x for x in parts if x['key']=='battery')
  assert old['mass_g']==235
  dm=(battery_g-old['mass_g'])*.001
  w=float(b.get('mass'))
  cm=np.fromstring(b.get('pos'),sep=' ')
  pt=np.array(old['com_cad_mm'])*.001-[0,0,.18]
  offset=cm-pt
  I=dm*np.array(old['unit_inertia_m2'])+w*dm/(w+dm)*((offset@offset)*np.eye(3)-np.outer(offset,offset))
  v=np.fromstring(b.get('fullinertia'),sep=' ')+I[[0,1,2,0,0,1],[0,1,2,1,2,2]]
  b.set('fullinertia',' '.join(map(str,v)))
  b.set('mass',str(w+dm))
  b.set('pos',' '.join(map(str,(w*cm+dm*pt)/(w+dm))))
  m=mj.MjModel.from_xml_string(ET.tostring(tree.getroot(),encoding='unicode'))
 for i in range(m.ngeom):
  if m.geom(i).name.startswith('arc_'):
   m.geom_solref[i,0]=rail_solref
 if mu!=.75:m.geom_friction[m.geom_contype>0,0]=mu
 return m

def classify(m):
 """Group contacts by real moving body. Each foot includes the plantar pads and the ankle CAD hull."""
 feet=np.zeros(m.ngeom,dtype=int)
 for idx,name in enumerate(['left_ankle_link','right_ankle_link'],1):
  feet[m.geom_bodyid==m.body(name).id]=idx
 for g in range(m.ngeom):
  if m.geom(g).name.startswith('arc_rocker_L_'):feet[g]=3
  if m.geom(g).name.startswith('arc_rocker_R_'):feet[g]=4
 return feet

def run(case,battery_g=235,extra=0,roll=0,drop=.002,lag_ms=0,
        cap=TMAX,dt=.001,mu=.75,rail_solref=.003,sec=9.,savepath=None,xml=XML,wait_ms=0):
 m=build(xml=xml,battery_g=battery_g,mu=mu,rail_solref=rail_solref)
 m.opt.timestep=dt
 d=setup(m,case,extra,roll,drop)
 policy=Controller(m)
 n=round(sec*50)
 stride=round(.02/dt)
 delay=round(lag_ms*.001/dt)
 wait=round(wait_ms*.05)
 assert 0<=delay<stride and 0<=cap<=TMAX and np.isclose(stride*dt,.02)
 T=n*stride
 q=np.empty((T,22));v=np.empty((T,21));tau=np.empty((T,15))
 com=np.empty((T,3));u=np.empty_like(tau)
 demand=np.empty((T,15))
 contact=np.zeros((T,5));modes=[]
 feet=classify(m)
 ground=m.geom('ground').id
 buf=np.zeros(6)
 q0=d.qpos.copy()
 for i in range(n):
  if i==wait:policy.reset(d)
  goal=d.ctrl.copy() if i<wait else policy.act(d)
  modes.append(policy.phase)
  for j in range(stride):
   if j==delay:d.ctrl[:]=goal
   t=i*stride+j
   v[t]=d.qvel
   speed=v[t,6:]/WMAX
   # Independent of the controller. Opposing torque remains available for braking.
   m.actuator_forcerange[:,0]=-np.minimum(cap,TMAX*np.clip((1+speed)*3,.0001,1.))
   m.actuator_forcerange[:,1]= np.minimum(cap,TMAX*np.clip((1-speed)*3,.0001,1.))
   mj.mj_step(m,d)
   u[t]=d.ctrl;q[t]=d.qpos;com[t]=d.subtree_com[1];tau[t]=d.actuator_force
   demand[t]=m.actuator_gainprm[:,0]*(d.ctrl-d.actuator_length)+m.actuator_biasprm[:,2]*d.actuator_velocity
   for k,(a,b) in enumerate(d.contact.geom):
    if a==ground or b==ground:
     mj.mj_contactForce(m,d,k,buf)
     contact[t,feet[b if a==ground else a]]+=buf[0]
 ref=up(m.key_qpos[0,3:7])
 tilt=np.degrees(np.arccos(np.clip(up(q[:,3:7])@ref,-1,1)))
 err=np.maximum(m.jnt_range[1:,0]-q[:,7:],q[:,7:]-m.jnt_range[1:,1])/RAD
 drive=np.where(v[:,6:]*tau>.001,abs(v[:,6:]),0.)
 limit=np.minimum(cap,TMAX*np.clip((1-np.sign(tau)*v[:,6:]/WMAX)*3,.0001,1))
 sat=np.any(abs(tau)>limit-1.e-6,axis=1)
 good=(tilt<5)&(abs(q[:,2]-m.key_qpos[0,2])<.012)&(np.linalg.norm(v[:,:3],axis=1)<.06)
 good&=np.linalg.norm(v[:,3:6],axis=1)<.45
 good&=np.all(contact[:,1:3]>3,axis=1)&(contact[:,[0,3,4]].sum(axis=1)<1)
 stable=bool(policy.phase=='hold' and good[-round(1/dt):].all())
 def when(mode):
  return modes.index(mode)*.02 if mode in modes else None
 def smooth(x,ms=5):
  k=round(.001*ms/dt)
  return np.convolve(x,np.ones(k)/k,'valid').max()
 peak=np.max(abs(tau),axis=0)
 rms=np.sqrt(np.mean(tau**2,axis=0))
 bodies=[m.actuator(i).name for i in range(m.nu)]
 worst=m.actuator(int(np.max(err,axis=0).argmax())).name
 gains_ok=bool(drive.max()<=WMAX and abs(tau).max()<=cap+1e-8)
 over=max(0.,float(err.max()))
 out=dict(case=case,mode=policy.kind,angular_offset_deg=[extra,roll],
          clearance_mm=drop*1000,battery_g=battery_g,mass_kg=m.body_mass.sum(),
          delay_ms=lag_ms,wait_ms=wait_ms,cap_Nm=cap,mu=mu,dt=dt,rail_solref=rail_solref,
          phase=policy.phase,transfer_s=when('rise'),hold_s=when('hold'),
          stance_last_second=stable,final_error_deg=tilt[-1],final_height_m=q[-1,2],
          final_contact_N=contact[-1].tolist(),maximum_active_rad_s=drive.max(),
          maximum_abs_rad_s=abs(v[:,6:]).max(),maximum_torque_Nm=abs(tau).max(),
          peak_Nm_by_motor=dict(zip(bodies,peak)),rms_Nm_by_motor=dict(zip(bodies,rms)),
          saturated_ms=sat.sum()*dt*1000,
          max_uncapped_PD_Nm=abs(demand).max(),
          time_saturated_by_motor_ms=dict(zip(bodies,(abs(tau)>limit-1.e-6).sum(axis=0)*dt*1000)),
          mechanical_limit_over_deg=over,mechanical_limit_joint=worst,
          angle_range_deg={key:[x,y]for key,x,y in zip(bodies,q[:,7:].min(axis=0)/RAD,q[:,7:].max(axis=0)/RAD)},
          peak_ground_N=contact.sum(axis=1).max(),peak_5ms_ground_N=smooth(contact.sum(axis=1)),
          peak_rail_LR_N=contact[:,3:].max(axis=0),
          peak_5ms_rail_LR_N=[smooth(contact[:,3]),smooth(contact[:,4])],
          returned_inside_envelope=bool(stable and gains_ok and over<=.01))
 if savepath:
  np.savez_compressed(savepath,dt=dt,q0=q0,qpos=q,vel=v,torque=tau,com=com,ctrl=u,
                      load=contact.sum(axis=1),mode=modes,touch=contact,angle=tilt)
 return out

def tasks(outdir,matrix=False):
 for case in ['ff','fb','prone','back']:
  yield 'nominal',dict(case=case,savepath=outdir/(case+'.npz'))
 for case in ['fl','fr']:
  yield 'lateral',dict(case=case,savepath=outdir/(case+'.npz'))
 if not matrix:return
 for case in ['ff','fb','prone','back']:
  for g in [200,250,300]:
   yield 'battery',dict(case=case,battery_g=g)
  yield 'integration',dict(case=case,dt=.0005)
  yield 'derated',dict(case=case,cap=.88)
  for delay in [10,20,60,200]:
   yield 'latency',dict(case=case,lag_ms=delay%20,wait_ms=delay-delay%20)
  for ref in [.009,.016]:
   yield 'softer_proxy',dict(case=case,rail_solref=ref)
  for sign in [-1,1]:
   yield 'displaced',dict(case=case,extra=sign*3,roll=sign*2)
  yield 'touching',dict(case=case,drop=0.)
  yield 'friction',dict(case=case,mu=.45)
 for case,sign in [('fl',1),('fr',-1)]:
  for value in [24,32,38,43]:
   yield 'side_envelope',dict(case=case,roll=sign*(47-value))

def verify(item):
 group,cfg=item
 result=run(**cfg)
 print(group,cfg['case'],result['phase'],result['stance_last_second'],result['returned_inside_envelope'],
       result['hold_s'],round(result['mechanical_limit_over_deg'],3),flush=True)
 return dict(group=group,**result)

def main():
 ap=argparse.ArgumentParser(description=__doc__)
 ap.add_argument('--matrix',action='store_true')
 ap.add_argument('--jobs',type=int,default=2)
 ap.add_argument('--out',type=Path,default=DEFAULT)
 ns=ap.parse_args()
 ns.out.mkdir(parents=True,exist_ok=True)
 jobs=list(tasks(ns.out,ns.matrix))
 with Pool(ns.jobs)as pool:
  trials=list(pool.imap(verify,jobs))
 table={}
 for name in dict.fromkeys(c['group']for c in trials):
  items=[v for v in trials if v['group']==name]
  table[name]=dict(tests=len(items),stood=sum(z['stance_last_second']for z in items),
                   in_envelope=sum(z['returned_inside_envelope']for z in items))
 files=[XML,XML.with_suffix('.mass.json'),ROOT/'coach.py',ROOT/'opts.json',Path(__file__).resolve()]
 meta=dict(mujoco=mj.__version__,numpy=np.__version__,sha256={f.name:hashlib.sha256(f.read_bytes()).hexdigest()for f in files})
 save(ns.out/'tests.json',dict(meta=meta,summary=table,trials=trials))
 print(json.dumps(table,indent=1))

if __name__=='__main__':main()
