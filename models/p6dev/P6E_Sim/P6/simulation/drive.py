"""P6 in-simulator control. All state and target angles are SI radians. No device access."""
from pathlib import Path
import numpy as np, mujoco as mj, json
from feedback import TrimPolicy
from foot import sole_vertices,swing_events
from rebuild import massprops
import xml.etree.ElementTree as ET
D=Path(__file__).resolve().parent; OUT=D.parent/'results'
RAD=np.pi/180.;SPEED=73*np.pi/30;LIMIT=.980665
def read(p):return json.loads(Path(p).read_text())
def save(p,obj):Path(p).write_text(json.dumps(obj,allow_nan=False,ensure_ascii=False,indent=1,default=lambda v:v.tolist())+'\n')
def load(name='balance',grams=235):
 p=D/(name+'.xml')
 if grams==235 or name.startswith('p3'):return mj.MjModel.from_xml_path(str(p))
 from rebuild import change
 new=read(p.with_suffix('.mass.json'));old=read(p.with_suffix('.mass.json'))
 cell=[x for x in new if x['key']=='battery'];assert len(cell)==1 and 100<=grams<=500
 cell[0]['mass_g']=float(grams)
 doc=ET.parse(p);change(doc,new,old);doc.find('compiler').set('meshdir',str(D))
 return mj.MjModel.from_xml_string(ET.tostring(doc.getroot(),encoding='unicode'))
def neutral(m):
 d=mj.MjData(m);mj.mj_resetDataKeyframe(m,d,0);mj.mj_forward(m,d)
 return d
def fwd(q):
 w,x,y,z=q
 return np.array([2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)])
def pose(m,stand):
 d=neutral(m)
 theta,p,k,n,h=np.array(stand)*RAD;q=d.qpos
 q[3:7]=[np.cos(theta/2),0,np.sin(theta/2),0];q[9:14]=[p,k,-theta-p+k,n,h];q[19:22]=-q[9:12]
 q[:3]=[0,0,.29];mj.mj_forward(m,d);q[:3]-=np.mean([d.site(s+'_sole').xpos for s in ('left','right')],axis=0)
 mj.mj_forward(m,d);cm=d.subtree_com[1];ext=np.zeros(m.nv)
 y=np.array([d.site(s+'_sole').xpos[1] for s in ('left','right')])+np.array([-1,1])*.0097
 w=(cm[1]-y[1])/(y[0]-y[1])
 for s,v,yi in zip(('left','right'),[w,1-w],y):mj.mj_applyFT(m,d,-m.opt.gravity*m.body_mass.sum()*v,np.zeros(3),np.array([cm[0],yi,0.]),m.body(s+'_ankle_link').id,ext)
 hold=(d.qfrc_bias-d.qfrc_spring-ext)[6:]
 return q.copy(),hold.round(5)/m.actuator_gainprm[:,0]
class Walk:
 def __init__(self,m,cfg):
  self.m=m;self.config=cfg;self.ref=r=TrimPolicy(m,D/'tuned.json')
  self.q,r.preload=pose(m,cfg['stand'])
  r.p[:]=cfg['parameters'];r.ctrl_ref=self.q[7:]+r.preload;r.pitch_trim=-cfg['stand'][0]
  self.goal=r.ctrl_ref.copy()
 def reset(self,d):
  self.ref.reset(d)
  R=d.xmat[1].reshape(3,3);self.yaw0=np.arctan2(R[1,0],R[0,0])
  c,s=np.cos(self.yaw0),np.sin(self.yaw0);self.R=np.array([[c,s,0],[-s,c,0],[0,0,1]])
  from types import SimpleNamespace
  self.obs=SimpleNamespace(xmat=np.zeros((2,9)),subtree_com=np.zeros((2,3)))
  self.ref.lastx=float((self.R@d.subtree_com[1])[0])
 def act(self,d):
  x=self.obs;x.xmat[1]=(self.R@d.xmat[1].reshape(3,3)).ravel()
  x.subtree_com[1]=self.R@d.subtree_com[1];x.qvel=d.qvel;x.ctrl=d.ctrl
  return d.ctrl+(self.ref.act(x)-d.ctrl)*self.config.get('response',1.0)
def limits(m,d,ratio):
 v=d.qvel[6:]/SPEED
 m.actuator_forcerange[:,0]=-LIMIT*np.maximum(.00001,np.minimum(ratio,3*(1+v)))
 m.actuator_forcerange[:,1]=LIMIT*np.maximum(.00001,np.minimum(ratio,3*(1-v)))
def run(m,cfg,n=20,ratio=1,lag=0,seed=12,record=None,interp=1,start=False):
 # 20 ms loop with 1 ms integration. With start=False start at the gait's own static trim.
 r=Walk(m,cfg);d=neutral(m)
 if not start:
  d.qpos[:]=r.q;d.ctrl[:]=r.goal;mj.mj_forward(m,d)
 r.reset(d);N=round(n*50)
 rng=np.random.default_rng(seed);delays=rng.integers(0,lag+1,N) if lag else np.zeros(N,dtype=int)
 name=[m.actuator(i).name for i in range(m.nu)];lim=np.array([read(D/'bounds.json')[k]for k in name])*RAD
 F=np.zeros((N+1,2));height=F.copy();feet=np.empty((N+1,2,3));cm=np.empty((N+1,3));yaw=np.zeros(N+1)
 raw=np.zeros((N*20,15));vel=raw.copy();tau=raw.copy();q=np.empty((N*20,22));ctrl=np.empty((N,15));fz=np.zeros(N*20);other=0.;speed=0
 side=np.zeros(m.ngeom,int)
 for i in range(m.ngeom):
  if m.geom_bodyid[i]==6:side[i]=1
  if m.geom_bodyid[i]==16:side[i]=2
 soles=[sole_vertices(m,a)for a in ('left','right')]
 kp=m.actuator_gainprm[:,0];kv=m.actuator_biasprm[:,2];a=np.zeros(6)
 j=0
 for i in range(N+1):
  R=d.xmat[1].reshape(3,3);yaw[i]=np.arctan2(R[1,0],R[0,0]);cm[i]=d.subtree_com[1];feet[i]=d.site_xpos[1:]
  for l,(g,v) in enumerate(soles):height[i,l]=d.geom_xpos[g,2]+np.min(v@d.geom_xmat[g].reshape(3,3)[2])
  for ci,(g,k) in enumerate(d.contact.geom):
   if g and k:continue
   mj.mj_contactForce(m,d,ci,a);idx=side[g+k]
   if idx:F[i,idx-1]+=a[0]
   else:other=max(other,a[0])
  if i==N or abs(yaw[i])>.65 or abs(R[2,1])>.4 or cm[i,2]<.174:break
  if start and i<50:
   z=(i+1)/50;u=m.key_ctrl[0]+(r.goal-m.key_ctrl[0])*z*z*(3.-2*z)
  elif start and i<80:u=r.goal
  else:
   if start and i==80:r.reset(d)
   u=r.act(d)
  ctrl[i]=u;prev=d.ctrl.copy();delay=delays[i]
  for l in range(20):
   if l==delay:d.ctrl[:]=prev+(u-prev)/interp if interp>1 else u
   if interp>1 and l==10+delay:d.ctrl[:]=u
   limits(m,d,ratio)
   mj.mj_step(m,d)
   q[j]=d.qpos;raw[j]=kp*(d.ctrl-d.actuator_length)+kv*d.actuator_velocity;vel[j]=d.actuator_velocity;tau[j]=d.actuator_force;fz[j]=d.qfrc_constraint[2]
   j+=1
 sl=slice(0,i+1);t=np.arange(i+1)*.02
 ev=[e for e in swing_events(t,feet[sl],height[sl],F[sl])if e['foot_swing_dx_mm']>1]
 alt=sum(e['side']!=y['side']for e,y in zip(ev,ev[1:]))
 X=q[:j,7:];rms=np.sqrt(np.mean(tau[:j]**2,axis=0));p99=np.quantile(abs(raw[:j]),.99,axis=0);peak=abs(raw[:j]).max(axis=0)
 sat=(abs(raw[:j]-tau[:j])>1.e-6)
 err=np.maximum(0,np.maximum(X-lim[:,1],lim[:,0]-X)).max(axis=0)/RAD
 dx,dy,_=cm[i]-cm[0]
 info=dict(n=n,duration=i*.02,ratio=ratio,lag=lag,seed=seed,interp=interp,start=start,mass_g=m.body_mass.sum()*1000,dx=dx,dy=dy,yaw_deg=yaw[i]/RAD,other_N=other,alternations=int(alt),events=len(ev),max_err=err.max(),axis_err=name[err.argmax()],p99=p99.max(),worst=name[p99.argmax()],rms=rms.max(),peak=peak.max(),drive_max=np.max(np.where(tau[:j]*vel[:j]>0,abs(vel[:j]),0.)),sat_ms=int(sat.any(1).sum()),sat_pct=sat.any(1).mean()*100,ankle_ms=int(sat[:,[4,14]].any(axis=1).sum()),axis={n:dict(p99=p99[k],peak=peak[k],rms=rms[k],ms=int(sat[:,k].sum()),err=err[k])for k,n in enumerate(name)})
 info['pass']=bool(i==N and alt>3.3*(n-1.6*start) and dx>.045*(n-.9-1.6*start) and abs(dy)<.14 and err.max()<1.e-6 and other<1)
 if record:
  np.savez_compressed(str(record)+'.npz',qpos=q[:j],torque=tau[:j],requested=raw[:j],vel=vel[:j],ctrl=ctrl[:i],fz=fz[:j],com=cm[sl],yaw=yaw[sl],feet=feet[sl],height=height[sl],loads=F[sl])
  save(str(record)+'.json',dict(info,footfalls=ev))
 return info
