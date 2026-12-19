from pathlib import Path
import numpy as np, mujoco as mj, json, multiprocessing as mp,sys,itertools,os,time
D=Path(__file__).resolve().parent;B=D.parent.parent/'balance15/study/simulation'
sys.path.insert(0,str(B))
from feedback import TrimPolicy
read=lambda x:json.loads(Path(x).read_text())
save=lambda x,v: Path(x).write_text(json.dumps(v,indent=1,default=lambda i:i.tolist()))
base=np.array(read(B/'timed10.json')['parameters'])
lim=read(B/'bounds.json')
def init(fn=''):
 global m,d,r,lo,hi,ctrl
 m=mj.MjModel.from_xml_path(str(fn or B/'balance.xml'));d=mj.MjData(m)
 ctrl=m.actuator_forcerange.copy()
 r=TrimPolicy(m,B/'timed10.json');r.pitch_trim=12.7
 lo,hi=np.deg2rad(list(lim.values())).T
def run(a):
 i,ratio,lag,params,count=a
 m.actuator_forcerange[:]=ctrl*ratio
 mj.mj_resetDataKeyframe(m,d,0);mj.mj_forward(m,d)
 r.reset(d);r.p=np.array(params)
 z0=d.subtree_com[1].copy();yaw=0;dy0=0
 for j in range(count):
  target=r.act(d)
  for k in range(20):
   if k==lag:d.ctrl[:]=target
   mj.mj_step(m,d)
   n=20*j+k;Q[n]=d.qpos[7:];T[n]=d.actuator_force;V[n]=d.actuator_velocity
  tilt=abs(np.arctan2(d.xmat[1,3],d.xmat[1,0]));yaw=max(yaw,tilt)
  x=Q[j*20:n+1];H[j]=d.site_xpos[1:,2]
  dy0=max(dy0,abs(d.subtree_com[1,1]-z0[1]))
  if (x>hi).any() or (x<lo).any() or tilt>.75 or d.subtree_com[1,2]<z0[2]*.72 or abs(d.xmat[1,7])>.5:break
 dx,dy,dz=d.subtree_com[1]-z0
 Y=T[:n+1];rms=np.mean(Y*Y,0)**.5
 return dict(id=i,ratio=ratio,lag=lag,sec=(j+1)*.02,dx=dx,dy=dy,yaw=yaw*180/np.pi,dy0=dy0,rms=max(rms),hip=max(rms[[2,12]]),knee=max(rms[[3,13]]),ankle=max(rms[[4,14]]),neck=rms[5],sat=100*np.mean(np.max(abs(Y),axis=1)>.980665*ratio-1e-6),hgt=min(np.percentile(H[:j+1],90,axis=0))*1000,vmax=max(np.max(abs(V[:n+1]),axis=0)),ctrl=params)
T,Q,V=np.zeros((3,20000,15));H=np.zeros((1000,2))
def ls(a):
 by=dict(a);s=a['sec'];speed=a['dx']/max(.01,s-1)
 return (20-s)+4*max(0,.079-speed)+2.5*max(0,speed-.092)+a['dy0']+.002*a['yaw']+.04*max(0,6.-a['hgt'])+1.25*a['rms']+.005*a['sat']
def callback(vs):
 return ' '.join(f"{v['sec']:.1f}/{v['dx']:.2f}/{v['dy']:.3f}/{v['yaw']:.1f}/{v['rms']:.3f}/{v['sat']:.1f}" for v in vs)
def sample(vs,out,sc,cnt=1000):
 jobs=[(i,r,lag,u,cnt)for i,u in enumerate(vs) for r,lag in sc]
 with mp.Pool(6,initializer=init)as w:
  rr=[]
  for v in w.imap(run,jobs):
   rr.append(v)
   if len(rr)%len(sc)==0:
    print(v['id'],callback(rr[-len(sc):]),flush=True)
    if v['id']%12==0:save(out,rr)
  save(out,rr)
if __name__=='__main__':
 vs=[]
 for k,g in [(27,.15),(29,.07),(28,.15),(26,.07),(21,.04),(22,.13),(23,.1),(4,.045),(5,.003),(6,.1)]:
  for off in [1,-1,2,-2]:
   x=base.copy();x[k]+=off*g;vs.append(x)
 vs=[base]+vs
 sample(vs,'s1.json',[(1,0),(1,10)])
