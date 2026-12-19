from scan import *
from feedback import TrimPolicy
from top import load
import scan as s
A=D/'study/simulation'
def begin():
 global m,d,r,q0,lo,hi,sole,ctrl
 m=mj.MjModel.from_xml_path(str(A/'balance.xml'));d=mj.MjData(m)
 ctrl=m.actuator_forcerange.copy()
 sole=[i for i in range(m.ngeom) if any(m.geom(i).name.startswith(x+'_sole_') for x in ('left','right'))]
 r=TrimPolicy(m,A/'tuned.json');r.pitch_trim=12.7
 lo,hi=np.deg2rad(list(json.loads((A/'bounds.json').read_text()).values())).T
def forward(a):
 i,ratio,lag,soft,params=a
 m.actuator_forcerange[:]=ctrl*ratio
 m.geom_solref[sole,0]=soft*.001
 mj.mj_resetDataKeyframe(m,d,0);mj.mj_forward(m,d)
 r.reset(d);r.p[:]=params
 z0=d.subtree_com[1].copy();yaw=0
 for j in range(1000):
  target=r.act(d)
  for k in range(20):
   if k==lag:d.ctrl[:]=target
   mj.mj_step(m,d)
   n=20*j+k;Q[n]=d.qpos[7:];T[n]=d.actuator_force;V[n]=d.actuator_velocity
  tilt=abs(np.arctan2(d.xmat[1,3],d.xmat[1,0]));yaw=max(yaw,tilt)
  x=Q[j*20:n+1];H[j]=d.site_xpos[1:,2]
  if (x>hi).any() or (x<lo).any() or tilt>.75 or d.subtree_com[1,2]<z0[2]*.72 or abs(d.xmat[1,7])>.5:break
 dx,dy,dz=d.subtree_com[1]-z0
 Y=T[:n+1];rms=np.mean(Y*Y,0)**.5
 return dict(id=i,ratio=ratio,lag=lag,soft=soft,sec=(j+1)*.02,dx=dx,dy=dy,yaw=yaw/deg,rms=max(rms),hip=max(rms[[2,12]]),knee=max(rms[[3,13]]),ankle=max(rms[[4,14]]),neck=rms[5],sat=100*np.mean(np.max(abs(Y),axis=1)>.980665*ratio-1e-6),p99=max(np.percentile(abs(Y),99,axis=0)),hgt=min(np.percentile(H[:j+1],90,axis=0))*1000,vmax=max(np.max(abs(V[:n+1]),axis=0)),ctrl=json.dumps(list(params)))
T,Q,V=np.zeros((3,20000,15));H=np.zeros((1000,2))
def grid():
 begin();trials=[];z=0
 for softness in [2,3,4,5,6,8,10,12]:
  for l,w in [(0,1),(5,1),(10,1),(0,.85)]:
   trials.append((z,w,l,softness,r.p))
  z+=1
 for kp,kd,ka in itertools.product([.7,.85,1,1.15,1.3],[.45,.7,1,1.2,1.45],[.75,1,1.25]):
  v=r.p.copy()
  v[18]*=kp;v[19]*=kd;v[24]*=ka
  for l,w in [(0,1),(5,1),(10,1),(0,.85)]:trials.append((z,w,l,2,v))
  z+=1
 with mp.Pool(9,initializer=begin) as p:
  data=[]
  for v in p.imap(forward,trials):
   data.append(v)
   if len(data)%4==0:
    g=data[-4:]
    print(v['id'],*[f"{u['sec']:.1f}/{u['dx']:.2f}/{u['dy']:.2f}/{u['rms']:.3f}/{u['sat']:.1f}"for u in g],flush=True)
    write('sensitivity',data)
if __name__=='__main__':grid()
