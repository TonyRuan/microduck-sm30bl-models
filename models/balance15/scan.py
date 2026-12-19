from pathlib import Path
import numpy as np, json, sys, csv, itertools, multiprocessing as mp
import mujoco as mj
from feedback import TrimPolicy
D=Path(__file__).resolve().parent
S=D.parent/'form15/Simple15/simulation'
deg=np.pi/180;L=np.r_[0:5,10:15]
def init(base='simple',file=None):
 global m,d,k0,r,lo,hi,orig,p0
 m=mj.MjModel.from_xml_path(str(file or S/(base+'.xml')));d=mj.MjData(m);k0=m.key_qpos[0].copy()
 orig=m.key_ctrl[0].copy()
 r=TrimPolicy(m,S/'full_control.json');p0=r.p.copy()
 lo,hi=deg*np.array(list(json.loads((S/'limits.json').read_text()).values())).T
def orient(t=-14,h=-10,a=4,n=0,pitch=-14,off=3):
 # t: torso pitch world, h: hip pitch local, a: ankle local, n: neck local, pitch: head pitch world
 q=k0.copy();q[3:7]=[np.cos(t*deg/2),0,np.sin(t*deg/2),0]
 q[9:12]=np.array([h,t+h+a,a])*deg;q[19:22]=-q[9:12]
 q[12:14]=np.array([n,pitch-t+n])*deg
 m.key_qpos[0]=q; mj.mj_resetDataKeyframe(m,d,0);mj.mj_forward(m,d)
 m.key_qpos[0,2]-=d.site('left_sole').xpos[2]
 mj.mj_resetDataKeyframe(m,d,0);mj.mj_forward(m,d)
 com=d.subtree_com[1];ext=np.zeros(m.nv)
 y=d.site_xpos[[m.site(s+'_sole').id for s in ('left','right')],1]+np.array([-1,1])*off*.001
 w=(com[1]-y[1])/(y[0]-y[1])
 for s,v,u in zip(('left','right'),[w,1-w],y):
  mj.mj_applyFT(m,d,-m.opt.gravity*m.body_mass.sum()*v,np.zeros(3),np.array([com[0],u,0.]),m.body(s+'_ankle_link').id,ext)
 hold=(d.qfrc_bias-d.qfrc_spring-ext)[6:]
 m.key_ctrl[0]=m.key_qpos[0,7:]+hold.round(5)/m.actuator_gainprm[:,0]
 r.ctrl_ref=m.key_ctrl[0].copy();r.preload=r.ctrl_ref-m.key_qpos[0,7:]
 r.pitch_trim=-t
 return hold
def quick(u):
 t,h,a,n,p,off=u[:6];hold=orient(*u[:6]);z0=d.subtree_com[1].copy()
 qshift=m.key_qpos[0,7:]-k0[7:];dl=np.maximum(lo+qshift,m.jnt_range[1:,0]);dh=np.minimum(hi+qshift,m.jnt_range[1:,1])
 mj.mj_resetDataKeyframe(m,d,0);mj.mj_forward(m,d)
 r.reset(d);r.p[:]=p0
 if len(u)>6:
  for k,v in u[6].items():r.p[int(k)]=v
 T=int(u[7]) if len(u)>7 else 180
 stats=np.empty((T*20,15));qs=np.empty_like(stats);vs=np.empty_like(stats);H=np.empty((T,2));yaw=0
 lag=u[8] if len(u)>8 else 0
 for i in range(T):
  target=r.act(d)
  for j in range(20):
   if j==lag:d.ctrl[:]=target
   mj.mj_step(m,d);stats[i*20+j]=d.actuator_force;qs[i*20+j]=d.qpos[7:];vs[i*20+j]=d.actuator_velocity
  H[i]=d.site_xpos[1:,2]
  yaw=max(yaw,abs(np.arctan2(d.xmat[1,3],d.xmat[1,0])))
  if abs(d.xmat[1,7])>.5 or yaw>.75 or d.subtree_com[1,2]<.70*z0[2]:break
 l=(i+1)*20;Q=qs[:l];err=np.max(np.maximum(dl-Q,Q-dh))/deg;z=stats[:l]
 rms=np.mean(z*z,0)**.5;dx,dy,dz=d.subtree_com[1]-z0
 return dict(t=t,h=h,a=a,n=n,p=p,off=off,k=t+h+a,sec=l*.001,dx=dx,dy=dy,yaw=yaw/deg,err=err,sat=100*np.mean(np.max(abs(z),1)>m.actuator_forcerange[0,1]-1e-6),rms=max(rms),worst=m.actuator(int(rms.argmax())).name,hip=max(rms[[2,12]]),knee=max(rms[[3,13]]),ankle=max(rms[[4,14]]),roll=max(rms[[1,11]]),neck=rms[5],sum2=rms@rms,stat=max(abs(hold)),hgt=min(np.percentile(H[:i+1],90,axis=0))*1000,vmax=np.max(abs(vs[:l])),ctrl=json.dumps(u[6] if len(u)>6 else {}))
def write(name,rows):
 with open(D/(name+'.csv'),'w')as f:
  w=csv.DictWriter(f,rows[0].keys());w.writeheader();w.writerows(rows)
def grid(files='screen',base='simple'):
 init(base);opt=[]
 for t,h,a,n,p in itertools.product([-14,-10,-6,-2,2],[-10,-14,-18,-22,-26,-30,-34,-38,-42,-46],[-16,-12,-8,-4,0,4,8,12],[-16,-10,-4,0],[-14,-8,0]):
  if t+h+a<-65 or t+h+a>-13 or not -30<=p-t+n<=10:continue
  u=t,h,a,n,p,3;hold=orient(*u)
  if max(abs(hold))>.49:continue
  score=max(abs(hold[[2,3,4,5,6]]))+.4*np.linalg.norm(hold[[2,3,4,5,6]])
  opt.append((score,u))
 groups={}
 for score,u in sorted(opt):
  k=u[:3];g=groups.setdefault(k,[])
  if len(g)<2 and (not g or abs(u[3]-g[0][3])>=5):g.append(u)
 trials=[(-14,-10,4,0,-14,3)]+sum(groups.values(),[])
 print(len(trials),flush=True)
 with mp.Pool(8,initializer=init,initargs=(base,)) as w:
  rows=list(w.imap(quick,trials))
 write(files,rows)
 for r0 in sorted([v for v in rows if v['dx']>.23 and v['sec']>=3.6],key=lambda v:v['rms'])[:6]:print(r0)
if __name__=='__main__':grid(*sys.argv[1:])
