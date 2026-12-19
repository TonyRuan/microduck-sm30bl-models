import numpy as np, mujoco as mj, json,time,sys
from pathlib import Path
D=Path(__file__).resolve().parent;S=D.parent.parent/'simulation';src=S/'balance.xml'
DEG=np.pi/180
def save(f,a):Path(f).write_text(json.dumps(a,allow_nan=False,ensure_ascii=False,indent=1,default=lambda x:x.tolist())+'\n')
def read(f):return json.loads(Path(f).read_text())
def load(src=src,dt=.001):
 m=mj.MjModel.from_xml_path(str(src));m.opt.timestep=dt
 return m
def rot(a):
 w,x,y,z=np.asarray(a).T
 return np.array([2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]).T
def contacts(m,d):
 return sorted(set('/'.join(m.geom(i).name for i in c.geom if m.geom(i).name!='ground')for c in d.contact))
def setup(m,case,extra=0,roll=0,drop=.002):
 d=mj.MjData(m);mj.mj_resetDataKeyframe(m,d,0)
 if case!='stand':
  pitch,side={'prone':(90,0),'back':(-90,0),'left':(0,-90),'right':(0,90),'ff':(28,0),'fb':(-41,0),'fl':(-12,-47),'fr':(-12,47)}[case]
  p=(pitch+extra)*DEG/2;r=(side+roll)*DEG/2
  d.qpos[3:7]=[np.cos(p)*np.cos(r),np.cos(p)*np.sin(r),np.sin(p)*np.cos(r),-np.sin(p)*np.sin(r)]
  d.qpos[:3]=0
  mj.mj_forward(m,d)
  h=min([c.dist for c in d.contact if m.geom('ground').id in c.geom])
  d.qpos[2]=drop-h
 mj.mj_forward(m,d)
 return d
def describe(m,d):
 u=rot(d.qpos[3:7]);ax=np.arctan2(-u[0],u[2])/DEG
 return f'{d.time:.2f} z{d.qpos[2]:.3f} pitch{ax:.1f} up{u.round(2)} com{d.subtree_com[1,2]:.3f} vel{np.linalg.norm(d.qvel[:6]):.2f}',[a for a in contacts(m,d)if '_sole_'not in a][:4]
def run(m,d,ctrl,n):
 d.ctrl[:]=ctrl;mj.mj_step(m,d,nstep=round(n/m.opt.timestep))
if __name__=='__main__':
 m=load()
 for c in ['stand','prone','ff','back','fb','left','right','fl','fr']:
  d=setup(m,c);q0=d.qpos[2]
  for i in range(3):run(m,d,d.ctrl,.5)
  print(c,round(q0,3),*describe(m,d),np.round(d.qpos[7:14]/DEG,1),flush=True)
 print('speed')
 for case in ['prone','stand']:
  for dt in [.001,.002,.004]:
   m.opt.timestep=dt;d=setup(m,case);s=time.time();run(m,d,d.ctrl,8);print(dt,(time.time()-s)/8,describe(m,d))
