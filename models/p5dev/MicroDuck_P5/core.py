"""Bare P4. The two-stage trajectories use a single floating root throughout."""
from pathlib import Path
import numpy as np, mujoco as mj,sys,json
D=Path(__file__).resolve().parent
sys.path.insert(0,str(D/'simulation'))
from drive import Walk,load,neutral,read,save,fwd,RAD,LIMIT,SPEED
EYES=[7,8,9,10,11]
POSES={'ff':(28,0),'fb':(-41,0),'prone':(90,0),'back':(-90,0),'fl':(-12,-47),'fr':(-12,47),'left':(0,-90),'right':(0,90)}
def setup(m,case,extra=0,roll=0,drop=.002):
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
def limit(m,d,cap=LIMIT):
 speed=d.qvel[6:]/SPEED
 m.actuator_forcerange[:,0]=-np.minimum(cap,LIMIT*np.clip((1+speed)*3,.0001,1.))
 m.actuator_forcerange[:,1]= np.minimum(cap,LIMIT*np.clip((1-speed)*3,.0001,1.))
def next20(m,d,u,delay=0,cap=LIMIT):
 for j in range(20):
  if j==delay:d.ctrl[:]=u
  limit(m,d,cap);mj.mj_step(m,d)
def metrics(m,d):
 base=fwd(d.qpos[3:7]);up=fwd(m.key_qpos[0,3:7])
 return np.linalg.norm(base-up),d.qpos[2],np.linalg.norm(d.qvel[:3]),np.linalg.norm(d.qvel[3:6])
def contactmap(m):
 x=np.zeros(m.ngeom,np.int32)
 for j in range(m.ngeom):
  i=m.geom_bodyid[j];x[j]=1 if i==6 else 2 if i==16 else 3 if i in EYES else 4 if i==1 else 5
 return x
def fallen(m,d):
 u=fwd(d.qpos[3:7])
 if abs(u[1])>.44:return 'left' if u[1]<0 else 'right'
 return 'front' if u[0]<0 else 'back'
