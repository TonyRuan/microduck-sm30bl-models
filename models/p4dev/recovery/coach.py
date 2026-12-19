"""Offline free-body controller for the P4 detachable training shell. No hardware I/O."""
from pathlib import Path
import numpy as np, mujoco as mj, json
ROOT=Path(__file__).resolve().parent
RAD=np.pi/180.
def pitch(d):
 w,x,y,z=d.qpos[3:7]
 return np.arctan2(2*(w*y-x*z),1-2*(x*x+y*y))/RAD
def side(d):
 w,x,y,z=d.qpos[3:7]
 return np.arcsin(np.clip(2*(y*z+w*x),-1.,1.))/RAD
def leg(k):
 p=-27.9+.396*(k+36.9)
 return np.array([-12.7,p,k,12.7-p+k,-6.6,-.3])
def stance(m,c):
 '''Compute feedforward targets on the nominal two-foot pose or suspended feet.'''
 d=mj.MjData(m);mj.mj_resetDataKeyframe(m,d,0)
 t,p,k,a,n,h=np.array(c)*RAD
 d.qpos[3:7]=[np.cos(t*.5),0,np.sin(t*.5),0]
 d.qpos[9:14]=[p,k,a,n,h];d.qpos[19:22]=[-p,-k,-a]
 d.qpos[:3]=[0,0,.29];mj.mj_forward(m,d)
 d.qpos[2]-=d.site('left_sole').xpos[2];mj.mj_forward(m,d)
 cm=d.subtree_com[1];forces=np.zeros(m.nv);sides=('left','right')
 y=np.array([d.site(j+'_sole').xpos[1] for j in sides])+np.array([-1,1])*.0097
 v=(cm[1]-y[1])/(y[0]-y[1]);mass=m.body_mass.sum()
 for j,u,b in zip(sides,[v,1-v],y):
  mj.mj_applyFT(m,d,-m.opt.gravity*mass*u,np.zeros(3),np.array([cm[0],b,0.]),m.body(j+'_ankle_link').id,forces)
 a=d.qfrc_bias-d.qfrc_spring;gain=m.actuator_gainprm[:,0]
 return d.qpos[2],d.qpos[7:]+a[6:]/gain,d.qpos[7:]+(a-forces)[6:]/gain
def path(m,k,target=.168):
 lo,hi=-33,34
 for _ in range(15):
  j=(lo+hi)*.5
  if stance(m,leg(j))[0]>target:lo=j
  else:hi=j
 j=(lo+hi)*.5
 start=leg(j)
 theta=2*np.arctan2(m.key_qpos[0,5],m.key_qpos[0,3])/RAD
 end=np.r_[theta,m.key_qpos[0,9:14]/RAD]
 _,c1,c2=stance(m,start)
 curve=lambda n:[t*t*(3.-2.*t)for t in np.arange(1,n+1)/n]
 a=[stance(m,leg(k+(j-k)*t))[1]for t in curve(27)]
 a+=[c1+(c2-c1)*t for t in curve(25)]
 a+=[stance(m,start+(end-start)*t)[2]for t in curve(86)]
 return np.array(a)
class Controller:
 '''One 50 Hz call per frame after a tilt. Return absolute target angles in radians.'''
 def __init__(self,m,gains=None,active_height=.168):
  self.reference=m.key_ctrl[0].copy()
  self.gains=gains if gains is not None else json.loads((ROOT/'opts.json').read_text())
  self.crouch={};self.transfer={};self.launch={}
  for c,params in self.gains.items():
   k=params['feedback'][0]
   a=leg(k);a[1]+=params['hip_offset'];a[3]-=params['hip_offset']
   self.crouch[c]=stance(m,a)[1]
   self.launch[c]=[]
   for stop,speed,p,kn,ank,n,h in params['fold']:
    cmd=self.reference.copy()
    cmd[2:7]+=(np.asarray([p,kn,ank,n,h])-m.key_qpos[0,9:14]/RAD)*RAD
    cmd[12:15]-=cmd[2:5]-self.reference[2:5]
    cmd[9]=RAD
    self.launch[c].append((round(stop*50),speed,cmd))
   self.transfer[c]=path(m,k,active_height)
  self.lo,self.hi=m.actuator_ctrlrange.T.copy()
  self.phase='idle'
 def reset(self,d):
  self.i=0;self.stable=0;self.tick=0;self.origin=d.ctrl.copy();self.old=d.ctrl.copy()
  a=pitch(d)+12.7
  self.kind=('back' if a<0 else 'prone') if abs(a)>64 else ('fb' if a<0 else 'ff')
  self.phase='block' if abs(side(d))>43 else 'rock'
 def act(self,d):
  if self.phase=='idle':self.reset(d)
  goal=self.reference.copy();rate=80
  a=pitch(d)+12.7;v=d.qvel[4]
  if abs(side(d))>44.:self.phase='block'
  if self.phase=='rock':
   k,n0,tau,gain,b1,b2,b3,rate,t=self.gains[self.kind]['feedback']
   if self.i*.02>=n0:goal=self.crouch[self.kind].copy()
   if self.i*.02<t or abs(a)>4:
    s=np.clip((a+tau*v/RAD)*gain/28,-1,1)
    goal[5]=self.reference[5]+s*(b1*22*RAD if s>0 else b2*39*RAD)
    goal[6]=self.reference[6]-s*b3*(27*RAD if s>0 else 39*RAD)
   goal[9]=RAD
   for end,speed,command in self.launch[self.kind]:
    if self.i<end:
     rate=speed;goal=command;break
   quiet=(abs(a)<.75 and abs(side(d))<.75 and np.linalg.norm(d.qvel[3:5])<.07)
   self.stable=self.stable+1 if quiet else 0
   if self.stable>=18 and self.i*.02>=max(t+.35,n0+1.2):self.phase='rise';self.tick=-1
   elif self.i>260:self.phase='block'
  elif self.phase=='rise':
   if self.tick<len(self.transfer[self.kind]):goal=self.transfer[self.kind][self.tick].copy()
   else:self.phase='hold';self.tick=-1
  self.i+=1;self.tick+=1
  self.old=np.clip(self.old+np.clip(goal-self.old,-rate*RAD*.02,rate*RAD*.02),self.lo,self.hi)
  return self.old.copy()
