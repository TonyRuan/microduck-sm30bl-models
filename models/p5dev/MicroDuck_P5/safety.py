from core import *
def approach(a,b,rate):
 return a+np.clip(b-a,-rate*RAD*.02,rate*RAD*.02)
class Reflex:
 def __init__(self,m,w):
  self.m=m;self.up=fwd(m.key_qpos[0,3:7]);self.W=np.array(w).reshape(3,5)
 def reset(self,d):
  self.u=d.ctrl.copy();self.f=0.
 def act(self,d,noise=(0,0)):
  p=self.up[0]-fwd(d.qpos[3:7])[0]+noise[0];self.f=.52*self.f+.48*(d.qvel[4]+noise[1])
  k=self.W
  v=np.clip(k[0]*p+k[1]*.1*self.f+k[2]*abs(p+.1*self.f),[-.23,-.25,-.20,-.19,-.22],[.32,.32,.22,.19,.22])
  target=self.m.key_ctrl[0].copy()
  target[2:7]+=v;target[12:15]-=v[:3]
  self.u=approach(self.u,target,145)
  return self.u.copy()
def brace_pose(x,direction):
 x=np.clip(np.asarray(x),-1,1);u=np.zeros(15)
 u[2:7]=x[:5]*[23,26,23,20,29];u[12:15]=-u[2:5]
 u[9]=2+x[5]*2
 u[1]=u[11]=x[6]*8;u[8]=x[7]*5;u[7]=x[8]*4
 u[2:5]+=x[9:12]*[10,8,9];u[12:15]+=x[9:12]*[10,8,9]
 return u*RAD
class Brace:
 def __init__(self,m,params,kind):
  self.ref=m.key_ctrl[0].copy();self.goal=self.ref+brace_pose(params,kind)
  self.goal=np.clip(self.goal,*m.actuator_ctrlrange.T);self.kind=kind
 def reset(self,d):
  self.u=d.ctrl.copy();self.i=0
 def act(self,d):
  self.i+=1;self.u=approach(self.u,self.goal if self.i<=25 else self.ref,160 if self.i<=25 else 86)
  return self.u.copy()
