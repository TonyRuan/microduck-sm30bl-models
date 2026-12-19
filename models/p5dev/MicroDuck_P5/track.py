"""Local trajectory feedback on the actual free-body simulation."""
from core import *
def observe(d):
 w,x,y,z=d.qpos[3:7];up=fwd(d.qpos[3:7]);a=d.qvel[:3]
 v=a-2*w*np.cross(d.qpos[4:7],a)+2*np.cross(d.qpos[4:7],np.cross(d.qpos[4:7],a))
 return np.r_[d.qpos[2],up,d.qpos[7:],v,d.qvel[3:]]
class Track:
 def __init__(self,m,model,authority=.8,clip=.09):
  self.m=m;self.ref=model['state'];self.k=model['gain'];self.control=model['command'];self.authority=authority;self.clip=clip
 def reset(self,d):
  self.i=0;self.prev=np.zeros(15);self.done=False
 def act(self,d):
  i=self.i;self.i+=1
  if i>=len(self.control):
   self.done=True;return self.m.key_ctrl[0].copy()
  err=observe(d)-self.ref[i]
  corr=-self.authority*(self.k[i]@err)
  corr=np.clip(corr,-self.clip,self.clip)
  corr=np.clip(corr,self.prev-.068,self.prev+.068);self.prev=corr
  goal=np.clip(self.control[i]+corr,*self.m.actuator_ctrlrange.T)
  return goal
