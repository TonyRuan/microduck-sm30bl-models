"""Train an early balance reflex using only projected gravity and pitch rate."""
from pathlib import Path
import numpy as np
import json
DEG=np.pi/180
D=Path(__file__).resolve().parent
def gravity(q):
 w,x,y,z=q
 return np.array([2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)])
class Reflex:
 def __init__(self,m,W=None):
  self.c=m.key_ctrl[0].copy()
  self.up=gravity(m.key_qpos[0,3:7])
  self.W=np.array(json.loads((D/'reflex.json').read_text())['W']) if W is None else W
  self.u=self.c.copy()
  self.vel=0.
 def reset(self,d):
  self.u=d.ctrl.copy();self.vel=0.
 def act(self,d,err=(0.,0.)):
  p=self.up[0]-gravity(d.qpos[3:7])[0]+err[0]
  self.vel=.5*self.vel+.5*(d.qvel[4]+err[1])
  k=self.W.reshape(3,5)
  e=(k[0]*p+k[1]*self.vel*.1+k[2]*abs(p+.10*self.vel))
  target=self.c.copy();v=np.clip(e,[-.16,-.22,-.18,-.12,-.18],[.32,.32,.18,.19,.15])
  target[2:7]+=v;target[12:15]-=v[:3]
  self.u+=np.clip(target-self.u,-2.4*DEG,2.4*DEG)
  return self.u.copy()
