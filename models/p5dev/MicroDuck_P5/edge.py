"""Left edge-on recovery extension for simulation. Never silently applied to original trials."""
from core import *
from side_policy import Controller as Base,ramp
def wave(m,base,x):
 q=np.clip(base+np.array(x['delta_deg'])*RAD,*m.actuator_ctrlrange.T)
 q[9]=RAD*.5
 a,b,c=x['timing'];return np.vstack([ramp(base,q,a),np.tile(q,(b,1)),ramp(q,base,c)])
class Controller(Base):
 def __init__(self,m):
  super().__init__(m);self.model=m
 def reset(self,d):
  super().reset(d)
  self.seq=[]
  x,y,z=fwd(d.qpos[3:7])
  if .01<x<.40 and y<-.89 and -.35<z<-.08 and np.linalg.norm(d.qvel[3:6])<.20:
   w=wave(self.model,d.ctrl,read(D/'policies/edge.json'))
   self.seq=list(w)+[d.ctrl.copy()]*45
 def act(self,d):
  if self.seq:return self.seq.pop(0)
  return super().act(d)
