"""P4 bare-body side-to-supine transfer. No state writes or external forces.
Call reset once the robot has come to rest. Call act at 50 Hz. On done, the
caller may hand off the live simulation state directly to the back controller.
"""
from pathlib import Path
import json
import numpy as np
ROOT=Path(__file__).resolve().parent
def up(q):
 w,x,y,z=q
 return np.array([2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)])
class Controller:
 def __init__(self,m):
  self.model=m
  self.options=json.loads((ROOT/'side_params.json').read_text())
  self.ref=m.key_ctrl[0].copy()
  self.done=False;self.phase='idle';self.failed=False
 def reset(self,d):
  x,y,z=up(d.qpos[3:7])
  self.origin=d.ctrl.copy();self.kind='left'if y<0 else 'right'
  p=self.options[self.kind];self.goal=np.array(p['goal_rad'])
  self.rise,self.pause,self.ret=p['ticks']
  self.tick=0;self.quiet=0;self.failed=False;self.done=False
  self.phase='lever'
  if x<.48 or abs(y)<.27 or z>-.10:
   self.phase='outside';self.failed=True
 def act(self,d):
  if self.phase=='idle':self.reset(d)
  if self.phase=='outside':return self.origin.copy()
  if self.done or self.failed:return self.ref.copy()
  self.tick+=1
  t=self.tick
  if t<=self.rise:return self.origin+(self.goal-self.origin)*(t/self.rise)
  t-=self.rise
  if t<=self.pause:self.phase='pause';return self.goal.copy()
  t-=self.pause
  if t<=self.ret:
   self.phase='return'
   return self.goal+(self.ref-self.goal)*(t/self.ret)
  t-=self.ret;self.phase='settle'
  x,y,z=up(d.qpos[3:7])
  ready=x>.96 and abs(y)<.025 and abs(z+.179)<.042 and np.linalg.norm(d.qvel)<.055
  self.quiet=(self.quiet+1)if ready else 0
  if self.quiet>=15 and t>=65:self.phase='supine';self.done=True
  elif t>=115:self.phase='blocked';self.failed=True
  return self.ref.copy()
