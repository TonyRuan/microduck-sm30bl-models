"""P4 bare-body side-to-supine transfer. No state writes or external forces.
Call reset once, then act at 50 Hz. When done is true, the caller may hand off
the live MjData directly to the back controller. Reject an unrecognized pose.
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
  self.options=json.loads((ROOT/'side_params.json').read_text())
  self.ref=m.key_ctrl[0].copy()
  self.ref[9]=np.deg2rad(.5)
  self.done=False;self.phase='idle';self.failed=False
 def _select(self,d):
  x,y,z=up(d.qpos[3:7])
  self.kind='left'if y<0 else 'right'
  self.origin=d.ctrl.copy()
  p=self.options[self.kind];self.goal=np.array(p['goal_rad']);self.goal[9]=self.ref[9]
  self.rise,self.pause,self.ret=p['ticks']
  self.phase='lever'
  if x>.96 and abs(y)<.025 and abs(z+.179)<.042:
   self.phase='settle';self.tick=self.rise+self.pause+self.ret
 def _ready(self,d):
  x,y,z=up(d.qpos[3:7])
  return np.linalg.norm(d.qvel)<.095 and ((.58<x<.86 and .46<abs(y)<.76 and -.41<z<-.15) or (x>.96 and abs(y)<.025 and abs(z+.179)<.042))
 def reset(self,d):
  self.tick=0;self.quiet=0;self.wait=0;self.failed=False;self.done=False
  self.phase='observe';self.origin=d.ctrl.copy();self.origin[9]=self.ref[9]
  self.kind='left'if up(d.qpos[3:7])[1]<0 else 'right'
  if self._ready(d):self._select(d)
 def act(self,d):
  if self.phase=='idle':self.reset(d)
  if self.phase=='outside':return self.origin.copy()
  if self.done or self.failed:return self.ref.copy()
  if self.phase=='observe':
   self.wait+=1;self.quiet=self.quiet+1 if self._ready(d)else 0
   if self.quiet>=7:
    self._select(d);self.quiet=0
   else:
    if self.wait>=180:self.phase='outside';self.failed=True
    return self.origin.copy()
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
