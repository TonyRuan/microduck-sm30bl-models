"""Bare SM30BL MicroDuck side recovery. Absolute position targets at 50 Hz.
The controller only reads MjData. On done, pass the live state to the back
controller without resetting physics. failed indicates an unsupported start
or a timeout, never a request to force the robot onto its back.
"""
from pathlib import Path
import json
import numpy as np
ROOT=Path(__file__).resolve().parent
def up(q):
 w,x,y,z=q
 return np.array([2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)])
def ramp(a,b,steps):
 return a+(b-a)*(np.arange(1,steps+1)/steps)[:,None]
class SideBrace:
 """Optional 2 s preparation after a measured side tilt near 47 degrees."""
 def __init__(self,m):
  self.options=json.loads((ROOT/'side_params.json').read_text())
  self.ref=m.key_ctrl[0].copy();self.ref[9]=np.deg2rad(.5)
 def reset(self,d):
  x,y,z=up(d.qpos[3:7]);self.tick=0
  self.kind='left'if y<0 else 'right'
  self.active=z>.48 and abs(y)>.55 and .04<x<.43 and np.linalg.norm(d.qvel[3:6])<1.
  self.start=d.ctrl.copy()
  p=self.options[self.kind];target=np.array(p['brace_rad'])
  a,b,c=p['brace_ticks']
  self.path=np.vstack((ramp(d.ctrl.copy(),target,a),np.tile(target,(b,1)),ramp(target,self.ref,c)))
 def act(self,d):
  if not self.active:return self.start.copy()
  self.tick+=1
  if self.tick<=len(self.path):return self.path[self.tick-1].copy()
  return self.ref.copy()
class Controller:
 def __init__(self,m):
  self.options=json.loads((ROOT/'side_params.json').read_text())
  self.ref=m.key_ctrl[0].copy()
  self.soft=self.ref.copy();self.soft[9]=np.deg2rad(.5)
  self.done=False;self.phase='idle';self.failed=False
 def _select(self,d):
  x,y,z=up(d.qpos[3:7])
  self.kind='left'if y<0 else 'right'
  self.origin=d.ctrl.copy()
  p=self.options[self.kind]
  target=np.array(p['goal_rad']);target[9]=self.soft[9]
  a,b,c=p['ticks']
  self.transfer=np.vstack((ramp(self.origin,target,a),np.tile(target,(b,1)),ramp(target,self.soft,c)))
  self.tick=0;self.quiet=0
  self.phase='lever'
  if x>.96 and abs(y)<.025 and abs(z+.179)<.056:
   self.phase='settle';self.tick=len(self.transfer)
 def _ready(self,d):
  x,y,z=up(d.qpos[3:7])
  return np.linalg.norm(d.qvel)<.095 and ((.58<x<.86 and .46<abs(y)<.76 and -.41<z<-.15) or (x>.96 and abs(y)<.025 and abs(z+.179)<.056))
 def reset(self,d):
  self.tick=0;self.quiet=0;self.wait=0;self.failed=False;self.done=False;self.retries=0
  self.phase='observe';self.origin=d.ctrl.copy();self.origin[9]=self.soft[9]
  x,y,z=up(d.qpos[3:7]);self.kind='left'if y<0 else 'right'
  if self._ready(d):self._select(d)
 def act(self,d):
  if self.phase=='idle':self.reset(d)
  if self.phase=='outside':return self.origin.copy()
  if self.done or self.failed:return self.ref.copy()
  if self.phase=='observe':
   self.wait+=1;self.quiet=self.quiet+1 if self._ready(d)else 0
   if self.quiet>=7:self._select(d)
   else:
    if self.wait>=180:self.phase='outside';self.failed=True
    return self.origin.copy()
  if self.tick<len(self.transfer):
   self.tick+=1
   return self.transfer[self.tick-1].copy()
  self.tick+=1;t=self.tick-len(self.transfer)
  self.phase='settle'
  x,y,z=up(d.qpos[3:7])
  ready=x>.96 and abs(y)<.025 and abs(z+.179)<.056 and np.linalg.norm(d.qvel)<.055
  self.quiet=(self.quiet+1)if ready else 0
  if self.quiet>=15 and t>=65:self.phase='supine';self.done=True
  elif t>=65 and self._ready(d) and abs(y)>.46 and self.retries==0:
   self.retries+=1;self._select(d)
  elif t>=115:self.phase='blocked';self.failed=True
  if self.done or self.failed or t>=44:return self.ref.copy()
  return self.soft+(self.ref-self.soft)*max(0,(t-30)/14)
