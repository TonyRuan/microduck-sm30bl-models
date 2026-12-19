"""Upper-bound study. Try interchangeable phases in matched, privileged forward simulation."""
from fast import *
from controller import Controller,commands,routes
import copy
class Preview(Controller):
 def __init__(self,m,d,lag,cap):
  super().__init__(m,d)
  self.m=m;self.lag=lag;self.cap=cap;self.log=[];self.info=dict(self.info)
  self.rng=np.random.default_rng(6072)
 def test(self,d,U,goal):
  a=copy.copy(d);T=np.empty((len(U),20,8))
  for j,u in enumerate(U):fast(self.m,a,u,T[j],self.lag,self.cap)
  z=fwd(a.qpos[3:7])
  if goal=='rise':
   e,h,v,w=metrics(self.m,a);cost=e+abs(h-.20333)*7+.22*v+.06*w
   passed=e<.08 and abs(h-.20333)<.011 and v<.06 and w<.42
  else:
   target=[-.936,0,.354]if goal=='turn'else[.985,0,-.174]
   cost=np.linalg.norm(z-target)+.03*min(10,np.linalg.norm(a.qvel));passed=cost<.125
  reach=T[:,:,1].max()/RAD
  return bool(passed),float(cost+.07*reach+.008*max(0.,T[:,:,6].max()-7.7)),float(reach)
 def choose(self,d,phase,end):
  i=self.i;original=self.u[i:end]
  def samples():
   yield original
   if phase=='rise':
    for k in ['ff','prone','right','left','fr','back','fl','fb']:
     x=commands[k][routes[k]['rise_start']:]
     if not np.array_equal(x,original):yield x
    for j in range(8):
     x=original.copy();u=np.array([.6,1.,.53,1.,1.])*self.rng.normal(size=5)*RAD
     x[45:90,2:7]+=u;x[45:90,12:15]-=u[:3];yield x
   else:
    if phase=='turn':
     for k in ['back','left','fl','right','fr','fb']:
      x=commands[k][routes[k]['turn_start']:routes[k]['rise_start']]
      if not np.array_equal(x,original):yield x
    for j in (1,3,7,12,21,34):
     yield np.vstack([np.tile(self.base,(j,1)),original])
    for j in range(10):
     x=original.copy();x[:32]+=np.interp(np.arange(32),[0,10,21,32],[0,1,.6,0])[:,None]*self.rng.normal(size=(1,15))*RAD*[.13,.38,.8,1.5][j%4]
     yield np.clip(x,*self.m.actuator_ctrlrange.T)
  best=1e4;pick=None;idx=-1
  for n,x in enumerate(samples()):
   ok,val,over=self.test(d,x,phase)
   if ok and val<best and over<(.55 if phase=='rise'else .18):
    best=val;pick=x;idx=n
    if over<(.27 if phase=='rise' else .001):break
  self.log.append(dict(stage=phase,selected=idx,attempts=n+1))
  if pick is None:self.abort=True;return
  self.u=np.vstack((self.u[:i],pick,self.u[end:]))
  for k in ['turn_start','rise_start','end']:
   if self.info[k]>=end:self.info[k]+=len(pick)-len(original)
 def act(self,d):
  if not self.abort:
   if self.i==100 and self.i<self.info['turn_start']:self.choose(d,'side',self.info['turn_start'])
   elif self.i==self.info['turn_start'] and self.i<self.info['rise_start']:self.choose(d,'turn',self.info['rise_start'])
   elif self.i==self.info['rise_start']:self.choose(d,'rise',self.info['end'])
  return super().act(d)
