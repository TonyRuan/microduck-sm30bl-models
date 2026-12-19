"""P6I IMU and encoder policy. No time reset or simulator state edits."""
import numpy as np
from base import H,U,routes,fwd
from brace import Brace
from brake import Brake
SLOW=np.load(H/'data/slow.npy',allow_pickle=False)
with np.load(H/'data/landing.npz',allow_pickle=False)as f:LAND={k:f[k]for k in f}
with np.load(H/'data/roll.npz',allow_pickle=False)as f:ADJ={k:f[k]for k in f}
RAD=np.pi/180.
CORRECTION=np.load(H/'data/press.npy',allow_pickle=False)
class Controller:
 allow_retry=True
 def __init__(self,m,d,seat=True):
  if not seat:raise ValueError('P6B contacts required')
  self.base=m.key_ctrl[0].copy();self.lo,self.hi=m.actuator_ctrlrange.T.copy()
  g=fwd(d.qpos[3:7]);self.route=k=min(routes,key=lambda a:np.linalg.norm(g-routes[a]['initial']))
  self.abort=np.linalg.norm(g-routes[k]['initial'])>.22
  self.retries=0;self.t=self.start=0;self.log=[];self.phase='land';self.seq=LAND.get(k,U[k])[:100]
  self.info=dict(turn_start=100,rise_start=100);self.attempt=0;self.quiet=0
 def note(self,k,g,**extras):
  self.log.append(dict(t=self.t,choice=k,up=g.tolist(),**extras))
 def enter(self,k,g):
  self.start=self.t;self.phase=k;self.note(k,g)
  if k=='roll':
   self.info['turn_start']=self.t;self.seq=U['swing'].copy();self.trim=False;self.slow=False
   # Keep the ankle cable exit away from the tray during the tuck.
   t=np.arange(len(self.seq))
   self.seq[:,2]+=7.*RAD*np.interp(t,[14,24,30,38],[0,1,1,0])
   self.seq[:,1]+= (6. if g[2]>-.22 else 4.)*RAD*np.interp(t,[19,27,33,41],[0,1,1,0])

  if k=='rise':
   self.info['rise_start']=self.t;self.seq=U['rise'].copy();self.press=Brace();self.brake=Brake()
  if k in ('left','right'):self.seq=U[k][100:]
  if k=='rest':self.quiet=0
  if k=='reject':self.abort=True
 def aim(self,g):
  if g[0]<-.80 and abs(g[1])<.26:self.enter('rise',g)
  elif g[0]>.45 or abs(g[1])>.54:self.enter('right' if g[1]>.38 else 'left',g)
  else:self.enter('reject',g)
 def offset(self,j,start,amplitude):
  delta=np.interp(np.arange(len(self.seq)),[start-1,start+2,start+4,start+9],[0,1,1,0])*RAD*amplitude
  self.seq[:,j]+=delta;self.seq[:,10+j]-=delta
 def unload_press(self,d,g):
  self.enter('unload_press',g)
  t=np.arange(1,23)[:,None]/22.;s=t*t*(3-2*t)
  self.seq=d.qpos[None,7:].copy()*(1-s)+self.base[None,:]*s
  self.seq[:,5:7]+=np.sin(t*np.pi)*(6.*RAD)*np.array([1.,-.7])
 def missed(self,g):
  if not self.allow_retry or self.retries:self.enter('reject',g)
  else:self.enter('rest',g)
 def act(self,d):
  g=fwd(d.qpos[3:7]);i=self.t-self.start
  if not self.abort:
   if self.phase=='land' and i>=100:self.aim(g)
   elif self.phase in ('left','right') and i>=len(self.seq):
    if g[0]<-.8 and abs(g[1])<.26:self.enter('rise',g)
    elif g[0]>.86 and abs(g[1])<.20:self.enter('roll',g)
    else:self.missed(g)
   elif self.phase=='roll' and i>=len(self.seq):
    if g[0]<-.8 and abs(g[1])<.26:self.enter('rise',g)
    else:self.missed(g)
   elif self.phase=='rise' and i==16 and d.qpos[9]<-2*RAD and g[0]<-.82:
    self.unload_press(d,g)
   elif self.phase=='rise' and i==20 and d.qpos[10]<-.85*RAD:
    self.unload_press(d,g)
   elif self.phase=='unload_press' and i>=len(self.seq):
    self.missed(g)
   elif self.phase=='rise' and i>=len(self.seq):
    if g[2]>.84 and abs(g[1])<.29:self.enter('hold',g)
    else:self.missed(g)
   elif self.phase=='hold' and g[2]<.56:self.missed(g)
   elif self.phase=='rest':
    self.quiet=self.quiet+1 if np.linalg.norm(d.qvel[3:6])<.35 else 0
    if self.quiet>=12:
     if g[2]>.84 and abs(g[1])<.29:self.enter('hold',g)
     else:
      self.retries+=1;self.note('retry',g);self.aim(g)
    elif i>90:self.enter('reject',g)
  i=self.t-self.start;k=self.phase
  if self.abort or k in ('hold','rest'):u=self.base.copy()
  elif k=='rise':
   if i==16 and d.qpos[13]>17.25*RAD:
    self.offset(4,16,6.);self.note('feet',g)
   if i==20 and d.qpos[10]<-.20*RAD:
    self.offset(2,23,3.);self.note('hip',g)
   if i==20 and d.qpos[9]>12.65*RAD and d.qpos[10]>1.*RAD and d.qpos[13]<-10*RAD:
    self.offset(4,22,-4.);self.note('ankle',g)
   u=self.brake.step(d,i,self.press.step(d,i,self.seq[i]))
   if i==90 and self.brake.choice>=0:self.note('balance',g,variant=self.brake.choice)
  else:
   if k=='roll' and i==36 and g[0]>.267:
    self.slow=True;self.trim=True
    self.seq+=ADJ['normal']+SLOW
    self.note('slow',g)
   if k=='roll' and i==38 and not self.slow:
    score=float(g[0]-.043*d.qvel[5])
    if score>.108:
     self.trim=True
     self.seq+=ADJ['alt' if self.retries else 'normal']
    self.note('tuck' if self.trim else 'coast',g,score=score)
   if k=='roll' and i==46 and g[2]>-.07:
    self.seq[:,8]+=np.interp(np.arange(len(self.seq)),[45,48,52,55],[0,-3.5,-3.5,0])*RAD
    self.note('unload',g)
   u=self.seq[i].copy()
  if k=='rise' and 40<=i<92 and not self.abort:u=u+CORRECTION[i-40]
  if self.abort:
   u=self.base.copy()
   measured=d.qpos[12:17]
   u[5:10]=measured+np.clip(u[5:10]-measured,-1.5*RAD,1.5*RAD)
  self.t+=1
  return np.clip(u,self.lo,self.hi),('retry_' if self.retries else '')+('reject' if self.abort else k)
