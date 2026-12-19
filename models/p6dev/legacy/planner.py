"""Simulator-only planner. The feet and head are not kinematically prescribed."""
from core import *
from transfer import reference,propose,fast,copy
import time
def assess(m,d,U,lag,cap):
 h=copy.copy(d);t=len(U)+28;arr=np.empty((t,20,8));hold=m.key_ctrl[0].copy()
 for i in range(t):fast(m,h,U[i] if i<len(U)else hold,arr[i],lag,cap)
 err,z,v,w=metrics(m,h);stable=bool(err<.08 and abs(z-.203)<.011 and v<.065 and w<.45)
 a=arr.reshape(-1,8);pen=a[:,1].max()/RAD;f=np.convolve(a[:,5],np.ones(5)*.2,'valid').max()
 score=5000*int(not stable)+250*err+8*w+150*v+12*pen+.016*a[:,2].sum()+.035*a[:,3].sum()+.12*f+.004*a[:,4].sum()+max(0,a[:,6].max()-7.65)*4
 return dict(stable=stable,score=score,over=pen,head=f)
class Adapt:
 def __init__(self,m,case,lag,cap,strategy,tries=2):
  self.m=m;self.case=case;self.strategy=strategy;self.lag=lag;self.cap=cap;self.tries=tries
 def reset(self,d):
  st=time.perf_counter();self.i=0;self.done=False;self.stage='prediction';self.failed=False
  test=self.m if self.strategy=='matched' else load()
  lag=self.lag if self.strategy=='matched'else 0;cap=self.cap if self.strategy=='matched'else LIMIT
  # In nominal-model planning only the current kinematic state is shared.
  if self.strategy!='matched':
   h=mj.MjData(test);h.qpos[:]=d.qpos;h.qvel[:]=d.qvel;h.ctrl[:]=d.ctrl;mj.mj_forward(test,h)
   d=h
  paths=[];self.log=[]
  def evaluate(key,U):
   if U is None:return False
   res=assess(test,d,U,lag,cap);res['key']=key;self.log.append(res);paths.append(U)
   return res['stable']
  cases=['back'] if self.case=='back' else [self.case,('ff' if self.case=='prone'else 'prone')]
  base=reference(cases[0])[0]
  good=evaluate('fixed',base)
  if not good:
   for j in range(self.tries):
    case=cases[j%len(cases)]
    choice=propose(test,d,case,seed=301+791*j,beam=4 if j<2 else 6,tries=9 if j<2 else 13,L=6 if j<2 else 5,lag=lag,cap=cap)
    if evaluate('predict_'+case+str(j),choice):break
  rank=int(np.argmin([r['score']for r in self.log]));self.plan=paths[rank];self.best=self.log[rank]
  self.failed=not self.best['stable']
  self.seconds=time.perf_counter()-st
 def act(self,d):
  if self.i>=len(self.plan)or self.failed:
   self.done=True;return self.m.key_ctrl[0].copy()
  u=self.plan[self.i];self.i+=1;return u.copy()
