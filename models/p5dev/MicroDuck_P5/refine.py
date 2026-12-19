"""Simulator-only repeated prediction, using a five-tick estimate and observed states."""
from calibrate import *
class Refine(Calibrated):
 def act(self,d):
  if self.failed:return self.m.key_ctrl[0].copy()
  if self.i==5:
   self.q.append(d.qpos.copy());self.v.append(d.qvel.copy())
   x,score=estimate(self.q,self.v,self.prev,self.U)
   lag,ratio,mu,g=x;self.lag=int(lag);self.cap=ratio*LIMIT
   self.m=load('balance',float(g));self.m.geom_friction[self.m.geom_contype>0,0]=mu
   self.log=dict(estimate=x,loss=score,mode='corrected',updates=[])
   self.U=self.U.copy()
  if self.i in (5,30,44,55,67,76,85)and self.i<len(self.U)-22:
   m=self.m;i=self.i;h=mj.MjData(m)
   h.qpos[:]=d.qpos;h.qvel[:]=d.qvel;h.ctrl[:]=self.U[i-1];mj.mj_forward(m,h)
   pred=assess(m,h,self.U[i:],self.lag,self.cap)
   key='keep'
   if not pred['stable']:
    for j in range(1 if i<44 else 2):
     cand=propose(m,h,self.kind,seed=161+11*i+j,lag=self.lag,cap=self.cap,offset=i,L=6-j,beam=3 if i<44 else 4)
     if cand is None:continue
     r=assess(m,h,cand,self.lag,self.cap)
     if r['score']<pred['score'] or (j==0 and not pred['stable']):
      self.U[i:]=cand;pred=r;key='refine'
     if pred['stable']:break
   self.log['updates'].append(dict(i=i,mode=key,forecast=pred))
   if i>=67 and not pred['stable']:self.failed=True
  if self.i<5:return super().act(d)
  if self.failed or self.i>=len(self.U):self.done=True;return self.m.key_ctrl[0].copy()
  self.i+=1;return self.U[self.i-1].copy()
