"""Receding-horizon tracking from measured state only. Does not know test perturbations."""
from transfer import *
class Online:
 def __init__(self,kind,L=5):
  self.kind=kind;self.m=load();self.d=mj.MjData(self.m);self.h=mj.MjData(self.m)
  self.L=L;self.buf=np.empty((L,20,8));self.params=reference(kind);self.decisions=[]
 def reset(self,d):
  self.i=0;self.rng=np.random.default_rng(314);self.phase='active';self.done=False;self.failed=False;self.u=d.ctrl.copy();self.path=[]
 def act(self,d):
  U,X,R=self.params;L=self.L;i=self.i
  if self.failed or i>=len(U):
   self.done=True;return self.m.key_ctrl[0].copy()
  if not self.path:
   if i>=len(U)-22:
    self.path=list(U[i:])
   else:
    self.plan(d)
    if self.failed:return self.m.key_ctrl[0].copy()
  self.i+=1;self.u=self.path.pop(0);return self.u.copy()
 def plan(self,d):
  # Rebuild a nominal prediction state at every update. No external wrench, ground reaction, simulator contacts or future states are inputs.
  m,h,sim=self.m,self.h,self.d
  mj.mj_resetData(m,sim);sim.qpos[:]=d.qpos;sim.qvel[:]=d.qvel;sim.ctrl[:]=self.u;mj.mj_forward(m,sim)
  i=self.i;L=self.L;U,X,R=self.params
  err=observe(sim)-X[i];angle=np.linalg.norm(err[1:4])
  if angle>.86:
   self.failed=True;return
  old=[(0,sim,None)]
  if i>=len(U)-22:self.path=list(U[i:]);return
  for step in range(2):
   j=i+L*step;ans=[]
   for prior,state,first in old:
    count=12 if step==0 else 4
    delta=self.rng.normal(size=(count,15));delta[:,12:15]=-.9*delta[:,2:5]+.22*delta[:,12:15]
    delta[:,11]=delta[:,1]+.20*delta[:,11]
    delta*=np.array([.2,.45,1,1,1,1,1,.15,.13,0,.2,.45,1,1,1])
    delta*=self.rng.choice([1.0,2.6,4.2,6.5],size=(count,1))*RAD
    delta[0]=0
    if j>0:delta[1]=.6*(state.ctrl-U[j-1])
    feedback=np.clip(-err[4:19]*.58-err[25:]*.025,-.1,.1)
    if step==0:delta[2]=feedback;delta[3]=-.6*feedback
    us=np.clip(U[j:j+L]+delta[:,None,:],*m.actuator_ctrlrange.T)
    for g in range(count):
     mj.mj_copyData(h,m,state)
     for r,u in enumerate(us[g]):fast(m,h,u,self.buf[r])
     diff=(observe(h)-X[j+L])/scale
     # Normalize errors and prefer trajectories that use less contact impulse and shorter saturation.
     s=self.buf;peak=s[:,:,5].max();jerk=max(0.,(np.max(abs(delta[g]))/RAD)-5.)
     cost=diff@diff+.5*prior+.025*max(0.,peak-R[j:j+L,:,5].max()-10)+.012*np.square(delta[g]/RAD).sum()+.08*jerk+.002*s[:,:,2].sum()+3*max(0.,s[:,:,1].max()/RAD-.2)
     if len(ans)>=3 and cost>=ans[-1][0]:continue
     ans.append((cost,copy.copy(h)if not step else None,us[g].copy()if not step else first))
     ans.sort(key=lambda x:x[0]);ans=ans[:3]
   old=ans
  self.path=list(old[0][2]);self.decisions.append(float(old[0][0]))
