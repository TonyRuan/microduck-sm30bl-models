"""P4 residual training. Floating base, simulated reference feedback uses privileged state."""
from drive import *
import sys
import gymnasium as gym
from gymnasium.spaces import Box
sys.path.insert(0,str(D.parent/'recovery'))
from validate_recovery import setup,Controller,classify

class DuckEnv(gym.Env):
 metadata={'render_modes':[]}
 def __init__(self,task='walk',randomize=True,scenario=None):
  super().__init__()
  if task not in ('walk','recover'):raise ValueError(task)
  self.task=task;self.randomize=randomize;self.scenario=scenario
  self.action_space=Box(-1.,1.,(15,),np.float32)
  self.observation_space=Box(-np.inf,np.inf,(73,),np.float32)
  self.model_name='balance' if task=='walk' else 'trainer'
  self.models={};self.env_steps=600 if self.task=='walk'else 450
 def obs(self):
  d=self.d
  phase=2*np.pi*(self.i*.02-1.6)/self.period if self.task=='walk' else 0
  return np.r_[fwd(d.qpos[3:7]),d.qvel[3:6],d.qpos[7:],d.qvel[6:],d.ctrl,self.prev,
   np.sin(phase),np.cos(phase),min(1.,self.i/self.env_steps),self.support/40.,self.context].astype(np.float32)
 def reset(self,*,seed=None,options=None):
  super().reset(seed=seed);r=self.np_random;dr=self.randomize
  g=int(r.choice([200,230,235,240,300])) if dr else 235
  if g not in self.models:self.models[g]=load(self.model_name,g)
  m=self.m=self.models[g];self.rate=r.uniform(.88,1.) if dr else 1.
  self.lag=int(r.integers(0,6))if dr else 0
  self.mu=r.uniform(.55,.90) if dr else .75
  m.geom_friction[m.geom_contype>0,0]=self.mu
  m.actuator_forcerange[:]=[-LIMIT,LIMIT]
  self.geom=classify(m);self.support=np.zeros(3)
  self.prev=np.zeros(15);self.i=0;self.context=np.zeros(1)
  if self.task=='walk':
   self.d=d=neutral(m);self.pi=Walk(m,read(D/'balance.gait.json'))
   self.period=self.pi.config['parameters'][0];self.case='stand'
  else:
   self.case=self.scenario or str(r.choice(['ff','fb','prone','back']))
   off=r.uniform([-2,-1],[2,1]) if dr else [0,0]
   self.d=d=setup(m,self.case,*off);self.pi=Controller(m);self.pi.reset(d)
  self.last_x=d.subtree_com[1,0];self.context[0]=float(self.task=='recover')
  self.summary=dict(battery_g=g,case=self.case,friction=self.mu,lag_ms=self.lag,ratio=self.rate)
  return self.obs(),dict(self.summary)
 def step(self,a):
  d=self.d;m=self.m;w=self.task=='walk';i=self.i
  if self.action_space.shape!=np.shape(a)or not np.isfinite(a).all():raise ValueError('Expected 15 finite action values')
  if w and i<80:
   s=min((i+1)/50,1.);u=m.key_ctrl[0]+(self.pi.goal-m.key_ctrl[0])*s*s*(3-2*s)
  else:
   if w and i==80:self.pi.reset(d)
   u=self.pi.act(d)
  a=np.clip(np.asarray(a,float),-1.,1.)
  delta=a*(.4 if w else 1.5)*RAD
  target=np.clip(u+delta,*m.actuator_ctrlrange.T)
  if not w:target=np.clip(target,d.ctrl-6.1*RAD,d.ctrl+6.1*RAD)
  lag=int(self.np_random.integers(self.lag+1)) if self.lag else 0
  clipped=0;self.support[:]=0;ft=np.zeros(6);power=0.;angle=0.
  for t in range(20):
   if t==lag:d.ctrl[:]=target
   limits(m,d,self.rate);mj.mj_step(m,d)
   raw=m.actuator_gainprm[:,0]*(d.ctrl-d.actuator_length)+m.actuator_biasprm[:,2]*d.actuator_velocity
   clipped+=int(np.any(np.abs(raw-d.actuator_force)>1e-6))
   power+=np.square(d.actuator_force/LIMIT).mean()/20
   q=d.qpos[7:];angle=max(angle,np.max(m.jnt_range[1:,0]-q),np.max(q-m.jnt_range[1:,1]))
  for j,(b,c)in enumerate(d.contact.geom):
   if b*c:continue
   mj.mj_contactForce(m,d,j,ft);cat=self.geom[b+c]
   self.support[cat-1 if cat in (1,2)else 2]+=ft[0]
  vx=(d.subtree_com[1,0]-self.last_x)*50;self.last_x=d.subtree_com[1,0]
  up=fwd(d.qpos[3:7]);elev=d.subtree_com[1,2];roll=up[1];yaw=np.arctan2(d.xmat[1,3],d.xmat[1,0])
  penalty=.25*clipped/20+.45*power+.04*np.mean(a**2)+.12*np.mean((a-self.prev)**2)+min(2.,angle/RAD)
  if w:
   done=abs(roll)>.42 or up[2]<.75 or elev<.17 or self.support[2]>4 or abs(yaw)>.66
   rew=.7*np.exp(-((vx-(.078 if i>=125 else 0))/.085)**2)+.45*up[2]-.5*abs(yaw)-.6*abs(roll)
  else:
   done=bool(abs(roll)>.84)
   still=bool(up[2]>.94 and np.all(self.support[:2]>3)and self.support[2]<1 and np.linalg.norm(d.qvel[:6])<.4)
   rew=.45*up[2]+.4*np.clip(elev/.216,0,1)+1.3*still-.03*np.linalg.norm(d.qvel[3:6])
  self.i+=1;self.prev=a.copy()
  done=bool(done or angle>1.5*RAD)
  return self.obs(),float(rew-penalty-3*done),done,self.i>=self.env_steps,dict(self.summary,limit_ms=clipped,over_deg=float(angle/RAD),x_m=float(self.last_x),height_m=float(elev))
if __name__=='__main__':
 from gymnasium.utils.env_checker import check_env
 for task in ('walk','recover'):
  env=DuckEnv(task);check_env(env,skip_render_check=True)
  print(task,'check_env OK')
