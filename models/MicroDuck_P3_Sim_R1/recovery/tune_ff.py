"""Refine a continuous forward fall in the nominal simulator only."""
from validate import *
from multiprocessing import Pool
def init():
 global m,d,state,base,lim,up
 m=model(head_guard=True);d=setup(m,'ff');run(m,d,d.ctrl,2)
 base=program('prone');lim=340*DEG*.02;up=gravity(m.key_qpos[0,3:7])
 for g in base[:123]:run(m,d,d.ctrl+np.clip(g-d.ctrl,-lim,lim),.02)
 state=(d.qpos.copy(),d.qvel.copy(),d.ctrl.copy(),d.qacc_warmstart.copy())
def evalone(x):
 d.qpos[:],d.qvel[:],d.ctrl[:],d.qacc_warmstart[:]=state
 U=base.copy()
 for (l,r),b in zip(((123,130),(130,138),(138,146),(146,155)),x.reshape(4,6)):
  U[l:r,1:7]+=b*DEG;U[l:r,11:15]+=b[:4]*[1,-1,-1,-1]*DEG
 U=np.clip(U,m.actuator_ctrlrange[:,0],m.actuator_ctrlrange[:,1])
 score=0
 for i in range(123,194):
  g=U[i] if i<len(U) else m.key_ctrl[0]
  run(m,d,d.ctrl+np.clip(g-d.ctrl,-lim,lim),.02)
  if i>=146:
   e=np.linalg.norm(gravity(d.qpos[3:7])-up)+.12*np.linalg.norm(d.qvel[3:6])+np.linalg.norm(d.qvel[:3])+.1*np.linalg.norm(d.qpos[7:]-m.key_qpos[0,7:])
   score+=e
   if e>1.5:score+=(194-i)*3;break
 return score,U if score<15 else None
if __name__=='__main__':
 import cma
 es=cma.CMAEvolutionStrategy(np.zeros(24),.66,dict(seed=912,popsize=28,verbose=-9))
 best=1.e6;init()
 with Pool(4,initializer=init)as pool:
  for j in range(36):
   pop=es.ask();out=pool.map(evalone,pop,chunksize=1)
   es.tell(pop,[a[0]for a in out])
   for x,(s,u)in zip(pop,out):
    if s<best:
     best=s;print(j,s,flush=True)
     if u is not None:save('recover_ff.json',dict(source='ff',rate=340,mouth=3,x=np.c_[u,np.full(len(u),.02)],par=x,score=s))
   if best<2.1:break
 y=simulate('ff','ff',record=True,restart=True)
 save('ff_nominal.json',y);print(y,flush=True)
