"""Simulation only. Fit feedback around the two non-deployable get-up references."""
from validate import *
from multiprocessing import Pool
def init():
 global m,raw,record,states,nom,lo,hi
 m=model(head_guard=True);record={};nom={};states={}
 lo,hi=m.actuator_ctrlrange.T
 for side in ('prone','back'):
  with np.load(D/(side+'.npz')) as z:
   n=len(program(side))
   record[side]=z['qpos'][19:n*20:20]
   nom[side]=z['ctrl'][:n*20:20]
 raw={k:getattr(m,k).copy()for k in ['body_mass','body_inertia','actuator_forcerange','actuator_gainprm','actuator_biasprm','geom_friction']}
def evaluate(arg):
 side,seed,W=arg
 rng=np.random.default_rng(seed)
 for k,val in raw.items():getattr(m,k)[:]=val
 m.actuator_forcerange[:]*=rng.uniform(.88,1.)
 m.geom_friction[:,0]*=rng.uniform(.90,1.1)
 p=rng.uniform(.97,1.03);m.actuator_gainprm[:,0]*=p;m.actuator_biasprm[:,1]*=p;m.actuator_biasprm[:,2]*=rng.uniform(.95,1.05)
 delay=int(rng.integers(0,6))
 b=rng.uniform(.987,1.013,16);m.body_mass[1:]*=b;m.body_inertia[1:]*=b[:,None]
 mj.mj_setConst(m,mj.MjData(m))
 if (side,seed) not in states:
  d=setup(m,side,rng.uniform(-1,1),rng.uniform(-1,1));run(m,d,d.ctrl,2)
  states[side,seed]=(d.qpos.copy(),d.qvel.copy(),d.ctrl.copy(),d.qacc_warmstart.copy())
 d=mj.MjData(m);d.qpos[:],d.qvel[:],d.ctrl[:],d.qacc_warmstart[:]=states[side,seed]
 v=d.ctrl.copy();lim=340*DEG*.02;N=len(nom[side])
 st=m.key_ctrl[0];up=gravity(m.key_qpos[0,3:7]);rr=record[side]
 best=0.;avg=0.;sat=0;err=0.;ct=0;good=0
 noise=rng.normal(0,.0018,(N,17))
 for t in range(N+65):
  goal=st
  if t<N:
   goal=nom[side][t].copy()
   if t:
    a=gravity(rr[t-1,3:7])[:2]-gravity(d.qpos[3:7])[:2]+noise[t,:2]
    x=rr[t-1,7:]-d.qpos[7:]+noise[t,2:]
    j=x*np.r_[.1,.15,W[:5],.1,.1,0.,.1,.15,W[:3]]
    j[[0,1,7,8,10,11]]=0
    j[2:7]+=W[5:10]*a[0];j[12:15]-=W[5:8]*a[0];j[[1,11]]+=a[1]*W[10]
    goal+=np.clip(j,-.14,.14)
    err+=np.linalg.norm(a)+.26*np.linalg.norm(x)
  v=np.clip(v+np.clip(goal-v,-lim,lim),lo,hi)
  if delay:mj.mj_step(m,d,nstep=delay)
  run(m,d,v,.02-.001*delay)
  e=np.linalg.norm(gravity(d.qpos[3:7])-up)
  p=d.subtree_com[1,2]-.045*e
  best=max(best,p);sat+=int((abs(d.actuator_force)>=m.actuator_forcerange[:,1]-1.e-6).any())
  if t>=N-15:avg+=p/80
  if t>=N+15 and e<.105 and abs(d.qpos[2]-.203)<.014 and np.linalg.norm(d.qvel[3:6])<.5 and np.linalg.norm(d.qvel[:3])<.1:good+=1
 return [float((best+2*avg)*1000-80*err/N-sat*.2),best*1e3,avg*1e3,err/N,sat,int(good==50)]
if __name__=='__main__':
 import cma
 kinds=('prone','back');rng=np.random.default_rng(8251)
 opts={k:cma.CMAEvolutionStrategy(np.zeros(11),.35,dict(popsize=8,seed=399+i,verbose=-9)) for i,k in enumerate(kinds)}
 hist=[]
 with Pool(4,initializer=init)as pool:
  for it in range(14):
   pop={k:o.ask()for k,o in opts.items()};dev=rng.integers(1200,3300,2)
   a=np.array(pool.map(evaluate,[(k,int(s),w)for k in kinds for w in pop[k]for s in dev],chunksize=1)).reshape(2,8,2,6)
   for k,v in zip(kinds,a):opts[k].tell(pop[k],list(-v[:,:,0].mean(axis=1)))
   hist.append(dict(seeds=dev,weights={k:o.mean.copy()for k,o in opts.items()},mean=a.mean(axis=(1,2))))
   print(it,a.mean(axis=(1,2))[:,1].round(1),flush=True)
   save('fit.json',hist)
  seeds=list(range(86860,86884))
  a=np.array(pool.map(evaluate,[(k,s,w)for k in kinds for w in [np.zeros(11),opts[k].mean]for s in seeds],chunksize=1)).reshape(2,2,len(seeds),6)
  save('transfer.json',dict(order=kinds,labels=['reward','best_height_minus_tilt_penalty_mm','late_height_minus_tilt_penalty_mm','tracking_error','sat_samples','stable_pose_only'],seeds=seeds,data=a,mean=a.mean(axis=2),weights=hist[-1]['weights']))
  print(a.mean(axis=2))
