from screen import *
from multiprocessing import Pool
def init():
 global m,d,start,targets,ini,A,lim
 m=model(head_guard=True);d=setup(m,'prone');run(m,d,d.ctrl,2)
 ini=read('seed_prone_340_26.json')
 A=105
 lim=340*DEG*.02
 targets=np.stack(steps(m,ini['x'],340,3,30))
 for g in targets[:A]:run(m,d,d.ctrl+np.clip(g-d.ctrl,-lim,lim),.02)
 start=d.qpos.copy(),d.qvel.copy(),d.ctrl.copy(),d.qacc_warmstart.copy()
def ev(x):
 d.qpos[:],d.qvel[:],d.ctrl[:],d.qacc_warmstart[:]=start
 ts=targets.copy();X=x.reshape(4,9)
 for i,(l,r)in enumerate([(105,115),(115,125),(125,134),(134,145)]):
  a=X[i]*[6,5,4,5,5,6,6,7,7]
  ts[l:r,1:7]+=np.array([a[0],a[1]+a[4],a[2]+a[5],a[3]+a[6],a[7],a[8]])*DEG
  ts[l:r,11:15]+=np.array([a[0],a[1]-a[4],a[2]-a[5],a[3]-a[6]])*DEG
 ts[A:145]=np.clip(ts[A:145],m.jnt_range[1:,0]+.005,m.jnt_range[1:,1]-.005)
 score=0.;v=[]
 for i in range(A,170):
  g=ts[i];run(m,d,d.ctrl+np.clip(g-d.ctrl,-lim,lim),.02)
  if d.qpos[9]>1.107 or d.qpos[19]<-1.107:return (400,None,None)
  if i<136 or (i%3 and i<169):continue
  u=rot(d.qpos[3:7]);vel=d.qvel
  e=np.linalg.norm(u-rot(m.key_qpos[0,3:7]))+2*abs(u[1])+.087*np.linalg.norm(vel[3:5])+1.2*np.linalg.norm(vel[:2])+7*abs(d.qpos[2]-.203)+.18*np.linalg.norm(d.qpos[7:]-m.key_qpos[0,7:])
  score+=e
  v.append([i,round(float(d.qpos[2]*1000)),*np.round(np.r_[u[0:2]*57.,vel[:5]],2)])
  if d.qpos[2]<.146 or abs(u[1])>.56 or u[2]<.66:
   score+=3+(170-i)*2;break
 return (float(score),v,ts if score<95 else None)
if __name__=='__main__':
 import cma
 es=cma.CMAEvolutionStrategy(np.zeros(36),.68,dict(popsize=44,seed=733,verbose=-9))
 best=1.e6
 with Pool(6,initializer=init)as pool:
  for i in range(85):
   pop=es.ask()
   res=pool.map(ev,pop,chunksize=2)
   es.tell(pop,[r[0] for r in res])
   for x,(s,v,ts)in zip(pop,res):
    if s<best and ts is not None:
     best=s;print(i,round(s,2),v[-1],flush=True)
     save('center.json',dict(x=np.c_[ts,np.full(len(ts),.02)],score=s,v=v,par=x,source='prone',rate=340,mouth=3))
   if i%10==0:print('iteration',i,best)
   if best<3:break
