from basics import *
from brake import Reflex
from multiprocessing import Pool
def init():
 global m,d,c,s
 m=load();d=setup(m,'stand')
 c={k:getattr(m,k).copy() for k in ('actuator_gainprm','actuator_biasprm','actuator_forcerange','geom_friction','body_mass','body_inertia','dof_damping','dof_armature')}
 s=np.array([i for i in range(m.ngeom)if '_sole_' in m.geom(i).name or i==0])
def trial(arg):
 W,v,seed=arg
 rng=np.random.default_rng(abs(seed))
 for k,val in c.items():getattr(m,k)[:]=val
 delay=0;err=0;chip=np.zeros(15)
 if seed:
  p=rng.uniform(.94,1.06);m.actuator_gainprm[:,0]*=p;m.actuator_biasprm[:,1]*=p;m.actuator_biasprm[:,2]*=rng.uniform(.91,1.09)
  m.actuator_forcerange[:]*=rng.uniform(.84,1)
  m.geom_friction[s,0]=rng.uniform(.54,.96)
  q=rng.uniform(.975,1.025,16);m.body_mass[1:]*=q;m.body_inertia[1:]*=q[:,None]
  m.dof_damping[6:]*=rng.uniform(.85,1.15);m.dof_armature[6:]*=rng.uniform(.9,1.1)
  delay=rng.integers(0,9);err=rng.uniform(-.003,.003)
  chip=rng.uniform(-.12,.12,15)*DEG
 mj.mj_setConst(m,d);mj.mj_resetDataKeyframe(m,d,0)
 d.qvel[0]=v;d.qvel[1]=rng.uniform(-.06,.06) if seed else 0
 a=Reflex(m,np.array(W));total=0.;low=.25;sat=0
 errseries=rng.normal(0,[.001,.012],(65,2))*(seed!=0)+[err,0.]
 for i in range(65):
  u=a.act(d,errseries[i])
  if delay:mj.mj_step(m,d,nstep=delay)
  d.ctrl[:]=u+chip
  mj.mj_step(m,d,nstep=20-delay)
  e=np.linalg.norm(a.up-rot(d.qpos[3:7]));low=min(low,d.qpos[2])
  sat+=int(np.any(abs(d.actuator_force)>m.actuator_forcerange[:,1]-.00001))
  total+=e+.018*abs(d.qvel[4])+.11*np.linalg.norm(a.c-u)
  if e>.56 or low<.147:break
 success=(i==64 and e<.07 and abs(d.qvel[4])<.25 and d.qpos[2]>.19)
 loss=1.25*(64-i)+total+15*e+1.2*abs(d.qvel[4])+sat*.11+6*(not success)
 return [float(loss),int(success),sat,float(low),float(e)]
if __name__=='__main__':
 import cma
 seed=int(sys.argv[1]);rng=np.random.default_rng(seed);out='runref'+str(seed)+'.json'
 es=cma.CMAEvolutionStrategy([-.4,0,.5,.25,-.25,-.2,0,.4,.2,-.1]+[0]*5,.52,dict(seed=seed,popsize=14,verbose=-9))
 records=[]
 with Pool(4,initializer=init)as pool:
  for it in range(40):
   pop=es.ask()
   v=np.array([.378,-.25])*(.92+.24*min(it/26,1))*rng.uniform(.97,1.04,size=2)
   samples=list(zip(v,rng.integers(1,20000,2) if it%4 else [0,0]))
   if it%3==2:samples.append((rng.uniform(-.18,.3),int(rng.integers(1,20000))))
   a=np.array(pool.map(trial,[(w,x,y) for w in pop for x,y in samples],chunksize=1)).reshape(len(pop),len(samples),5)
   score=a[:,:,0].mean(axis=1)+.18*np.linalg.norm(pop,axis=1)
   es.tell(pop,list(score))
   b=score.argmin()
   records.append(dict(W=es.mean.copy(),win=pop[b],score=score[b],v=v,best=a[b]))
   save(out,records)
   print(it,v.round(2),round(score[b],2),a[b,:,1],flush=True)
