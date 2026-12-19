"""Learn a short impact-attenuation posture in each falling direction."""
from basics import *
sys.path.insert(0,str(D.parent))
from geom.floor import model
from multiprocessing import Pool
def init():
 global m,base
 m=model()
 base={k:getattr(m,k).copy() for k in ['actuator_forcerange','geom_friction','actuator_gainprm','actuator_biasprm','body_mass','body_inertia']}
def trial(arg):
 kind,u,seed=arg; rng=np.random.default_rng(seed)
 for k,v in base.items():getattr(m,k)[:]=v
 delay=0;extra=0;roll=0
 if seed:
  m.actuator_forcerange[:]*=rng.uniform(.84,1)
  m.geom_friction[:,0]*=rng.uniform(.85,1.17)
  p=rng.uniform(.94,1.06);m.actuator_gainprm[:,0]*=p;m.actuator_biasprm[:,1]*=p;m.actuator_biasprm[:,2]*=rng.uniform(.91,1.09)
  q=rng.uniform(.975,1.025,16);m.body_mass[1:]*=q;m.body_inertia[1:]*=q[:,None]
  delay=int(rng.integers(0,10));extra=rng.uniform(-4,4);roll=rng.uniform(-4,4)
 mj.mj_setConst(m,mj.MjData(m));d=setup(m,kind,extra,roll);goal=m.key_ctrl[0]+u*DEG
 N=46;f=np.empty(N*20);q=np.empty((N*20,15));old=d.ctrl.copy()
 for i in range(N):
  old=old+np.clip((goal if i<25 else m.key_ctrl[0])-old,-2.4*DEG,2.4*DEG)
  for j in range(20):
   if j==delay:d.ctrl[:]=old
   mj.mj_step(m,d);f[i*20+j]=d.qfrc_constraint[2];q[i*20+j]=d.qpos[7:]
 error=np.maximum(0,np.maximum(m.jnt_range[1:,0]-q,q-m.jnt_range[1:,1]))/DEG
 peak=np.convolve(f,np.full(5,.2),'valid').max()
 cost=peak+.25*f.max()+70*error.max()+6*np.sqrt((error**2).sum())+.33*np.linalg.norm(u)
 return np.array([cost,peak,f.max(),error.max(),np.linalg.norm(d.qvel[3:6])])
def pose(x,kind):
 u=np.zeros(15);x=np.clip(x,-1,1)
 u[2:7]=x[:5]*[17,21,15,12,22];u[12:15]=-u[2:5];u[9]=4+4*x[5]
 if kind in ('fl','fr'):
  u[1]=u[11]=x[6]*7;u[8]=x[7]*4;u[7]=x[8]*3
 return u
if __name__=='__main__':
 import cma
 kinds=('ff','fb','fl','fr')
 opts={k:cma.CMAEvolutionStrategy(np.zeros(6 if k in kinds[:2] else 9),.65,dict(seed=673+i,popsize=10,verbose=-9))for i,k in enumerate(kinds)}
 hist={k:[] for k in kinds}
 with Pool(4,initializer=init)as pool:
  for it in range(16):
   pop={k:o.ask()for k,o in opts.items()};seeds=[0 if it%2==0 else it*31,986+it]
   vals=np.array(pool.map(trial,[(k,pose(w,k),s) for k in kinds for w in pop[k] for s in seeds],chunksize=1)).reshape(4,10,2,5)
   for k,a in zip(kinds,vals):
    losses=a[:,:,0].mean(axis=1);b=losses.argmin()
    opts[k].tell(pop[k],list(losses))
    hist[k].append([pose(pop[k][b],k),pose(opts[k].mean,k)])
   print(it,vals[:,:,:,0].mean(axis=2).min(axis=1).round(1),flush=True)
   save('brace_train.json',hist)
  dev=[0,795,587,4398,94,991,22]
  candidates={k:[np.zeros(15)]+[a for i in (1,5,9,12,15)for a in hist[k][i]]for k in kinds}
  v=np.array(pool.map(trial,[(k,a,s)for k in kinds for a in candidates[k] for s in dev],chunksize=1)).reshape(4,-1,len(dev),5)
  record={}
  for k,a in zip(kinds,v):
   scores=a[:,:,0].mean(axis=1)+.35*a[:,:,0].max(axis=1)+.35*a[:,0,0]
   best=int(scores.argmin())
   record[k]=dict(x=candidates[k][best],best=best,dev=dev,before=a[0],after=a[best])
   print(k,best,a[0].mean(axis=0),a[best].mean(axis=0),flush=True)
  save('brace.json',record)
