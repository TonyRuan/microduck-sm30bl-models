from fast import *
from safety import *
from multiprocessing import Pool
import cma
def init():
 global m,orig
 m=load()
 orig={k:getattr(m,k).copy()for k in ['geom_friction','actuator_gainprm','actuator_biasprm','dof_damping']}
def run(job):
 kind,x,seed=job
 for k,v in orig.items():getattr(m,k)[:]=v
 z=np.random.default_rng(seed);a=z.uniform(-1,1,12) if seed else np.zeros(12)
 m.geom_friction[:,0]=.75+a[0]*.19;m.actuator_gainprm[:,0]*=1+a[1]*.05;m.actuator_biasprm[:,1]*=1+a[1]*.05;m.actuator_biasprm[:,2]*=1+a[2]*.09;m.dof_damping[6:]*=1+a[3]*.08
 cap=LIMIT*(.93+.07*a[4])if seed else LIMIT;lag=int(4*(1+a[5])) if seed else 0
 bal=kind in ('+','-')
 d=setup(m,'stand'if bal else kind,a[6]*4,a[7]*3)
 if bal:d.qvel[:2]=[(.369+a[6]*.065)if kind=='+'else (-.245+a[6]*.076),a[7]*.055]
 pi=(Reflex(m,x)if bal else Brace(m,x,kind))if x is not None else None
 if pi:pi.reset(d)
 n=67 if bal else 54
 buf=np.zeros((n,20,8));up=fwd(m.key_qpos[0,3:7]);s=0;u=d.ctrl.copy()
 for i in range(n):
  if pi:u=pi.act(d,(a[9]*.003,a[10]*.01))if bal else pi.act(d)
  fast(m,d,u,buf[i],lag,cap)
  if bal:
   err=np.linalg.norm(fwd(d.qpos[3:7])-up);rate=np.linalg.norm(d.qvel[3:5]);s+=err+.026*rate+.052*np.linalg.norm(d.ctrl-m.key_ctrl[0])
   if err>.52 or d.qpos[2]<.15:break
 q=buf.reshape((-1,8));fv,over,rate,neck,p,h,vel,dvel=q.T
 avg=lambda x:float(np.max(np.convolve(x,np.ones(5)*.2,'valid')))
 ground=avg(fv);head=avg(h);over=over.max()/RAD
 if bal:
  ok=(i==n-1 and err<.074 and rate is not None and np.linalg.norm(d.qvel[3:6])<.35 and d.qpos[2]>.188)
  score=2.7*(n-i-1)+s+20*err+2*np.linalg.norm(d.qvel[3:5])+13*(not ok)+.008*rate.sum()+2*over
 else:
  ok=bool(over<.05)
  score=ground+.19*fv.max()+head*1.45+.26*h.max()+54*min(4,over)+.042*rate.sum()+.09*neck.sum()+.002*p.sum()+4*max(0.,vel.max()-7.64)
 return np.array([score,ok,ground,head,over,rate.sum(),neck.sum(),vel.max()])
def train(reflex=True):
 pri=read(D/'logs/brace.json')
 kinds=['reflex']if reflex else ['ff','fb','fl','fr']
 base={}
 for k in kinds:
  if reflex:base[k]=read(D/'logs/reflex.json')['W'];continue
  v=pri[k]['x'];base[k]=np.r_[np.array(v[2:7])/[23,26,23,20,29],0,v[1]/8,v[8]/5,v[7]/4,0,0,0]
 pops=12
 es={k:cma.CMAEvolutionStrategy(base[k],.28 if reflex else .43,dict(popsize=pops,seed=458+j,verbose=-9))for j,k in enumerate(kinds)}
 hist={k:[base[k]]for k in kinds}
 with Pool(3,initializer=init)as pool:
  for i in range(32 if reflex else 17):
   z={k:es[k].ask()for k in kinds}
   def cases(k):
    return [('+',173*i+9),('-',173*i+44),('+'if i%2 else '-',173*i+78)] if reflex else [(k,0 if i%3==0 else 191*i+3),(k,512+i)]
   seq=[(q,w,j)for k in kinds for w in z[k]for q,j in cases(k)]
   log=np.array(pool.map(run,seq,chunksize=2)).reshape(len(kinds),pops,-1,8)
   show=[]
   for j,k in enumerate(kinds):
    score=log[j,:,:,0].mean(1)+.24*log[j,:,:,0].max(1)
    es[k].tell(z[k],list(score));best=score.argmin();hist[k].extend([z[k][best],es[k].mean.copy()])
    show.append(round(float(score.min()),2))
   print(i,show,flush=True)
   save(D/'logs'/('train_'+kinds[0]+'.json'),hist)
  out={}
  for k in kinds:
   pop=[None]+hist[k][::4]+hist[k][-2:]
   cond=[(q,j)for j in [0,1684,5198,4182,2543,1602,4124,2471] for q in (['+','-'] if reflex else [k])]
   s=np.array(pool.map(run,[(f,u,j)for u in pop for f,j in cond],chunksize=2)).reshape(len(pop),-1,8)
   scores=s[:,:,0].mean(1)+.26*s[:,:,0].max(1)
   best=int(scores[1:].argmin()+1)
   out[k]=dict(params=pop[best],base=s[0],tuned=s[best],validation=scores)
   print(k,np.round(s[0].mean(0),3),np.round(s[best].mean(0),3),flush=True)
   save(D/'policies'/('reflex.json' if reflex else 'brace.json'),out)
if __name__=='__main__':train(sys.argv[1]=='reflex')
