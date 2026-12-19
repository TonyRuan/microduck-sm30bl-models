"""Short simulation-only perturbations of P5 terminal head, neck, hip, knee, ankle and jaw angles."""
from tuck import *
import tuck
def train(opt):
 import cma
 c,seed,size=opt;init()
 d,base,lead=tuck.seeds[c]
 p=12 if c=='prone' else 11
 n=6;t0=max(1,p-9)
 nodes=np.r_[0,np.arange(n)*5+t0,t0+n*5+7]
 B=np.stack([np.interp(np.arange(len(base)),nodes,y)for y in np.eye(n+2)[1:-1]],axis=1)
 scale=np.array([.9,1.,1.,2.,2.5,.12])*RAD
 def wave(z):
  w=base.copy()
  delta=(B@z.reshape(n,6))*scale
  w[:,2:7]+=delta[:,:5];w[:,12:15]-=delta[:,:3];w[:,9]+=delta[:,5]
  w[:,9]=np.clip(w[:,9],.1*RAD,5*RAD)
  w[:,5:7]=np.clip(w[:,5:7],-53.95*RAD,[15.5*RAD,53.95*RAD])
  return clip(np.clip(w,*m.actuator_ctrlrange.T))
 def calc(z):
  v=wave(z)
  w=copy.copy(d);out,t=step(w,v[:62],True)
  err,h,lin,r=metrics(m,w)
  final=err*3+abs(h-.203)*10+lin+r*.18
  neck=t[:,12]/RAD;sat=(abs(t[:,48])>.98066).sum()
  # Use continuous joint and torque penalties. Keep the heel and foot catch.
  x0=max(0, out[0]-.005)
  cost=6*min(100,final)+18*(abs(h-.203)>.03)+8*(err>.25)+.006*sat+.8*out[7]+.09*max(0,out[2]-8)
  cost+=1.5*out[8]+.012*out[10]+.003*out[9]+2*np.log1p(x0*4)+.0006*np.sum(np.maximum(0,-neck-49)**2)
  cost+=.005*np.linalg.norm(z)+.003*out[5]
  return cost,v
 x=np.zeros((n,6))
 if seed%4==0:x[:,4]=[-2,-6,-9,-11,-9,-6];x[:,3]=[1,2,6,8,6,3]
 if seed%4==1:x[:,4]=[-.5,-1,-2,-3,-3,-1];x[:,3]=[0,1,2,3,2,1]
 es=cma.CMAEvolutionStrategy(x.ravel(),size,dict(popsize=10,seed=seed,verbose=-9,tolfun=0))
 best=1e9
 for gen in range(46):
  pop=es.ask();scores=[]
  for z in pop:
   cost,v=calc(z);scores.append(cost)
   if cost<best:
    a=score(c,v)
    if a['ok']:
     best=cost;np.save(here/(c+str(seed)+'.npy'),v);save(here/(c+str(seed)+'.json'),dict(**a,eval_cost=cost,gen=gen,seed=seed))
  es.tell(pop,scores)
  if gen%10==0:print(c,seed,gen,round(best,3),flush=True)
if __name__=='__main__':
 with Pool(8)as p:p.map(train,[(c,s,v)for c in ['prone','ff']for s,v in zip([88,89,90,91],[1.9,1.,.4,1.4])])
