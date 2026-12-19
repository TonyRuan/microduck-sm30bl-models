from tune import *
from selectgain import choose
delta=choose(155)
D=np.array([3.,2.,3.,3.,3.])
knots=[27,31,35,38,42,46,50,54,57,61]
B=np.stack([np.interp(np.arange(len(R0)),knots,v)for v in np.eye(len(knots))[1:-1]],1)
def trial(x):
 r=R0.copy();f=delta+(B@x.reshape(8,5))*RAD*D
 r[:,2:7]+=f;r[:,12:15]-=f[:,:3]
 return r
def cache():
 global starts
 starts={}
def go2(job):
 idx,xs=job
 if idx not in starts:
  m,p,d=loadinit(idx);step(m,p,d,R0[:28]);starts[idx]=d
 m,p=plant(jobs[idx]);results=[]
 for x in xs:
  d=copy.copy(starts[idx]);u=trial(x);z,t,q=step(m,p,d,u[28:71]);g=gravity(t)
  head=np.convolve(z[:,6],np.full(5,.2),'valid').max()
  total=np.convolve(z[:,4:8].sum(1),np.full(5,.2),'valid').max()
  err=g[-1,0]+.3;spin=t[-1,26]+2.62
  score=120*abs(err)+6*abs(spin)+.16*head+.25*max(0,head-80)+6*max(0,z[:,:4].max()-1.15)+1.4*max(0,z[:,8].max()-8)+20*abs(g[-1,1])+.02*total
  score+=.5*np.square(np.maximum(0,np.abs(np.diff(u[27:66],axis=0))/RAD-7.45)).sum()+.04*np.linalg.norm(x)
  score+=5*np.maximum(0,np.max((u-m.actuator_ctrlrange[:,1])/RAD)+1)+5*np.maximum(0,np.max((m.actuator_ctrlrange[:,0]-u)/RAD)+1)
  results.append([score,head,err,spin,z[:,:4].max(),z[:,8].max(),total])
 return np.array(results)
if __name__=='__main__':
 import cma
 es=cma.CMAEvolutionStrategy(np.zeros(40),.38,dict(popsize=9,seed=67108,verbose=-9))
 rng=np.random.default_rng(3108)
 with Pool(3,initializer=cache)as pool:
  X=[];Y=[];ids=[];starttime=time.time()
  for i in range(46):
   xs=es.ask()
   if i%8==0:xs[0]=np.zeros(40)
   if i%8==7:xs[0]=es.mean
   jj=[rng.choice([21,86,30,109,28,149,8]),rng.choice(good),rng.choice(range(8)) if i%2 else rng.choice(fails)]
   y=np.array(pool.map(go2,[(idx,xs)for idx in jj])).transpose(1,0,2)
   scores=y[:,:,0].mean(1)+.45*y[:,:,0].max(1)
   es.tell(xs,scores);X.extend(xs);Y.extend(y);ids.extend([jj]*len(xs))
   print(i,round(time.time()-starttime,2),*jj,round(scores.min(),1),round(scores.mean(),1),y[scores.argmin()].mean(0).round(2),flush=True)
   np.savez('second',x=X,y=Y,ids=ids,mean=es.mean)
