from diag import *
R0=U['rise'];P=np.stack([np.interp(np.arange(len(R0)),[28,34,39,44,49,53,57,61,65],v)for v in np.eye(9)[1:-1]],1)
W=np.array([4.,4.,4.,4.,4.])
def shape(x):
 r=R0.copy()
 f=(P@x.reshape(7,5))*RAD*W
 r[:,2:7]+=f;r[:,12:15]-=f[:,:3]
 return r
def init():
 global start
 start={}
def go(job):
 idx,xs=job
 if idx not in start:
  m,p,d=loadinit(idx);step(m,p,d,R0[:29]);start[idx]=d
 m,p=plant(jobs[idx]);results=[]
 for x in xs:
  d=copy.copy(start[idx]);u=shape(x);z,t,q=step(m,p,d,u[29:71]);g=gravity(t)
  head=np.convolve(z[:,6],np.full(5,.2),'valid').max()
  # Target g at 56,60,64,68,70, and compatible pitch rates.
  err=(g[[27,31,35,39,41],0]+np.array([.65,.60,.52,.39,.30]))
  spin=t[-1,26]+2.62
  score=90*abs(err[-1])+14*abs(err).sum()+5*abs(spin)+.055*head+.10*max(0,head-88)+2*max(0,z[:,:4].max()-1.2)+.5*max(0,z[:,8].max()-8)+12*abs(g[-1,1])
  score+=.09*np.square(np.maximum(0,np.abs(np.diff(u[28:66],axis=0))/RAD-7.4)).sum()+.014*np.linalg.norm(x)
  results.append([score,head,err[-1],spin,z[:,:4].max()])
 return np.array(results)
fails=[8,20,26,28,30,49,63,64,93,127,149]
good=[i for i in inds if i not in fails and i not in (91,99,107,108)]
if __name__=='__main__':
 import cma
 es=cma.CMAEvolutionStrategy(np.zeros(35),.56,dict(popsize=10,seed=88336,verbose=-9))
 rng=np.random.default_rng(407)
 with Pool(3,initializer=init)as pool:
  X=[];Y=[];ids=[];starttime=time.time()
  for i in range(50):
   xs=es.ask()
   if i%8==0:xs[0]=np.zeros(35)
   if i%8==7:xs[0]=es.mean
   jj=[rng.choice(fails),rng.choice(good),rng.choice([0,1,2,3,4,5,6,7]) if i%2 else rng.choice(fails)]
   y=np.array(pool.map(go,[(idx,xs)for idx in jj])).transpose(1,0,2)
   scores=y[:,:,0].mean(1)+.38*y[:,:,0].max(1)
   es.tell(xs,scores);X.extend(xs);Y.extend(y);ids.extend([jj]*len(xs))
   print(i,round(time.time()-starttime,2),*jj,round(scores.min(),1),round(scores.mean(),1),y[scores.argmin()].mean(0).round(2),flush=True)
   np.savez('search',x=X,y=Y,ids=ids,mean=es.mean)
