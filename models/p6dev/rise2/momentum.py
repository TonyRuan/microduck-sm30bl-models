from stages import *
jobs=[a for a in dev() if a['case']in ('fr','right','left','fl','fb')]
jobs+=[dict(case=k)for k in ('fr','right','left','fl','fb')]
U=getroll('left').copy()
ranges=np.array([.6,1.8,5,4,4,5,6,.8,.7,0,1.3,2,5,4,3])*RAD
P=np.stack([np.interp(np.arange(len(U)),[0,10,21,31,44],v)for v in np.eye(5)[1:-1]],axis=1)
def wave(x):
 return U+(P@x.reshape(3,15))*ranges
def setupall():
 global starts,model
 starts={};model=cached(235)
def go(job):
 i,X,end=job
 if i not in starts:starts[i]=begin(jobs[i])[-1]
 m,p=plant(jobs[i]);d=starts[i];res=[]
 for x in X:
  q=wave(x);w=copy.copy(d);z,t,_=step(m,p,w,q[:end])
  g=gravity(t);a=t[:,7:22]/RAD
  # Momentum toward the far side before the feet reverse direction.
  dz=(g[-1,0]-g[-5,0])/.08
  spin=g[-1,0]+min(.065*dz,0)
  peak=max(z[:,3].max(),z[:,:3].max());head=max(np.convolve(z[:,6],np.ones(5)*.2,'valid'))
  speed=max(z[:,8]);im=np.maximum(0.,abs(np.diff(q[:end],axis=0))/RAD-7.25)
  excess=np.maximum(0,np.max(abs(a[:,[2,12]]))-56.)
  loss=90*max(0,spin-.36)+17*abs(spin-.24)+26*max(0,g[-1,1]+.76)+6*max(0.,speed-7.69)+.35*np.square(im).sum()+min(35,peak*9)+head*.02+.2*np.linalg.norm(x)+4*excess
  res.append([loss,g[-1,0],g[-1,1],dz,peak,head,speed])
 return np.array(res)
def train():
 import cma
 es=cma.CMAEvolutionStrategy(np.zeros(45),.87,dict(seed=88731,popsize=10,verbose=-9))
 rng=np.random.default_rng(113)
 with Pool(4,initializer=setupall)as pool:
  allx=[];ally=[];tm=time.time()
  for epoch in range(32):
   xs=es.ask()
   if epoch==0:xs[0]=np.zeros(45)
   ids=[int(rng.integers(5,10)),int(rng.integers(20,25)),int(rng.integers(45,50)),int(rng.integers(65,70))]
   if epoch%4==0:ids[-1]=75
   ys=np.array(pool.map(go,[(i,xs,34)for i in ids])).transpose(1,0,2)
   scores=ys[:,:,0].mean(1)+.2*ys[:,:,0].max(1);es.tell(xs,scores)
   allx.extend(xs);ally.extend(ys)
   j=np.argmin(scores);print(epoch,round(time.time()-tm,1),round(scores[j],1),round(np.mean(scores),1),np.mean(ys[j],axis=0).round(2),flush=True)
   np.savez('impulse',xs=allx,ys=ally,mean=es.mean)
if __name__=='__main__':train()
