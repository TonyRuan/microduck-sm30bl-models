from tune_roll import *
B0=fix(np.array([8.,0.,-3.,1.,0.]))
tt=np.arange(len(B0));V=np.stack([np.interp(tt,[35,46,58,67,78],v)for v in np.eye(5)[1:4]],1);w0=np.array([.7,1.8,4,4,4,5,5,.8,.9,0,1.,2.,4.,5.,6.])
def wave2(x):
 u=B0.copy()
 u[23:,:]+=V[23:]@x.reshape(3,15)*w0*RAD
 return u
def init():
 global starts
 starts={}
def eval1(item):
 i,models=item;a=jobs[i]
 if i not in starts:
  m,p,d=begin(a);step(m,p,d,B0[:35]);starts[i]=d
 m,p=plant(a);res=[]
 for u in models:
  d=copy.copy(starts[i]);z,t,_=step(m,p,d,u[35:94]);g=gravity(t)
  score=115*max(0,g[-1,0]+.84)+15*max(0,abs(g[-1,1])-.13)+10*max(0,g[19,0]+.4)
  speed=max(z[:,8]);head=max(np.convolve(z[:,6],np.ones(5)*.2,'valid'));peak=z[:,:4].max()
  score+=head*.045+max(0.,head-125)*.045+max(0.,speed-7.60)*3.5+min(18,peak*8)
  penalty=np.maximum(0,abs(np.diff(u[34:],axis=0))/RAD-7.35)
  score+=.16*np.square(penalty).sum()+1.2*max(0,abs(t[:,14]/RAD).max()-8.)+.75*max(0,t[:,8].max()/RAD-12)+.25*max(0,-t[:,11].min()/RAD-52)
  res.append([score,g[-1,0],peak,head,speed])
 return res
if __name__=='__main__':
 import cma
 rng=np.random.default_rng(51910)
 initial=np.zeros((3,15));initial[1,14]=1.4;initial[1,13]=-1
 es=cma.CMAEvolutionStrategy(initial.ravel(),.7,dict(seed=627,popsize=9,verbose=-9))
 with Pool(5,initializer=init)as pool:
  X=[];Y=[];IDS=[]
  for it in range(25):
   xs=es.ask()
   if it==0:xs[0]=np.zeros(45)
   us=[wave2(x)for x in xs]
   ids=[rng.integers(i*5,i*5+5)+25*rng.integers(3)for i in range(5)]
   if it%2==0:ids[it%5]=75+it%5
   y=np.array(pool.map(eval1,[(i,us)for i in ids])).transpose(1,0,2);loss=y[:,:,0].mean(1)+.13*y[:,:,0].max(1)
   es.tell(xs,loss);X.extend(xs);Y.extend(y);IDS.append(ids)
   print(it,loss.min().round(2),y[loss.argmin()].mean(0).round(2),np.round(y[0,:,1],2),flush=True)
   np.savez('tail',xs=X,ys=Y,ids=IDS,mean=es.mean)
