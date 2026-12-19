from engine import *
J=[a for a in dev()if a['case']in ('prone','ff')]+[dict(case=k)for k in ['prone','ff']]
U=part('ff','rise').copy()
V=part('left','rise')
first=66
B=np.stack([np.interp(np.arange(len(U)),[65,72,78,84,90,99,108],v)for v in np.eye(7)[1:-1]],axis=1)
def rise(x):
 u=U.copy()+np.clip(x[-1],-.25,1.25)*(V-U)
 f=(B@x[:-1].reshape(5,5))*np.array([4,3,3,4,4])*RAD
 u[:,2:7]+=f;u[:,12:15]-=f[:,:3]
 return u
def init():
 global cache
 cache={}
def move(a,i):
 if i not in cache:
  m,p,d=setupjob(a);step(m,p,d,bank[a['case']][:100]);cache[i]=d
 return cache[i]
def test(j):
 i,xs=j;a=J[i];dd=move(a,i);m,p=plant(a);res=[]
 for x in xs:
  u=rise(x);d=copy.copy(dd);z,t,_=step(m,p,d,u[:116])
  g=gravity(t);v=t[:,26]
  er=np.sqrt(np.mean((g[92:,0]-.213)**2+.002*np.square(v[92:])+.5*np.square(g[92:,1])))
  loss=34*er+46*abs(g[-1,0]-.212)+abs(v[-1])*.9+12*abs(g[-1,1])+5*max(0,max(z[:,8])-8)+1.0*z[:,3].max()+max(0,z[:,:3].max()-1.2)*1.2
  loss+=.28*np.sum(np.square(np.maximum(0,abs(np.diff(u,axis=0))/RAD-7.3)))+.055*np.linalg.norm(x)+5*max(0,abs(g[76,0])-.14)
  res.append([loss,g[-1,0],er,max(z[:,8]),z[:,3].max(),z[:,:3].max()])
 return np.array(res)
def train():
 import cma
 rng=np.random.default_rng(23821)
 es=cma.CMAEvolutionStrategy(np.r_[np.zeros(25),.32],.52,dict(seed=2331,popsize=9,verbose=-9))
 with Pool(3,initializer=init)as pool:
  xx=[];yy=[];st=time.time()
  for it in range(19):
   xs=es.ask()
   if it==0:xs[0]=np.zeros(26)
   ids=[rng.choice([2,3,12,20,22,24]),rng.choice([6,25,28,5,14]),rng.choice([30,31,11,17,0,8,23,29])]
   y=np.array(pool.map(test,[(i,xs)for i in ids])).transpose(1,0,2);scores=y[:,:,0].mean(1)+.35*y[:,:,0].max(1)
   es.tell(xs,scores);xx.extend(xs);yy.extend(y)
   np.savez('braceup',xs=xx,ys=yy,mean=es.mean)
   print(it,round(time.time()-st,1),min(scores).round(2),scores.mean().round(2),y[scores.argmin()].mean(0).round(2),flush=True)
if __name__=='__main__':train()
