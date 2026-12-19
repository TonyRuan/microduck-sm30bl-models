from jam import *
import pickle
B=np.stack([np.interp(np.arange(140),[19,24,30,36,45],v)for v in np.eye(5)[1:-1]],1)
def add(x):
 z=np.zeros_like(U['rise'])
 z[:,2:7]=(B@x.reshape(3,5))*[3.,3.,3.,4.,4.]*RAD
 z[:,12:15]=-z[:,2:5]
 return z
def init():
 global curr
 curr=pickle.load(open('jam.pkl','rb'))
def trial(item):
 k,xs=item;row=curr[k];m,p,d=reload(row);b=Brace();scores=[]
 u=np.stack([b.step(d,t,U['rise'][t])for t in range(16,64)])
 step(m,p,d,u[:4])
 for x in xs:
  v=u.copy()+add(x)[16:64]
  v=np.clip(v,*m.actuator_ctrlrange.T);w=copy.copy(d)
  z,s,q=step(m,p,w,v[4:60],True)
  g=gravity(s)
  h=peak(z[:,6]);st=z[:,:4].max();speed=z[:,8].max();ang=s[:,13].min()/RAD
  loss=240*abs(g[-1,0]+.632)+12*abs(s[-1,26]+1.1)+30*abs(g[-1,1])+50*abs(g[24,0]+.826)+.07*h+.36*max(0,h-100)+22*st+15*max(0,-ang-49)+max(0,speed-9)*4+.3*np.square(np.maximum(abs(np.diff(v,axis=0))/RAD-7.7,0)).sum()
  scores.append([loss,h,st,speed,ang,g[-1,0],s[-1,26]])
 return scores
if __name__=='__main__':
 import cma
 rng=np.random.default_rng(602)
 es=cma.CMAEvolutionStrategy(np.zeros(15),.76,dict(seed=3847,popsize=9,verbose=-9))
 X=[];Y=[];S=[];t=time.time()
 with Pool(4,initializer=init)as p:
  for it in range(22):
   xs=es.ask()
   if it==0:xs[0]=np.zeros(15)
   keys=[rng.choice(z)for z in [('fr3','ff5'),('left4','fr0'),('right5','fb2'),('fb3','fl3')]]
   y=np.array(p.map(trial,[(k,xs)for k in keys])).transpose(1,0,2)
   c=y[:,:,0].mean(1)+.3*y[:,:,0].max(1)+.4*np.linalg.norm(xs,axis=1)
   es.tell(xs,c);X.extend(xs);Y.extend(y);S.append(keys)
   print(it,round(time.time()-t,1),c.argmin(),round(c.min(),1),y[c.argmin()].mean(0).round(2),flush=True)
   np.savez('jamfit',xs=X,ys=Y,ids=S)
