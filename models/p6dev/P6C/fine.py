from evol import *
import evol
def start():
 init()
def batch(item):
 i,us=item;m,p,d=restore(evol.items[i]);L=[]
 for v in us:
  w=copy.copy(d);z,s,q=step(m,p,w,v[38:94],True);g=gravity(s)
  e=q[:,7:]/RAD;roll=e[:,1];yaw=e[:,0];pitch=e[:,2]
  prox=max(np.max(np.minimum(roll-(12.7-.24*yaw.clip(0,7)),(pitch-29)*.4)),max(roll)-14.3,max(e[:,8])-11.,-min(e[:,7])-9.5)
  head=peak(z[:,6]);st=z[:,:4].max();speed=z[:,8].max()
  loss=75*np.linalg.norm(g[42]-[-.793,-.32,.51])+42*np.linalg.norm(g[-1]-[-.93,-.02,.36])+31*max(0,prox)+5*max(0,roll.max()-12.5)
  loss+=.08*head+.4*max(0,head-85)+9*st+21*max(0,st-1.3)+1.5*np.sum(np.maximum(0,abs(np.diff(v[35:75],axis=0)/RAD)-8.15)**2)+5*max(0,speed-8.5)
  L.append([loss,head,st,speed,prox,g[-1,0],g[-1,1]])
 return L
if __name__=='__main__':
 import cma
 rng=np.random.default_rng(517);x0=np.load('evol.npz')['xs'][81]
 es=cma.CMAEvolutionStrategy(x0,.57,dict(seed=617,popsize=10,verbose=-9))
 X=[];Y=[];IDS=[];t=time.time()
 with Pool(4,initializer=start)as p:
  for it in range(33):
   xs=es.ask()
   if it==0:xs[0]=x0
   us=[U['swing']+correction(x)for x in xs]
   ids=[rng.choice(a) for a in [[16,17,18,38,41,75],[6,106,95],[1,3,2,48,50,57,100,140],[0,19,21,22,36,40]]]
   res=np.array(p.map(batch,[(i,us)for i in ids])).transpose(1,0,2)
   cost=res[:,:,0].mean(1)+.24*res[:,:,0].max(1)+np.linalg.norm(xs,axis=1)*.47
   es.tell(xs,cost);X.extend(xs);Y.extend(res);IDS.append(ids);j=cost.argmin()
   print(it,round(time.time()-t,1),cost.min().round(1),cost.mean().round(1),j,res[j].mean(0).round(2),flush=True)
   np.savez('fine',xs=X,ys=Y,ids=IDS,mean=es.mean)
