from sweep import *
from trim import correction
import pickle
def init():
 global items
 items=pickle.load(open('warm.pkl','rb'))
def trial(item):
 i,us=item;row=items[i]
 m,p,d=restore(row);L=[];u=row[1]
 for v in us:
  w=copy.copy(d);z,s,q=step(m,p,w,v[38:81],True);g=gravity(s)
  e=q[:,7:]/RAD;roll=e[:,1];yaw=e[:,0];pitch=e[:,2]
  peakroll=roll[pitch>32].max(initial=0)
  prox=np.max(np.minimum(roll-(13.4-.27*yaw.clip(0,7)),(pitch-30)*.4))
  head=peak(z[:,6])
  loss=90*np.linalg.norm(g[-1]-[-.794,-.315,.51])+30*np.linalg.norm(g[28]-[-.445,-.78,.43])+7*max(0,peakroll-11.6)+max(0,prox)*26
  loss+=.08*head+.45*max(0,head-90)+2.5*z[:,:4].max()+.2*np.sum(np.maximum(0,abs(np.diff(v[35:75],axis=0)/RAD)-7.5)**2)+3*max(0,z[:,8].max()-8.5)
  L.append([loss,head,peakroll,g[-1,0],g[-1,1],prox])
 return L
if __name__=='__main__':
 import cma
 rng=np.random.default_rng(9181);es=cma.CMAEvolutionStrategy(np.zeros(30),.78,dict(seed=324,popsize=10,verbose=-9))
 X=[];Y=[];IDS=[];t=time.time()
 with Pool(4,initializer=init)as p:
  for it in range(28):
   xs=es.ask()
   if it==0:xs[0]=np.zeros(30)
   us=[U['swing']+correction(x)for x in xs]
   ids=[rng.choice(a) for a in [[16,17,18,38,41,106],[1,3,6,75,95],[2,4,48,50,57,100,140],[0,19,21,22,33,35,40]]]
   res=np.array(p.map(trial,[(i,us)for i in ids])).transpose(1,0,2)
   cost=res[:,:,0].mean(1)+.25*res[:,:,0].max(1)+np.linalg.norm(xs,axis=1)*.55
   es.tell(xs,cost);X.extend(xs);Y.extend(res);IDS.append(ids);j=cost.argmin()
   print(it,round(time.time()-t,1),cost.min().round(1),cost.mean().round(1),j,res[j].mean(0).round(2),flush=True)
   np.savez('evol',xs=X,ys=Y,ids=IDS,mean=es.mean)
