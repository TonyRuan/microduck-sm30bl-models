from utils import *
from recovery import ADJ
from run import cases
home=pathlib.Path(__file__).resolve().parent
A={a['tag']:a for a in cases('wide')}
B=np.stack([np.interp(np.arange(140),[35,39,44,52,61],v)for v in np.eye(5)[1:-1]],1)
order=[0,1,2,3,4,5,6,10,11,12,13]
def patch(x):
 adj=np.zeros((140,15));adj[:,order]=(B@x.reshape(3,-1))*np.array([3.,2.,6.,6.,4.,6.,4.,2.,3.,4.,5.])*RAD
 return adj
@lru_cache(None)
def build(tag):
 a=A[tag];p0=home/'out'/'wide_new'
 j=read(p0/(tag+'.json'));u=np.load(p0/(tag+'.npz'))['ctrl']
 t=next(v['t']for v in j['selection'] if v['choice']=='roll')
 m,p,d=setupjob(a);step(m,p,d,u[:t+36]);return d
def test(item):
 tag,xs=item;dd=build(tag);m,p=plant(A[tag]);scores=[]
 for x in xs:
  d=copy.copy(dd);v=U['swing']+ADJ['normal']+patch(x)
  v=np.clip(v,*m.actuator_ctrlrange.T)
  z,s,q=step(m,p,d,v[36:76],True);e=q[:,7:]/RAD;g=gravity(s)
  hip=e[:,1].max();risk=(e[:,1]+.34*e[:,0]).max()
  peakhead=peak(z[:,6]);st=z[:,:4].max();speed=z[:,8].max()
  cost=43*max(0,hip-11.8)+30*max(0,risk-13.2)+15*max(0,-e[:,7].min()-9.6,e[:,8].max()-11.)+14*max(0,e[:,0].max()-8.5)
  cost+=.085*peakhead+9*st+3*max(0,speed-9)+.5*np.square(np.maximum(abs(np.diff(v[34:73],axis=0))/RAD-8.75,0)).sum()
  cost+=95*np.linalg.norm(g[-1]-[-.65,-.48,.59])+38*np.linalg.norm(g[25]-[-.406,-.87,.28])
  scores.append([cost,hip,risk,peakhead,st,speed,g[-1,0],g[-1,1]])
 return scores
if __name__=='__main__':
 import cma
 rng=np.random.default_rng(7182)
 es=cma.CMAEvolutionStrategy(np.zeros(33),.95,dict(seed=9172,popsize=10,verbose=-9))
 X=[];Y=[];sel=[];t=time.time()
 with Pool(4)as p:
  for it in range(32):
   xs=es.ask()
   if it==0:xs[0]=np.zeros(33)
   ids=[rng.choice(g)for g in [('fb2','fb3'),('fb4','back2','fr3'),('fr0','left4','right5'),('fl2','left1')]]
   y=np.array(p.map(test,[(i,xs)for i in ids])).transpose(1,0,2)
   c=y[:,:,0].mean(1)+.3*y[:,:,0].max(1)+np.linalg.norm(xs,axis=1)*.6
   es.tell(xs,c);X.extend(xs);Y.extend(y);sel.append(ids)
   print(it,round(time.time()-t,1),c.argmin(),round(c.min(),1),y[c.argmin()].mean(0).round(2),flush=True)
   np.savez('extra',xs=X,ys=Y,ids=sel)
