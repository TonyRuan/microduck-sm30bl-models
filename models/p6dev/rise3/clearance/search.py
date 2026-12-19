from study import *
joints=[0,1,2,3,4,5,6,10,11,12,13,14]
B=np.stack([np.interp(np.arange(len(U['swing'])),[50,55,61,68],v)for v in np.eye(4)[1:3]],1)
w=np.array([1.6,2.3,4,3.,3.,2.,3.,1.5,2.,3.,3.,2.])
X=np.zeros([2,len(w)]);X[:,2]=-2;X[:,1]=-.8
def alter(x):
 u=U['swing'].copy()
 u[:,joints]+=(B@x.reshape(2,-1))*w*RAD
 return u
def runone(args):
 k,xs=args
 m,p=plant(A[k]);dd=init(k,51);res=[]
 for x in xs:
  u=alter(x);d=copy.copy(dd)
  z,t,q=step(m,p,d,u[51:104],True)
  g=gravity(t)
  h=q[:,8].max()/RAD;y=q[:,7].max()/RAD;pitch=q[:,9].max()/RAD
  g0=g[-1,0];g1=g[-1,1];speed=z[:,8].max();head=max(np.convolve(z[:,6],np.ones(5)*.2,'valid'));stop=z[:,:4].max()
  err=np.sum((np.maximum(abs(np.diff(u[50:69],axis=0))/RAD-8,0))**2)
  penalty=20*max(0,h-12.3)+13*max(0,y-8)+3*max(0,pitch-43)+10*max(0,speed-8)+7*stop+.025*err
  loss=penalty+220*max(0,g0+.91)+55*abs(g1)+.10*head+.3*np.linalg.norm(x)+.6*np.linalg.norm(t[-1,22:])
  res.append([loss,h,y,pitch,speed,head,stop,g0,g1])
 return np.asarray(res)
if __name__=='__main__':
 import cma
 es=cma.CMAEvolutionStrategy(X.ravel(),.8,dict(seed=970,popsize=9,verbose=-9))
 with Pool(2)as p:
  hist=[];rng=np.random.default_rng(824)
  for i in range(32):
   xs=es.ask()
   if i==0:xs[0]=X.ravel()
   sel=['fb1','fl0',rng.choice(cases[3:7]),rng.choice(['fb3','fl2','left6','fb6'])]
   ys=np.array(p.map(runone,[(k,xs)for k in sel])).transpose(1,0,2)
   loss=ys[:,:,0].mean(axis=1)+.4*ys[:,:,0].max(axis=1)
   j=loss.argmin();print(i,loss[j].round(1),ys[j].mean(0).round(2),ys[j,:,1].round(2),flush=True)
   es.tell(xs,loss)
   hist.extend(xs);np.save('xs.npy',hist)
