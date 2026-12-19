from search import *
def one(args):
 k,xs=args
 m,p=plant(A[k]);dd=init(k,51);res=[]
 for x in xs:
  u=alter(x);d=copy.copy(dd)
  z,t,q=step(m,p,d,u[51:76],True)
  g=gravity(t)
  h=q[:,8].max()/RAD;y=q[:,7].max()/RAD;pitch=q[:,9].max()/RAD
  g0=g[-1,0];g1=g[-1,1];g2=g[-1,2];speed=z[:,8].max();head=max(np.convolve(z[:,6],np.ones(5)*.2,'valid'));stop=z[:,:4].max()
  err=np.sum((np.maximum(abs(np.diff(u[50:69],axis=0))/RAD-8,0))**2)
  penalty=12*max(0,h-12.5)+11*max(0,y-8)+2*max(0,pitch-43)+9*max(0,speed-8)+7*stop+.12*err
  loss=penalty+65*abs(g0+.54)+90*abs(g2-.51)+10*abs(g[-4,2]-.42)+.05*head+.45*np.linalg.norm(x)
  res.append([loss,h,y,pitch,speed,head,stop,g0,g1,g2])
 return np.asarray(res)
if __name__=='__main__':
 import cma
 es=cma.CMAEvolutionStrategy(X.ravel(),1.,dict(seed=344,popsize=10,verbose=-9))
 with Pool(2)as p:
  hist=[];rng=np.random.default_rng(43)
  for i in range(40):
   xs=es.ask()
   if i==0:xs[0]=X.ravel()
   sel=['fb1','fl0',rng.choice(cases[3:7]),rng.choice(['fb3','fl2','left6','fb6'])]
   ys=np.array(p.map(one,[(k,xs)for k in sel])).transpose(1,0,2)
   loss=ys[:,:,0].mean(axis=1)+.4*ys[:,:,0].max(axis=1)
   j=loss.argmin();print(i,loss[j].round(1),ys[j].mean(0).round(2),ys[j,:,1].round(2),flush=True)
   es.tell(xs,loss)
   hist.extend(xs);np.save('xb.npy',hist)
