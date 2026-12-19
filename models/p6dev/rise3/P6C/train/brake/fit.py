from pulse import *
def make(x):
  pr=np.stack([np.interp(np.arange(65),[0,4,9,15,22,30,39,50],v)for v in np.eye(8)[1:-1]],1)
  return pr@x.reshape(6,5)*np.array([3.,4.,4.,3.,3.])
def test(cache,x,hold=60):
  m,p,d,b=cache;e=copy.copy(d);c=copy.copy(b);g=[];speeds=[];acts=[];a=make(x);peak=0
  for j in range(hold):
   i=j+90;u=c.step(e,i,U['rise'][i] if i<140 else m.key_ctrl[0])
   vv=shift(u,a[j])if j<50 else u;acts.append(vv)
   z,_,_=step(m,p,e,vv);g.append(fwd(e.qpos[3:7])[0]);speeds.append(e.qvel[4]);peak=max(peak,z[:,8].max())
   if g[-1]>.62 or g[-1]<-.35:break
  g=np.array(g);w=np.array(speeds)
  err=abs(g[-1]-.21)
  cost=110*err+25*np.mean(abs(g[-16:]-.21))+7*np.abs(w[-4:]).mean()+.3*np.linalg.norm(x)+10*max(0,peak-7.2)+.4*np.maximum(0,abs(np.diff(acts,axis=0))/RAD-6).sum()+1.4*(hold-len(g))
  return [cost,g[-1],w[-1],peak]
def optimize(tag):
 import cma
 cache=load(tag);init=np.zeros((6,5));init[:3,2]=-1.
 es=cma.CMAEvolutionStrategy(init.ravel(),.77,dict(popsize=9,seed=469,verbose=-9))
 allx=[];ally=[]
 for k in range(19):
  xs=es.ask();ys=np.array([test(cache,x,50)for x in xs]);es.tell(xs,ys[:,0]);allx.extend(xs);ally.extend(ys)
  print(tag,k,ys[ys[:,0].argmin()].round(2),flush=True)
  np.savez(tag,x=allx,y=ally)
if __name__=='__main__':
 with Pool(3)as p:p.map(optimize,['back0','fl3','fr1'])
