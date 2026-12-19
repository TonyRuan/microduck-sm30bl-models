from assemble import *
C=assembly()
S=C['swing']
b=np.stack([np.interp(np.arange(len(S)),[63,70,76,83,91,100],a)for a in np.eye(6)[1:-1]],axis=1)
def soft(u,x):
 v=u.copy();ids=[2,3,4,5,6,12,13,14];v[:,ids]+=b[:len(u)]@x.reshape(4,8)*np.array([3,3,2,7,8,3,3,2])*RAD
 return v
J=[dict(case=k) for k in ('fb','fr','right','left','fl')]+[x for x in dev(['holdout'])if x['case']not in ('ff','prone','back')]
def init():
 global starts
 starts={}
def evalbatch(pair):
 i,us=pair;a=J[i];k=a['case']
 if i not in starts:
  m,p,d=setupjob(a);step(m,p,d,np.vstack([C[k],S[:64]]));starts[i]=d
 m,p=plant(a);vals=[]
 for u in us:
  w=copy.copy(starts[i]);z,t,_=step(m,p,w,u[64:107]);g=gravity(t)
  head=max(np.convolve(z[:,6],np.ones(5)*.2,'valid'))
  body=max(np.convolve(z[:,4:8].sum(1),np.ones(5)*.2,'valid'))
  extra=z[:,:4].max();speed=max(z[:,8]);slew=np.maximum(0.,abs(np.diff(u[62:],axis=0))/RAD-7.5)
  cost=head+.12*body+extra*65+8*max(0,speed-8.)+np.square(slew).sum()*.52+max(0.,g[-1,0]+.92)*550+abs(g[-1,1])*115+np.linalg.norm(t[-1,22:])*5
  vals.append([cost,head,body,extra,speed,g[-1,0]])
 return vals
if __name__=='__main__':
 import cma
 es=cma.CMAEvolutionStrategy(np.zeros(32),.75,dict(seed=24611,popsize=9,verbose=-9))
 with Pool(4,initializer=init)as pool:
  X=[];Y=[];rng=np.random.default_rng(386)
  for it in range(19):
   xs=es.ask()
   if it==0:xs[0]=np.zeros(32)
   us=[soft(S,x)for x in xs]
   ids=[it%5,(it+1)%5,(it+2)%5,rng.choice([5,7,8,11,12,13,14,21,23,24])]
   y=np.array(pool.map(evalbatch,[(i,us)for i in ids])).transpose(1,0,2)
   l=y[:,:,0].mean(1)+.33*y[:,:,0].max(1)
   es.tell(xs,l);X.extend(xs);Y.extend(y)
   print(it,round(l.min(),1),y[l.argmin()].mean(0).round(2),flush=True)
   np.savez('soft',xs=X,ys=Y,mean=es.mean)
