import p6d as p
import numpy as np,sys,copy
p.init('../P6/simulation/balance.xml')
x=np.load(sys.argv[1]);t0=35
for u in x[:t0]:p.fast(p.m,p.d,u,p.buf)
best=1000
for i in range(2,11):
 for delta in [0,-1,1]:
  y=x.copy();y[35:51,0]-=np.interp(np.arange(35,51),[35,42+delta,46+delta,50],[0,i,i,0])*p.RAD
  h=copy.copy(p.d);Q=[];T=[]
  for u in y[t0:]:
   p.fast(p.m,h,u,p.buf);Q.append(h.qpos[7:].copy()/p.RAD);T.append(p.buf.copy())
  Q=np.array(Q);T=np.array(T);z=p.fwd(h.qpos[3:7]);err=np.linalg.norm(z-[-.938,0,.347])
  hit=T[:,:,5].max();peak=np.max(np.convolve(T[:,:,5].ravel(),np.ones(5)/5,'valid'));v=T[:,:,6].max()
  d=max(max(np.minimum(Q[:,0]-1.,Q[:,1]-14.)),max(np.minimum(-Q[:,0]-2.,Q[:,1]-17.5)),max(Q[:,0]+Q[:,1]*.6-16.))
  cost=err*115+max(0,d+.1)*3+max(0,v-7.59)*7+T[:,:,1].max()/p.RAD*87+hit*.014+peak*.042
  if cost<best:
   best=cost;print(i,delta,np.round([cost,d,v,err,peak,hit,T[:,:,1].max()/p.RAD],3),flush=True)
   np.save('e0',y)
