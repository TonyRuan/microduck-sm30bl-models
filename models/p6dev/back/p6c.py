from pathlib import Path
import numpy as np,sys,time,copy
import lean as r
from lean import B,P,mj,RAD,LIMIT,fast,fwd
from multiprocessing import Pool
def init(xml=None,seed='k0.npy'):
 global m,d,ref,s0,buf
 r.init(source=xml)
 m=r.m;d=r.d;ref=r.u0/RAD;s0=np.load(seed);buf=np.empty((20,8))
 if s0.ndim==1:s0=r.path(s0)[10::11]/RAD
def create(x):
 a=ref.copy()
 b=s0.copy()
 w=x.reshape(-1,15)
 b+=w[:5]*[2,2.5,6,5,6,4,6,1.4,1,0,2,2.5,6,5,6]
 b=np.clip(b,[-8,-7,-47,-77,-50,-47,-42,-4,-3,.8,-7,-7,-58,-38,-59],[7,9,59,38,60,-4,45,4,4,2,7,6,47,76,47])
 b[:,9]=1.6
 b[0,6]=max(b[0,6],-31.)
 p=np.vstack([np.linspace(a,c,12)[1:]for a,c in zip(np.vstack([ref,b]),b)])
 c=(b[-1]+ref)/2+w[5]*[4,4,18,14,16,14,15,3,2,0,4,4,18,14,16]
 c=np.clip(c,m.jnt_range[1:,0]/RAD+3,m.jnt_range[1:,1]/RAD-3)
 c[9]=1.8;c[0]=min(c[0],4);c[10]=max(c[10],-4)
 return np.ascontiguousarray(np.vstack((p,np.linspace(b[-1],c,13)[1:],np.linspace(c,ref,14)[1:],np.tile(ref,(20,1))))*RAD)
def clearance(xp,xr,q):
 R=np.transpose(xr[:,0],axes=(0,2,1))
 rot=R[:,None]@xr[:,1:]
 xyz=np.einsum('nij,nkj->nki',R,xp[:,1:]-xp[:,:1])*1000+[0,0,180]
 # node 5,15 ankle plugs, CAD coords
 pos=xyz+np.einsum('nkij,kj->nki',rot,[[9,-18.4,-53.05],[9,18.4,-53.05]])
 h=abs(rot)@np.array([13.5,8.,7.])
 dist=np.maximum(np.maximum(abs(pos[:,:,1])-h[:,:,1]-25.5,126-pos[:,:,2]-h[:,:,2]),-115-pos[:,:,0]-h[:,:,0])
 return np.min(dist),np.maximum(0,1-dist).sum()
def trial(x,detail=False):
 h=copy.copy(d);p=create(x);n=len(p)
 Q=np.empty((n,15));xp=np.empty((n,3,3));xr=np.empty((n,3,3,3));U=np.empty((n,3));T=np.empty((n,20,8))
 for i,u in enumerate(p):
  fast(m,h,u,T[i]);U[i]=fwd(h.qpos[3:7])
  Q[i]=h.qpos[7:]
  xp[i]=h.xpos[[1,5,15]];xr[i]=h.xmat[[1,5,15]].reshape(3,3,3)
  if i==51 and U[i,0]>.1 and not detail:return [150+U[i,0]*50,1,0,0,0,0,0]
 Q/=RAD
 gap,accum=clearance(xp,xr,Q)
 yaw=max(0,-8.0-Q[:,7].min(),Q[:,7].max()-6.5)
 over=T[:,:,1].max()/RAD
 hit=T[:,:,5].max()
 z=U[-1]
 err=np.linalg.norm(z-[-.931,0,.365])
 incentive=2*max(0,gap*-1+1)+.12*accum+3*yaw
 v=T[:,:,6].max()
 incentive+=.65*max(0,Q[:,0].max()-8.,-Q[:,10].min()-8.)+1.15*max(0,-Q[:,6].min()-52)
 objective=90*err+max(0,U[54,0]+.55)*18+incentive+over*37+hit*.022+1.8*max(0,v-7.6)+np.max(T[:,:,0])*.010+.024*np.max(np.convolve(T[:,:,5].ravel(),np.ones(5)/5,'valid'))
 if detail:print('up',U[54].round(2),z.round(3),'yaw',Q[:,7].min(),Q[:,7].max(),'ω',v,'5ms',np.max(np.convolve(T[:,:,5].ravel(),np.ones(5)/5,'valid')))
 return [float(v) for v in [objective,err,gap,over,hit,v,accum,yaw]]
if __name__=='__main__':
 import cma
 tag=sys.argv[1];args=(None if sys.argv[5]=='-' else sys.argv[5],sys.argv[6]);init(*args)
 cfg={'seed':int(sys.argv[2]),'popsize':15,'verbose':-9}
 x0=np.zeros(90) if len(sys.argv)<8 else np.load(sys.argv[7])
 print('init',trial(x0,True),flush=True)
 es=cma.CMAEvolutionStrategy(x0,float(sys.argv[3]),cfg)
 best=999;t=time.time()
 with Pool(3,initializer=init,initargs=args) as pool:
  for g in range(int(sys.argv[4])):
   X=es.ask();Y=pool.map(trial,X,chunksize=1);es.tell(X,[y[0] for y in Y]);i=np.argmin([y[0] for y in Y])
   if Y[i][0]<best:
    best=Y[i][0];np.save(tag,X[i]);np.save(tag+'_path',create(X[i]));print(g,round(time.time()-t,1),np.round(Y[i],3),flush=True)
