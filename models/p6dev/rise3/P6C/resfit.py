"""Finite search over smooth unloading windows and neck offsets after a stalled press."""
from retryfit import *
def unload(x,b,n,offset):
 t=np.arange(1,n+1)[:,None]/n;s=t*t*(3-2*t)
 u=x[None,:]*(1-s)+b[None,:]*s
 u[:,5:7]+=np.sin(t*np.pi)*offset*RAD*np.array([1.,-.7])
 return u
pairs=[(n,b)for n in (7,10,14,18,22)for b in (0.,-6.,6.)]
def compute(a):
 s,z,q,pi,m,p,d=devrun(a,116);res=[]
 for n,b in pairs:
  w=copy.copy(d)
  u=unload(w.qpos[7:],pi.base,n,b)
  miss=max(0,a['drop_at']+a['miss']-116);u[:miss]=w.ctrl.copy()
  z,v,q=step(m,p,w,np.vstack([u,np.tile(pi.base,(40-n,1))]))
  g=gravity(v);head=peak(z[:,6]);st=z[:,:4].max();spd=z[:,8].max()
  loss=head+.6*max(0,head-80)+15*st+5*max(0,spd-7.65)+450*abs(g[-1,0]+.935)+max(0.,np.abs(np.diff(u,axis=0)).max()/RAD-6.)*2
  res.append([loss,head,st,spd,g[-1,0]])
 return res
def fit():
 rng=np.random.default_rng(877382)
 A=[dict(case=k,drop_at=t,miss=n,lag=int(rng.integers(1,5)),g=int(rng.integers(230,241)),mu=rng.uniform(.66,.84),ratio=rng.uniform(.95,1.),pitch=rng.uniform(-2,2),roll=rng.uniform(-1.5,1.5))for k in ('ff','prone') for t,n in [(108,8),(109,8),(110,6),(110,8),(111,5),(111,7),(112,7),(112,5)]]
 with Pool(2)as p:r=np.array(p.map(compute,A))
 for (n,b),s in zip(pairs,r.transpose(1,0,2)):print(n,b,round(np.mean(s[:,0])+.25*np.max(s[:,0]),1),s.mean(0).round(2),s.max(0).round(2))
 np.savez('resfit.npz',values=r,params=pairs)
if __name__=='__main__':fit()
