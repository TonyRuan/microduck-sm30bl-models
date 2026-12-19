"""Estimate effective torque cap, command delay, contact friction and battery mass from past 50 Hz states.
No use of the test case, true model, contact forces, future state or true lag.
"""
from planner import *
from functools import lru_cache
@lru_cache(None)
def replica():
 m=load()
 return m,mj.MjData(m)
def setmass(m,g):
 # Update the nominal torso spatial inertia in CAD body coordinates.
 parts=parts_cached()
 base=parts[0];c=parts[1];I=parts[2]
 delta=(g-235)*.001
 pt=np.array([-.0655,0.,-.010])
 r=c-pt
 new=I+delta*parts[3]+base*delta/(base+delta)*((r@r)*np.eye(3)-np.outer(r,r))
 eigen,V=np.linalg.eigh(new)
 if np.linalg.det(V)<0:V[:,2]*=-1
 m.body_mass[1]=base+delta;m.body_ipos[1]=(c*base+pt*delta)/(base+delta)
 m.body_inertia[1]=eigen;mj.mju_mat2Quat(m.body_iquat[1],V.ravel())
@lru_cache(None)
def parts_cached():
 m=load();r=np.empty(9);mj.mju_quat2Mat(r,m.body_iquat[1]);r=r.reshape((3,3))
 b=next(x for x in read(D/'simulation/balance.mass.json')if x['key']=='battery')
 return m.body_mass[1],m.body_ipos[1].copy(),r@np.diag(m.body_inertia[1])@r.T,np.array(b['unit_inertia_m2'])
def estimate(qs,vs,prep,U):
 m,h=replica();buf=np.empty((20,8))
 def residual(params,n):
  lag,k,mu,g=params;setmass(m,g)
  m.geom_friction[m.geom_contype>0,0]=mu
  pred=np.empty((n,21))
  for j in range(n):
   mj.mj_resetData(m,h);h.qpos[:]=qs[j];h.qvel[:]=vs[j];h.ctrl[:]=U[j-1]if j else prep
   fast(m,h,U[j],buf,int(lag),LIMIT*k)
   pred[j]=h.qvel-vs[j+1]
   pred[j,:3]*=8.
  return pred.ravel()
 opts=[]
 for lag in range(0,9):
  for rate in [.90,.98]:
   z=np.array([lag,rate,.75,235.]);v=residual(z,2);opts.append((v@v,z))
 x=min(opts,key=lambda a:a[0])[1]
 n=len(vs)-1;err=residual(x,n);score=err@err
 for dz in [(.001,.004,1.),(.0002,.001,.4),(.00008,.0005,.2),(.00005,.0001,.1)]:
  J=np.array([(residual(x+b*e,n)-err)/b for e,b in zip(np.eye(4)[1:],dz)]).T
  step=np.linalg.lstsq(J,err,rcond=.000001)[0]
  for t in [1.,.35]:
   y=x.copy();y[1:]=np.clip(x[1:]-t*step,[.82,.5,190.],[1.,1.05,305.]);res=residual(y,n)
   if res@res<score:
    x=y;err=res;score=res@res;break
 return x,score
class Calibrated:
 def __init__(self,kind):
  self.kind=kind;self.U=reference(kind)[0];self.stage='calibration'
 def reset(self,d):
  self.i=0;self.q=[];self.v=[];self.prev=d.ctrl.copy();self.done=False;self.failed=False;self.log={}
 def act(self,d):
  if self.i<=5:
   self.q.append(d.qpos.copy());self.v.append(d.qvel.copy())
  if self.i==5:
   x,score=estimate(self.q,self.v,self.prev,self.U)
   lag,ratio,mu,g=x;lag=int(lag);cap=ratio*LIMIT
   m=load('balance',int(round(g)));m.geom_friction[m.geom_contype>0,0]=mu
   state=mj.MjData(m);state.qpos[:]=self.q[-1];state.qvel[:]=self.v[-1];state.ctrl[:]=self.U[4];mj.mj_forward(m,state)
   v=self.U[5:];pred=assess(m,state,v,lag,cap)
   desc='base'
   if not pred['stable']:
    for j in range(2):
     cand=propose(m,state,self.kind,seed=161+j,lag=lag,cap=cap,offset=5,L=6-j)
     if cand is None:continue
     r=assess(m,state,cand,lag,cap)
     if r['stable']:v=cand;pred=r;desc='adapted';break
   self.log=dict(estimate=x,loss=score,mode=desc,forecast=pred)
   self.U=np.vstack((self.U[:5],v))
   self.failed=not pred['stable']
  if self.failed or self.i>=len(self.U):self.done=True;return self.prev.copy() if self.failed else self.U[-1].copy()
  u=self.U[self.i];self.i+=1;return u.copy()
