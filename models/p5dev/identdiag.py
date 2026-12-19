import sys
sys.path.insert(0,'.')
from calibrate import *
from generalize import jobs
from evaluate import model
z=next(x for x in jobs()if x['tag']=='back0_blind')
k=z['ratio'];g=z['g'];l=z['lag'];mu=z['mu']
m=model(g,mu);d=setup(m,z['case'],z['pitch'],z['roll']);buf=np.empty((20,8));u0=d.ctrl.copy()
for _ in range(round(z['wait']*50)):fast(m,d,u0,buf,l,k*LIMIT)
qs=[];vs=[]
U=reference('back')[0]
for i in range(6):
 qs.append(d.qpos.copy());vs.append(d.qvel.copy());fast(m,d,U[i],buf,l,k*LIMIT)
t=load();h=mj.MjData(t)
def resid(t,k,mu,g):
 h=mj.MjData(t);t.geom_friction[t.geom_contype>0,0]=mu
 if g:setmass(t,g)
 a=[]
 for j in range(5):
  mj.mj_resetData(t,h);h.qpos[:]=qs[j];h.qvel[:]=vs[j];h.ctrl[:]=U[j-1]if j else u0
  fast(t,h,U[j],buf,l,LIMIT*k)
  a.append(np.linalg.norm(h.qvel-vs[j+1]))
 return np.round(a,7)
print('matched',resid(m,k,mu,None));print('nom',resid(t,k,mu,None));print('changed',resid(t,k,mu,g));print('off',resid(t,k+.02,mu,g))
print('true',k,g,mu);print(estimate(qs,vs,u0,U))
