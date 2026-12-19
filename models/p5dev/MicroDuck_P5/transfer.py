"""Privileged shooting with forward predictions. No edits to the live state."""
from fast import *
from track import *
from identify import begin, source
import copy
from multiprocessing import Pool
from functools import lru_cache
@lru_cache(None)
def reference(case):
 m=load();d=begin(m,case);U=list(source(case))
 while len(U)>50 and np.max(abs(U[-4]-m.key_ctrl[0]))<1.e-8:U.pop()
 U.extend([m.key_ctrl[0].copy()]*28)
 Q=[observe(d)];R=[]
 for u in U:
  b=np.empty((20,8));fast(m,d,np.ascontiguousarray(u),b);Q.append(observe(d));R.append(b)
 return np.stack(U),np.stack(Q),np.stack(R)
scale=np.r_[.008,np.full(3,.065),np.full(15,.18),np.full(3,.14),np.full(3,.75),np.full(15,2.8)]
def propose(m,d,case,seed=301,beam=4,tries=9,L=6,lag=0,cap=LIMIT,offset=0):
 rng=np.random.default_rng(seed);U,X,R=reference(case);U,X,R=U[offset:],X[offset:],R[offset:]
 # Scratch state for every candidate. Sample correlated left/right motions.
 scratch=mj.MjData(m);buf=np.empty((L,20,8));old=[(0.,d,[])]
 lo,hi=m.actuator_ctrlrange.T
 L0=L
 for i in range(0,len(U),L0):
  L=min(len(U)-i,L0);score=[];seen=[]
  for n,(s0,state,moves)in enumerate(old):
   w=rng.normal(size=(tries,15))
   w[:,12:15]=-.9*w[:,2:5]+.23*w[:,12:15];w[:,11]=w[:,1]+.18*w[:,11]
   w*=np.array([.3,.53,1,1,1,1,1,.16,.14,0,.3,.53,1,1,1])
   w*=rng.choice([.7,1.5,3.7,6],size=(tries,1))*RAD
   w[0]=0.
   if len(moves):w[1]=.6*(moves[-1][-1]-U[i-1])
   candidates=np.clip(U[i:i+L]+w[:,None,:],lo,hi)
   for j,ctrl in enumerate(candidates):
    mj.mj_copyData(scratch,m,state)
    for l,u in enumerate(ctrl):fast(m,scratch,u,buf[l],lag,cap)
    obs=observe(scratch);diff=(obs-X[i+L])/scale
    if np.linalg.norm(diff[:4])>18:continue
    err=diff@diff;sub=buf[:L];bad=max(0.,sub[:,:,1].max()/RAD-max(.01,R[i:i+L,:,1].max()/RAD))
    cost=err+.28*s0+bad*8+max(0.,sub[:,:,5].max()-R[i:i+L,:,5].max()-10.)*.024+max(0.,sub[:,:,6].max()-7.65)**2+.018*np.square(w[j]/RAD).sum()+.002*sub[:,:,2].sum()
    if len(score)==beam and cost>=score[-1][0]:continue
    if any(np.linalg.norm(q-diff)<.02 for q in seen):continue
    seen.append(diff);score.append((cost,copy.copy(scratch),moves+[ctrl.copy()]))
    score.sort(key=lambda a:a[0]);score=score[:beam]
  if not score:return None
  old=score
 return np.vstack(old[0][-1])
def example(src):
 from evaluate import model
 c,job=src;g=job.get('g',235);mu=job.get('mu',.75);lag=job.get('lag',0);cap=LIMIT*job.get('ratio',1)
 m=model(g,mu);d=setup(m,c,job.get('pitch',0),job.get('roll',0));buf=np.empty((20,8));u0=d.ctrl.copy()
 for i in range(round(job.get('wait',2)*50)):fast(m,d,u0,buf,lag,cap)
 path=propose(m,d,c,lag=lag,cap=cap)
 if path is None:return c,job,'no path'
 stats=[]
 for u in [*path,*([m.key_ctrl[0].copy()]*94)]:fast(m,d,u,buf,lag,cap);stats.append(buf.copy())
 z=np.vstack(stats);err,h,v,w=metrics(m,d)
 return (c,job,round(err,3),round(h,3),round(v,3),round(w,3),round(float(z[:,1].max()/RAD),3),round(float(z[:,2].sum())),round(float(z[:,5].max())))
if __name__=='__main__':
 jobs=[(c,job)for job in [dict(wait=2.2),dict(pitch=2),dict(mu=.6),dict(g=230),dict(g=300),dict(lag=3),dict(ratio=.91)] for c in ('prone','ff')]
 with Pool(4)as pool:
  for x in pool.imap(example,jobs):print(x,flush=True)
