"""Multi-start descent of head shock at first impact. P6R train folder and module root required in PYTHONPATH."""
import sys
from pathlib import Path
home=Path(__file__).resolve().parent
for base in home.parents:
 if (base/'train'/'engine.py').exists() and (base/'P6').exists():
  sys.path[:0]=[str(base/'train'),str(base)]
  break
from engine import *
with np.load(R.parent/'data/control.npz') as f:
 U={k:f[k]for k in f}
J=dev()+gen(61720317,8)+[dict(case=k)for k in POSES]
from pathlib import Path
from functools import lru_cache
import os
keys=['fr','fl','fb']
targets={'fr':[.72,.62,-.33],'fl':[.58,-.73,-.33],'fb':[.92,-.28,-.25]}
indices=[5,6,7,8,9,0,1,2,3,10,11,12,13]
width=np.array([8,10,2.8,3.0,2.0,2.5,2.5,4,4,2.5,2.5,4,4])
times=np.array([5,10,14,17,20,23,30])
B=np.stack([np.interp(np.arange(100),times,v)for v in np.eye(len(times))[1:-1]],axis=1)
def actions(k,x):
 u=U[k][:100].copy()
 u[:,indices]+=B@x.reshape(len(times)-2,len(indices))*RAD*width
 l,h=cached(235).actuator_ctrlrange.T
 u=np.clip(u,l,h)
 for i in range(6,35):u[i]=u[i-1]+np.clip(u[i]-u[i-1],-7.55*RAD,7.55*RAD)
 return u
@lru_cache(None)
def data(k):return [a for a in J if a['case']==k]
@lru_cache(None)
def initial(k,i):
 a=data(k)[i];m,p,d=setupjob(a);step(m,p,d,U[k][:6]);return d
def run(k,i,u,end=36,full=False):
 d=copy.copy(initial(k,i));m,p=plant(data(k)[i]);z,t,q=step(m,p,d,u[6:end],True)
 g=gravity(t)[-1]
 tok=np.linalg.norm(g-targets[k])
 head=max(np.convolve(z[:,6],np.ones(5)*.2,'valid'))
 body=max(np.convolve(z[:,4:8].sum(1),np.ones(5)*.2,'valid'))
 speed=z[:,8].max();peak=z[:,:4].max()
 Q=q[:,7:]/RAD;over=max(-7.7-Q[:,8].min(),Q[:,8].max()-10.6,-9.65-Q[:,7].min(),Q[:,7].max()-7.65)
 win=min(130,18.*peak)+max(0,speed-13.)*8+min(130,75*max(0,over))
 budget=head+.10*body+.20*max(0,body-270)+win+330*max(0,tok-(.19 if k=='fl' else .04))+50*tok
 return [budget,head,body,peak,speed,tok,over,*g]
def work(job):
 k,i,us=job;return [run(k,i,u) for u in us]
def train(k,gen_count=48):
 import cma
 n=(len(times)-2)*len(indices);es=cma.CMAEvolutionStrategy(np.zeros(n),.89,dict(seed=34877,popsize=12,verbose=-9))
 history=[];t=time.time();rng=np.random.default_rng(311)
 for epoch in range(gen_count):
  x=es.ask()
  if epoch==0:x[0]=np.zeros(n)
  u=[actions(k,v)for v in x]
  ids=[rng.integers(0,15),rng.integers(15,23),23 if epoch%2==0 else rng.integers(0,23)]
  y=np.array([work((k,i,u))for i in ids]).transpose(1,0,2)
  c=y[:,:,0].mean(1)+.52*y[:,:,0].max(1)+np.linalg.norm(x,axis=1)*.6
  if epoch%2==0:print(k,epoch,round(time.time()-t,2),round(es.sigma,2),np.round(c.min(),1),np.round(y[c.argmin()].mean(0),2),flush=True)
  es.tell(x,c)
  history.extend(list(zip(x,c,y,[ids]*len(x))))
  X,C,Y,I=map(np.array,zip(*history));np.savez(k+'_train',x=X,c=C,y=Y,ids=I)


def reassemble(plus=True):
 bank={}
 for k,idx in [('fr',580),('fl',555),('fb',404)]:
  x=np.load(home/(k+'_train.npz'))['x'][idx]
  bank[k]=actions(k,x)
 u=bank['fr']
 f=np.arange(100)
 u[:,7]+=RAD*np.interp(f,[8,12,17,20],[0,.7,.7,0])
 a=np.interp(f,[17,22,25,30],[0,1,1,0])
 u[:,10]-=a*RAD*9
 u[:,11]-=.5*a*RAD*5
 for i in range(6,35):
  u[i]=u[i-1]+np.clip(u[i]-u[i-1],-7.55*RAD,7.55*RAD)
 u[:,0]+=RAD*1.*np.interp(f,[12,15,20,24],[0,1,1,0])
 if plus:
  b=np.interp(f,[19,22,26,31],[0,1,1,0])
  u[:,10:14]+=np.outer(b,np.array([-4,0,0,0])*RAD)
  for i in range(19,34):
   u[i]=u[i-1]+np.clip(u[i]-u[i-1],-7.55*RAD,7.55*RAD)
 return bank
if __name__=='__main__':
 if len(sys.argv)>=3 and sys.argv[1] in keys:
  train(sys.argv[1],int(sys.argv[2]))
 else:
  source=Path(sys.argv[1])if len(sys.argv)>1 else R.parent/'data/landing.npz'
  with np.load(source)as z:
   for plus in (True,False):
    a=reassemble(plus)
    e=max(np.max(abs(z[k]-a[k]))for k in keys)
    if e<1e-12:print('Reconstructed OK, plus =',plus,'max abs diff',e);break
   else:raise ValueError("Deployment does not equal selected commands")
