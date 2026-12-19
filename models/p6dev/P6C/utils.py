import numpy as np,sys,json,pathlib
sys.path.insert(0,str(pathlib.Path(__file__).resolve().parent/'train'))
from engine import *
from base import U,routes
def scenarios(seed=61720317,n=8):
 return gen(seed,n)
def nom():return [dict(case=k,tag=k)for k in POSES]
def toturn(a,bank=U):
 k=a['case'];m,p,d=setupjob(a);z,s,q=step(m,p,d,bank[k]);return m,p,d
def swing(k,d):
 if k=='back':
  code=int(np.searchsorted([.164,.25,.325,.343],-fwd(d.qpos[3:7])[2]))
  return U['profiles'][code]
 return U['swing']
def rolling(a):return a['case'] not in ['ff','prone']
def logpos(v):return ' '.join('%3d'%round(a) for a in v)
def peak(z):return np.convolve(z,np.full(5,.2),'valid').max()
