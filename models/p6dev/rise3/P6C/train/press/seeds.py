from pathlib import Path
import sys
here=Path(__file__).resolve().parent
k=next(p for p in here.parents if (p/'P6'/'probe'/'seat.py').exists())
sys.path[:0]=[str(here),str(k/'train'),str(k)]
from engine import *
from base import Controller,U
jobs=[dict(case=k,tag=k) for k in POSES]+gen(61720317,8)+dev()
def getinit(idx):
 a=jobs[idx];m,p,d=setupjob(a);c=Controller(m,d);n=c.info['turn_start']
 step(m,p,d,c.u)
 c.i=n;u,phase=c.act(d)
 if phase=='turn':
  step(m,p,d,c.u[n:]);c.i=len(c.u);u,phase=c.act(d)
 if phase!='front':return None
 return m,p,d
st=mj.mjtState.mjSTATE_INTEGRATION
def rec(idx):
 inp=getinit(idx)
 if inp is None:return None
 m,p,d=inp;v=np.empty(mj.mj_stateSize(m,st));mj.mj_getState(m,d,v,st)
 z,t,q=step(m,p,d,np.vstack([U['rise'],np.tile(m.key_ctrl[0],(40,1))]))
 return v,z,t
def loadinit(idx):
 a=jobs[idx];m,p=plant(a);d=mj.MjData(m);mj.mj_setState(m,d,np.load(here/'init'/f'{idx}.npz')['v'],st);return m,p,d
def loadtrace(idx):
 f=np.load(here/'init'/f'{idx}.npz')
 return f['z'],f['t']
if __name__=='__main__':
 print('rise',U['rise'].shape,U['rise'][::10,2:7]/RAD)
 m,p,d=setupjob(jobs[0]);print([(m.actuator(i).name,m.actuator_ctrlrange[i]/RAD)for i in range(15)])
 (here/'init').mkdir(exist_ok=True)
 with Pool(3)as pool:
  for i,arr in enumerate(pool.imap(rec,range(len(jobs)))):
   if arr is not None:np.savez(here/'init'/f'{i}.npz',v=arr[0],z=arr[1],t=arr[2])
   if i%20==0:print(i)
