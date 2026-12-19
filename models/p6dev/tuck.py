from pathlib import Path
import sys
here=Path(__file__).resolve().parent
pkg=here.parent/'p5dev/MicroDuck_P5'
sys.path.insert(0,str(pkg))
sys.path.insert(0,str(pkg.parent/'front'))
from press import *
from core import setup,metrics
from multiprocessing import Pool
import copy
D=here
def init():
 global seeds
 seeds={}
 for c in ('prone','ff'):
  T=np.load(pkg/'verified'/(c+'.npz'))['ctrl']
  d=setup(m,c)
  t=148 if c=='prone' else 134
  step(d,T[:t])
  seeds[c]=(d,T[t:t+85].copy(),t)
def clip(x):
 u=x.copy()
 k=6.8*RAD
 for i in range(1,len(u)):u[i]=u[i-1]+np.clip(u[i]-u[i-1],-k,k)
 return u
def candidate(x):
 c,s,n,b,h=x
 d,base,lead=seeds[c];off=(lead-100)
 u=base.copy()
 a=s-off
 p=np.arange(len(u));r=max(5.,abs(h)/6.5,abs(b)/6.5)
 z=np.interp(p,[a,a+r,a+r+n,a+2*r+n],[0.,1.,1.,0.])
 u[:,5]+=z*b*RAD;u[:,6]+=z*h*RAD
 u[:,5:7]=np.clip(u[:,5:7],-53.95*RAD,[15*RAD,53.95*RAD])
 return clip(u)
def score(c,U):
 d,base,lead=seeds[c];w=copy.copy(d)
 z,t=step(w,U,True)
 err,h,v,r=metrics(m,w)
 ok=bool(err<.0872 and abs(h-m.key_qpos[0,2])<.012 and v<.06 and r<.45)
 drift=err+abs(h-.203)*5+v*.3+r*.1
 neck=abs(t[:,48]);ang=t[:,12]/RAD
 stall=np.sum(neck>.98066)
 cost=18*min(2,drift)+z[12]*2+z[10]*.011+z[0]*6+.01*stall+.17*max(0,-ang.min()-51)+.004*np.sum(np.maximum(0,-ang-52))+z[11]*1.5+.2*z[7]+.003*z[5]
 return dict(ok=ok,err=drift,cost=cost,stop=z[12],all_stop=z[8],sumstop=z[10],worst=z[0],min_neck=ang.min(),sat_neck=stall)
def run(x):return dict(x=x,**score(x[0],candidate(x)))
if __name__=='__main__':
 jobs=[]
 for c,t in [('prone',57),('ff',43)]:
  for s in range(t-8,t+8,3):
   for h in [0,-10,-25,-40,-60,-80]:
    for b in [0,10,22,40]:
     for n in [2,12]:
      jobs.append((c,s,n,b,h))
 with Pool(7,initializer=init) as workers:
  vals=[]
  for y in workers.imap_unordered(run,jobs,chunksize=2):
   vals.append(y)
   if len(vals)%24==0:
    for c in ['prone','ff']:
     arr=sorted([y for y in vals if y['ok'] and y['x'][0]==c],key=lambda y:y['cost'])
     if arr:print(len(vals),c,len(arr),arr[0]['x'],np.round([arr[0][a]for a in ['stop','all_stop','sumstop','worst','min_neck','sat_neck']],3),flush=True)
    save(here/'tuck_grid.json',vals)
