from pathlib import Path
import numpy as np,sys,json,multiprocessing as mp
D=Path(__file__).resolve().parent
S=D.parent/'MicroDuck_P2'/'simulation'
sys.path[:0]=[str(S),str(D.parent/'core')]
import verify as v
import explore as ex
v.O=D
p=v.read(S/'tuned.json')
def init():
 ex.e=e=v.Test('balance','tuned',1.,0)
 ex.m0=m=e.model; ex.d=e.data;ex.r=e.r
 ex.sole=[np.array([i for i in range(m.ngeom)if m.geom(i).name.startswith(s+'_sole_')])for s in ['left','right']]
 def reset(x):
  ex.r.p[:]=x['ctrl']
  v.mj.mj_resetDataKeyframe(m,e.data,0);v.mj.mj_forward(m,e.data);ex.r.reset(e.data)
  return m
 ex.modify=reset
def run(job):
 x,n,lag=job
 y=ex.quick(dict(ctrl=list(x),secs=n,lag=lag));y.pop('param')
 return dict(x=x,**y)
def save(i,z):
 a={**p,'parameters':z['x'],'period_s':.32,'source':'P2 b10 sprint'}
 v.save(D/f'run{i}.json',a)
if __name__=='__main__':
 x=np.array(p['parameters']);x[0]=.32
 rows=[]
 with mp.Pool(4,initializer=init) as pool:
  opts=[]
  for k,choices in {5:[.016,.017,.019,.020,.021,.022,.024],2:[5.9,6.2,6.5,7.,7.2,7.5],14:[13.,14.,14.5,15.,15.5],19:[.022,.024,.026,.028,.030],4:[.21,.24,.28,.30],8:[-5.7,-5.5,-5.25,-5.1]}.items():
   for val in choices:
    y=x.copy();y[k]=val;opts.append(y)
  for i,z in enumerate(pool.imap(run,[(a,6.,0) for a in [x]+opts])):
   save(i,z);rows.append(z);v.save(D/'quick.json',rows);print(i,*[round(z[t],4) for t in 'sec dx dy err sat rms yaw lift slip'.split()],flush=True)
