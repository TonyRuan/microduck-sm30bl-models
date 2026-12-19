from pathlib import Path
import sys,ctypes as ct,subprocess,copy,time,os
root=Path(__file__).resolve().parent
R=next(x for x in (root/'P6',root.parent/'P6',root.parent) if (x/'probe/seat.py').exists())
sys.path.insert(0,str(R))
from core import *
from functools import lru_cache
from multiprocessing import Pool
from probe.seat import apparatus
so=root/'kernel.so'
if __name__=='__main__':
 inc=Path(mj.__file__).resolve().parent
 lib=next(x for x in inc.glob('libmujoco*') if x.suffix=='.dylib' or '.so' in x.name)
 subprocess.check_call(['c++','-std=c++17','-O3','-fPIC','-shared',str(root/'engine.cc'),'-I'+str(inc/'include'),str(lib),'-Wl,-rpath,'+str(inc),'-o',str(so)])
sim=ct.CDLL(str(so)).sim
sim.restype=None;sim.argtypes=[ct.c_void_p,ct.c_void_p,ct.c_int]+[ct.c_void_p]*5
routes=read(R/'probe/routes.json')
with np.load(R/'probe/commands.npz')as f:bank={k:f[k]for k in f}
def part(k,stage):
 j=routes[k];l=j['turn_start'];r=j['rise_start'];v=bank[k]
 return {'land':v[:100],'side':v[100:l],'roll':v[l:r],'rise':v[r:]}[stage]
@lru_cache(None)
def cached(g):return apparatus(dict(g=g))
def plant(a):
 m=cached(a.get('g',235));m.geom_friction[m.geom_contype>0,0]=a.get('mu',.75)
 p=np.array([a.get('lag',0),a.get('ratio',1),a.get('K',355.),a.get('C',.43),a.get('offset',.025)],float)
 return m,p
def setupjob(a):
 m,p=plant(a);d=setup(m,a['case'],a.get('pitch',0),a.get('roll',0));return m,p,d
def step(m,p,d,u,full=False):
 u=np.ascontiguousarray(u,dtype=float).reshape(-1,15)
 n=len(u);out=np.zeros((n*20,12));states=np.empty((n,43));q=np.empty((20*n,22))if full else None
 assert m.nq==22 and m.nv==21 and m.nu==15 and p.shape==(5,) and p.dtype==np.float64 and p.flags.c_contiguous
 sim(m._address,d._address,n,u.ctypes.data,p.ctypes.data,out.ctypes.data,states.ctypes.data,q.ctypes.data if full else None)
 return out,states,q
def dev(name=['stress','blind','holdout']):
 return [{**v,'split':k} for k in name for v in read(R/'probe/runs'/(k+'.json'))]
def gravity(X):
 w,x,y,z=X[:,3:7].T;return np.stack((2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)),1)
def gen(seed,n):
 rng=np.random.default_rng(seed)
 return [dict(case=k,g=int(rng.integers(230,241)),mu=rng.uniform(.66,.84),ratio=rng.uniform(.95,1.),lag=int(rng.integers(1,5)),pitch=rng.uniform(-2,2),roll=rng.uniform(-1.5,1.5),tag=k+str(i))for k in POSES for i in range(n)]
if __name__=='__main__':
 for k in ['back','ff','fr']:
  a=dict(case=k);m,p,d=setupjob(a);w=copy.copy(d)
  z,s,q=step(m,p,d,bank[k][:18],True)
  from probe.seat import support
  for j in range(360):
   w.ctrl[:]=bank[k][j//20]
   limit(m,w);support({},w);mj.mj_step(m,w)
   if np.max(abs(w.qpos-q[j]))>1e-9:raise AssertionError(k)
  print(k,'compiled / Python prefix parity checked')
