from pathlib import Path
import sys,copy,subprocess,ctypes as ct,time
H=Path(__file__).resolve().parent
K=H.parents[1]/'P6'
sys.path.insert(0,str(K))
from probe.seat import apparatus
from core import *
from evaluate import trials
if not (H/'sim.so').exists():
 root=Path(mj.__file__).resolve().parent
 lib=next(x for x in root.glob('libmujoco*') if x.suffix=='.dylib' or '.so' in x.name)
 subprocess.check_call(['c++','-std=c++17','-shared','-fPIC','-O3','-I'+str(root/'include'),str(H/'sim.cc'),str(lib),'-Wl,-rpath,'+str(root),'-o',str(H/'sim.so')])
sim=ct.CDLL(str(H/'sim.so')).sim
sim.restype=None;sim.argtypes=[ct.c_void_p,ct.c_void_p,ct.c_int,ct.c_void_p,ct.c_double,ct.c_int,ct.c_void_p]
z=np.load(K/'probe/commands.npz');U={k:z[k].copy() for k in ('fr','right')}
def step(m,d,u,a):
 u=np.ascontiguousarray(u,float)
 o=np.zeros(9)
 sim(m._address,d._address,len(u),u.ctypes.data,float(a.get('ratio',1)),int(a.get('lag',0)),o.ctypes.data)
 return o
jobs=[dict(case=k)for k in U]+[a for mode in ['stress','blind'] for a in trials(mode)if a['case']in U]
for a in read(K/'probe/runs/holdout.json'):
 if a['case'] in U:jobs.append({k:v for k,v in a.items()if k in ('case','lag','g','ratio','pitch','roll','mu')})
models={};cache={}
def prep(i):
 a=jobs[i];k=a['case']
 key=a.get('g',235)
 if key not in models:models[key]=apparatus(a)
 m=models[key];m.geom_friction[m.geom_contype>0,0]=a.get('mu',.75)
 if i not in cache:
  d=setup(m,k,a.get('pitch',0),a.get('roll',0));x=step(m,d,U[k][:100],a);cache[i]=d
 return m,copy.copy(cache[i]),a
def test(i,u):
 m,d,a=prep(i)
 x=step(m,d,u,a)
 return np.r_[fwd(d.qpos[3:7]),d.qpos[2],np.linalg.norm(d.qvel),x]
if __name__=='__main__':
 start=time.time()
 out=[]
 for i,a in enumerate(jobs):
  x=test(i,U[a['case']][100:212]);print(i,a['case'],np.round(fwd(cache[i].qpos[3:7]),2),np.round(x,3),flush=True);out.append(x)
 np.save('base.npy',out);print('seconds',time.time()-start)
