import sys
from pathlib import Path
here=Path(__file__).resolve().parent
K=here.parent/'P6'
sys.path.insert(0,str(K))
from core import *
import ctypes as ct,subprocess,copy,time
from multiprocessing import Pool
def compile():
 root=Path(mj.__file__).resolve().parent
 lib=next(x for x in root.glob('libmujoco*') if x.suffix=='.dylib' or '.so' in x.name)
 subprocess.check_call(['c++','-std=c++17','-shared','-fPIC','-O3','-I'+str(root/'include'),str(here/'hypothesis.cc'),str(lib),'-Wl,-rpath,'+str(root),'-o',str(here/'boost.so')])
if __name__=='__main__':compile()
f=ct.CDLL(str(here/'boost.so')).sim
f.restype=None;f.argtypes=[ct.c_void_p,ct.c_void_p,ct.c_int,ct.c_void_p,ct.c_void_p,ct.c_void_p]+[ct.c_double]*4
opt=[.980665,.980665,44.,47.]
m=load();st=m.key_ctrl[0].copy()
def step(d,U,trace=False):
 U=np.ascontiguousarray(U,dtype=np.float64)
 assert U.ndim==2 and U.shape[1]==15
 out=np.empty(13);t=np.empty((len(U)*20,65)) if trace else None
 f(m._address,d._address,len(U),U.ctypes.data,out.ctypes.data,t.ctypes.data if trace else None,*opt)
 return (out,t)if trace else out
def start(c='prone',N=100):
 d=setup(m,c);step(d,np.tile(st,(N,1)))
 return d
def ref(c):return np.load(here.parent/'raw'/(c+'.npz'))['ctrl'][100:240].copy()
def state(d):
 q=d.qpos
 p=fwd(q[3:7]);pitch=np.arctan2(-p[0],p[2])/RAD
 return np.r_[pitch,d.qvel[4],q[2]*1000,q[9:14]/RAD]
def slew(x,last,lim=6.8):
 out=np.empty_like(x);u=last.copy()
 for j,v in enumerate(x):
  u+=np.clip(v-u,-lim*RAD,lim*RAD)
  out[j]=u
 return out
