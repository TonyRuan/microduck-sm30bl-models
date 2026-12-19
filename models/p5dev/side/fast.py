from test import *
sys.path.append("/tmp/microduck-cad-env/lib/python3.12/site-packages")
import ctypes as c, subprocess
lib=Path(mj.__path__[0]);src=D/'step.c';dll=D/'step.dylib'
if not dll.exists()or src.stat().st_mtime>dll.stat().st_mtime:
 subprocess.run(['clang','-dynamiclib',str(src),'-O3','-I',str(lib/'include'),str(next(lib.glob('libmujoco*.dylib'))),'-o',str(dll),'-Xlinker','-rpath','-Xlinker',str(lib)],check=True)
roll=c.CDLL(str(dll)).roll
roll.argtypes=[c.c_void_p,c.c_void_p,c.c_int,c.c_void_p,c.c_double,c.c_void_p];roll.restype=None
def trial(m,d,u,cap=TMAX,record=True):
 n=len(u)*20;u=np.ascontiguousarray(u,dtype=float)
 assert u.shape==(len(u),15)
 out=np.zeros((n,60),float)if record else None
 roll(m._address,d._address,n,u.ctypes.data,cap,out.ctypes.data if record else None)
 return out
def rested(m,name,ticks=100,**kw):
 d=setup(m,name,**kw);o=trial(m,d,np.tile(m.key_ctrl[0],(ticks,1)));return d,o
def staticcheck(qpos):
 sys.path.insert(0,str(P/'geom'));from cadcheck import Guard
 g=Guard(groups=True)
 for k,Q in qpos.items():
  hit={}
  for j,q in enumerate(Q):
   for pair in g.contacts(q):hit.setdefault(pair,[]).append(j)
  print(k,len(Q),len(hit),[(pair,min(v),max(v))for pair,v in hit.items()][:10])
if __name__=='__main__':
 import time
 m=build(XML);q={}
 for c0 in ('left','right','back','prone'):
  tic=time.time();d,o=rested(m,c0);print(c0,round(time.time()-tic,3),up(o[-1,3:7]),flush=True);q[c0]=o[::20,:22]
 staticcheck(q)
