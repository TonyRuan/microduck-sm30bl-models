import mujoco as mj,sys,ctypes as ct,numpy as np,os,json,time
from pathlib import Path
D=Path(__file__).resolve().parent
P=D.parents[1]/'p4dev/MicroDuck_SM30BL_P4'
S=D.parents[1]/'MicroDuck_P3_Sim_R1'
sys.path.insert(0,str(P/'recovery'))
from validate_recovery import setup,up
RAD=np.pi/180
def read(f):return json.loads(Path(f).read_text())
def save(f,z):Path(f).write_text(json.dumps(z,ensure_ascii=False,default=lambda x:x.tolist(),indent=1))
f=ct.CDLL(str(D/'press.dylib')).sim
f.restype=None;f.argtypes=[ct.c_void_p,ct.c_void_p,ct.c_int,ct.c_void_p,ct.c_void_p,ct.c_void_p]
def step(d,U,trace=False):
 U=np.ascontiguousarray(U,dtype=np.float64)
 assert U.ndim==2 and U.shape[1]==15
 out=np.empty(13);t=np.empty((len(U)*20,65)) if trace else None
 f(m._address,d._address,len(U),U.ctypes.data,out.ctypes.data,t.ctypes.data if trace else None)
 return (out,t)if trace else out
m=mj.MjModel.from_xml_path(str(P/'simulation/balance.xml'))
st=m.key_ctrl[0]
def start(case='prone'):
 d=setup(m,case)
 z=step(d,np.tile(d.ctrl,(100,1)))
 return d,z
def contacts(d):
 return set(m.geom(g).name.split('_sole')[0]for c in d.contact for g in c.geom if g!=0)
def ang(q):
 w,x,y,z=np.array(q)[...,3:7].T
 return np.arctan2(2*(w*y-x*z),1-2*(x*x+y*y))/RAD
def row(d):
 return np.r_[d.time,ang(d.qpos),d.qvel[4],d.qpos[2]*1000,d.qpos[9:14]/RAD].round(2)
def make(p):
 q=np.tile(st,p.shape[:-1]+(1,));q[...,2:7]=p*RAD;q[...,12:]=-p[...,:3]*RAD;q[...,9]=1.*RAD;return q
def slew(d,u,rate=320):
 a=d.ctrl.copy()
 seq=np.empty_like(u)
 for i,r in enumerate(u):
  a+=np.clip(r-a,-rate*.02*RAD,rate*.02*RAD);seq[i]=a
 return seq
def sample():
 import copy
 for c in ('prone','ff','back'):
  d,z=start(c);print(c,row(d),contacts(d),z.round(3),flush=True)
  if c=='back':continue
  U=np.load(S/'recovery'/f'{c}.npz')['ctrl'][::20].copy()
  t0=time.time();q=copy.copy(d)
  for i in range(0,165,10):
   z=step(q,U[i:i+10]);print(row(q),contacts(q),z.round(1),flush=True)
  print('time',time.time()-t0,flush=True)
if __name__=='__main__':sample()
