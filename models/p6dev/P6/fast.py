"""Optional local native acceleration for MuJoCo 4.1.0 on Darwin or Linux."""
from core import *
import subprocess,ctypes as ct
LIB=D/'tick.so'
def compile():
 root=Path(mj.__file__).resolve().parent
 lib=next(x for x in root.glob('libmujoco*') if x.suffix=='.dylib' or '.so' in x.name)
 subprocess.check_call(['cc','-shared','-fPIC','-O3','-I'+str(root/'include'),str(D/'tick.c'),str(lib),'-Wl,-rpath,'+str(root),'-o',str(LIB)])
if __name__=='__main__':compile()
if LIB.exists():
 C=ct.CDLL(str(LIB));step=C.tick;step.argtypes=[ct.c_void_p]*4+[ct.c_double,ct.c_int];step.restype=None
def fast(m,d,u,rows,lag=0,cap=LIMIT):
 if u.dtype!=np.float64 or u.shape!=(15,) or not u.flags.c_contiguous or rows.dtype!=np.float64 or rows.shape!=(20,8) or not rows.flags.c_contiguous or not rows.flags.writeable or (m.nu,m.nv,m.nq)!=(15,21,22) or not 0<=lag<20:raise ValueError('P6 requires 15 controls and a writable 20×8 float64 buffer')
 if 'step'in globals():
  step(m._address,d._address,u.ctypes.data,rows.ctypes.data,float(cap),lag)
  return
 ft=np.zeros(6)
 for i in range(20):
  if i==lag:d.ctrl[:]=u
  limit(m,d,cap);mj.mj_step(m,d)
  q=d.qpos[7:];v=d.actuator_velocity;t=d.actuator_force
  a=abs(t-np.where(t>0,m.actuator_forcerange[:,1],m.actuator_forcerange[:,0]))<1e-6
  head=0.
  for ci,(g,h)in enumerate(d.contact.geom):
   if g*h==0 and 7<=m.geom_bodyid[g+h]<=11:
    mj.mj_contactForce(m,d,ci,ft);head+=ft[0]
  rows[i]=[d.qfrc_constraint[2],max(0.,(m.jnt_range[1:,0]-q).max(),(q-m.jnt_range[1:,1]).max()),a.any(),a[5],np.maximum(0,t*v).sum(),head,abs(v).max(),np.where(t*v>.001,abs(v),0).max()]
