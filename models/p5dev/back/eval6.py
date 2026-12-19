from base5 import *
import ctypes as ct,time
from multiprocessing import Pool
sim=ct.CDLL(str(D/'dyn6.dylib')).sim
sim.restype=ct.c_int
sim.argtypes=[ct.c_void_p,ct.c_void_p,ct.c_int,ct.c_void_p,ct.c_void_p,ct.c_double]
st=mj.mjtState.mjSTATE_INTEGRATION
def restore():
 global m,d,x0,ref
 m,d=initial()
 step(m,d,2000)
 x0=np.empty(mj.mj_stateSize(m,st));mj.mj_getState(m,d,x0,st)
 ref=m.key_ctrl[0].copy()
def motion(phases,q0=None):
 goal=ref.copy() if q0 is None else q0.copy();poses=[]
 for t,r,p,k,a,n,h,*rest in phases:
  x=ref.copy()
  if rest:x[0:2]=np.array(rest)*RAD;x[10:12]=-x[0:2]
  x[2:7]=np.asarray([p,k,a,n,h])*RAD
  x[12:15]+=ref[2:5]-x[2:5];x[9]=2*RAD
  lim=np.arange(1,int(round(t))+1)[:,None]*r*.02*RAD
  poses.append(goal+np.clip(x-goal,-lim,lim));goal=poses[-1][-1]
 return np.concatenate(poses)
def evaluate(phases,state=None,lim=20):
 mj.mj_setState(m,d,x0 if state is None else state,st)
 controls=motion(phases,d.ctrl)
 return solve(controls,lim)
def solve(controls,lim=20):
 assert controls.flags['C_CONTIGUOUS']and controls.dtype==np.float64
 roll=np.zeros((len(controls),26))
 i=sim(m._address,d._address,len(controls),controls.ctypes.data,roll.ctypes.data,lim)
 return roll[:i]
def current():
 y=np.empty_like(x0);mj.mj_getState(m,d,y,st);return y
if __name__=='__main__':
 restore();g=np.array([[n,340,*u[2:7]/RAD]for u,n in old()]);a=evaluate(g)
 print(len(a),np.max(a[:,:8],axis=0))
 for i in range(0,len(a),4):print(i,a[i,[0,3,4,5,6,8,9,10,11,16,18,19,20,21,22]].round(1))
 t=time.time()
 for j in range(7):a=evaluate(g)
 print('throughput',7*len(a)*.02/(time.time()-t))
