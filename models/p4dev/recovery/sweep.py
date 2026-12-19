from stand import *
from multiprocessing import Pool
def params(r,z0,k=32,A=105,skip=20,off=0,H=.106,w=.005):
 gap=.203334-z0-(r-w)*(1-np.cos(skip*DEG))
 return dict(r=r,z0=z0,k=k,A=A,skip=skip,gap=gap,off=off,H=H,w=w)
def once(t):
 p,case=t
 m=loadP(**p)
 d,a=standup(m,case,rec=True,**p)
 q=a[:,7:22];v=a[:,22:37];tau=a[:,37:52]
 angle_error=np.maximum(q-m.jnt_range[1:,1],m.jnt_range[1:,0]-q)/DEG
 score=abs(angle(d)+12.7)+100*abs(d.qpos[2]-.203)
 drive=np.where(tau*v>.001,abs(v),0)
 print(round(p['r']*1e3),round(p['z0']*1e3),case,round(score,1),round(d.qpos[2]*1e3),round(drive.max(),1),np.argmax(drive.max(axis=0)),round(np.maximum(angle_error,0).max(),3),np.argmax(angle_error.max(axis=0)),round(np.max(a[:,-1])),np.sum((np.abs(tau)>.975).any(axis=1)),flush=True)
 return float(score)
if __name__=='__main__':
 variants=[params(r,z0,k=k) for r in [.191,.197,.203,.209,.217,.222,.229] for z0,k in [(.158,33),(.162,31),(.168,28),(.174,21)]]
 with Pool(3)as pool: vals=pool.map(once,[(p,c)for p in variants for c in ('prone','back','ff','fb')],chunksize=1)
 z=np.array(vals).reshape(len(variants),4)
 for p,x in zip(variants,z):
  if max(x)<2:print(p, x)
