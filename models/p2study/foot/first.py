from pathlib import Path
import sys,time
ROOT=Path(__file__).resolve().parents[2]
S=ROOT/'release15/MicroDuck_SM30BL_P1/simulation'
sys.path.insert(0,str(S))
from verify import *
def measure():
 e=Test('balance','tuned',1.,0);m,d,r=e.model,e.data,e.r
 sid=[m.body(side+'_ankle_link').id for side in ('left','right')]
 out=np.zeros((20000,2,9));temp=np.zeros(6)
 for j in range(1000):
  old=d.ctrl.copy();target=np.clip(r.act(d)-r.preload,r.lower,r.upper)+r.preload
  target=old+np.clip(np.clip(target,*m.actuator_ctrlrange.T)-old,-np.radians(120)*.02,np.radians(120)*.02);d.ctrl[:]=target
  for i in range(20):
   mj.mj_step(m,d)
   k=j*20+i
   for h in [0,1]:
    t=4+10*h
    out[k,h,:4]=[12*(d.ctrl[t]-d.actuator_length[t]),-.22*d.actuator_velocity[t],d.actuator_force[t],d.actuator_velocity[t]]
   for nr,c in enumerate(d.contact):
    a,b=c.geom
    if e.ground not in (a,b):continue
    g=b if a==e.ground else a
    if g not in e.foot:continue
    h=e.foot[g]
    mj.mj_contactForce(m,d,nr,temp);f=temp[:3]@c.frame.reshape(3,3)
    f*=1 if a==e.ground else -1
    Delta=c.pos-d.xpos[sid[h]]
    out[k,h,4:]+=np.r_[f,Delta[0]*f[2],(Delta[2]*f[0]-Delta[0]*f[2])]
 np.save('orig.npy',out)
 x=np.load(S.parent/'checks/balance_tuned.npz');assert np.allclose(out[:,:,2],x['torque'][:,[4,14]])
 return out
if __name__=='__main__':
 x=measure()
 for i in range(3504,3538):
  p=x[i,0];print(i,np.round(np.r_[p,p[7]*1000/max(0.1,p[6])],3))
