"""Replay a 50 Hz transfer command sequence on P6. No state editing after setup."""
from pathlib import Path
import sys,numpy as np
ROOT=Path(__file__).resolve().parent
P6=next(p for p in (ROOT.parent, ROOT.parent.parent/'P6') if (p/'simulation/balance.xml').exists())
sys.path[:0]=[str(P6),str(P6/'geom')]
from core import *
def run(path,case='back',mass=235,mu=None,lag=0,ratio=1,pitch=0,roll=0,wait=2.,hold=0,verbose=False):
 m=load('balance',mass);d=setup(m,case,pitch,roll)
 if mu is not None:m.geom_friction[m.geom_contype>0,0]=mu
 cap=LIMIT*ratio;u0=m.key_ctrl[0].copy()
 cut=round(wait*50)
 p=np.vstack([np.tile(u0,(cut,1)),path,np.tile(u0,(round(hold*50),1))])
 L=len(p)*20
 q=np.empty((L,22));vel=np.empty((L,21));force=np.empty((L,15));touch=np.zeros((L,5));stop=np.zeros((L,15))
 buf=np.zeros(6);groups=contactmap(m)
 for i,u in enumerate(p):
  for j in range(20):
   if j==lag:d.ctrl[:]=u
   t=i*20+j;vel[t]=d.qvel;limit(m,d,cap);mj.mj_step(m,d)
   q[t]=d.qpos;force[t]=d.actuator_force
   for row in np.flatnonzero(d.efc_type==int(mj.mjtConstraint.mjCNSTR_LIMIT_JOINT)):
    jid=d.efc_id[row]
    if jid>=1:stop[t,jid-1]=abs(d.efc_force[row])
   for b,(s,k)in enumerate(d.contact.geom):
    if s*k:continue
    mj.mj_contactForce(m,d,b,buf);touch[t,groups[s+k]-1]+=buf[0]
 cut*=20;sl=slice(cut,None);x=q[sl,7:];v=vel[sl,6:];tau=force[sl]
 lim=np.minimum(cap,LIMIT*np.clip(3*(1-np.sign(tau)*v/SPEED),.0001,1))
 err=np.maximum(0,np.maximum(m.jnt_range[1:,0]-x,x-m.jnt_range[1:,1]))/RAD
 result=dict(cut_ms=cut,length_ms=L,actuator=[m.actuator(i).name for i in range(15)],stop_Nm=stop[sl].max(0),stop_ms=(stop[sl]>.01).sum(0),over_deg=err.max(0),max_speed=abs(v).max(0),drive_speed=np.where(v*tau>.001,abs(v),0).max(0),motor_ms=(abs(tau)>=lim-1e-6).sum(0),peak5_head=np.max(np.convolve(touch[sl,2],np.ones(5)/5,'valid')),peak5_ground=np.max(np.convolve(touch[sl].sum(1),np.ones(5)/5,'valid')),speed=np.linalg.norm(d.qvel),up=fwd(d.qpos[3:7]),max_control_step=np.max(np.abs(np.diff(p,axis=0)))/RAD,fall_stop=stop[:cut].max())
 if verbose:
  for k,a in result.items():
   if k!='actuator':print(k,np.round(a,4))
  for i in range(cut,L,100):
   print(i-cut,np.round(fwd(q[i,3:7]),2),np.round(q[i,7:]/RAD,1),int(max(touch[i:i+100,2])))
 return result,dict(qpos=q,vel=vel,torque=force,stop=stop,touch=touch,ctrl=p)
def check(a,step):
 from cadcheck import Guard
 g=Guard(P6/'simulation/balance.xml')
 y=g.audit(a['qpos'][::step])
 print('CAD',y['clashes'],{k:[min(v)*step,max(v)*step]for k,v in y['hits'].items()},flush=True)
 return y
if __name__=='__main__':
 name=str(ROOT/(sys.argv[1] if len(sys.argv)>1 else 'back_roll'))
 x=np.load(name+'.npy')
 res,a=run(x,verbose=True);save(name+'.json',res);np.savez_compressed(name+'.npz',**a)
 if len(sys.argv)>2:save(name+'_cad.json',check(a,int(sys.argv[2])))
