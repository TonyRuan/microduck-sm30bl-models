"""Replay a pair of open-loop front trajectories under P4 limits.

Usage: python recheck_front.py --xml /path/to/simulation/balance.xml --folder /path/to/policies
Only the loaded policy is called. The physical state is never overwritten after release.
"""
import numpy as np
import mujoco as mj
import argparse,sys,hashlib,json
from pathlib import Path
RAD=np.pi/180
LIMIT=.980665
SPEED=73*2*np.pi/60
def start(m,case):
 d=mj.MjData(m);mj.mj_resetDataKeyframe(m,d,0)
 a=(90 if case=='prone'else 28)*RAD/2
 d.qpos[3:7]=[np.cos(a),0,np.sin(a),0]
 d.qpos[:3]=0
 mj.mj_forward(m,d)
 d.qpos[2]=.002-min(c.dist for c in d.contact if m.geom('ground').id in c.geom)
 mj.mj_forward(m,d)
 return d
def up(quat):
 w,x,y,z=np.asarray(quat).T
 return np.array([2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]).T
def evaluate(xml,folder,c):
 m=mj.MjModel.from_xml_path(str(xml))
 assert m.opt.timestep==.001
 assert abs(m.body_mass.sum()-3.393508)<1e-5
 from front_policy import Controller
 pi=Controller(m);d=start(m,c)
 G=m.geom('ground').id
 kind=mj.mjtConstraint.mjCNSTR_LIMIT_JOINT
 forces=np.zeros((6000,15));touch=np.zeros((6000,4))
 angles=np.empty((6000,22));velocity=np.empty((6000,21));goal=np.empty((300,15));torque=np.empty((6000,15))
 initial=d.ctrl.copy()
 for k in range(300):
  if k==100:pi.reset(d)
  u=initial if k<100 else pi.act(d)
  goal[k]=u;d.ctrl[:]=u
  for j in range(20):
   i=k*20+j
   velocity[i]=d.qvel
   s=d.qvel[6:]/SPEED
   m.actuator_forcerange[:,0]=-LIMIT*np.clip((1+s)*3,.0001,1.)
   m.actuator_forcerange[:,1]= LIMIT*np.clip((1-s)*3,.0001,1.)
   mj.mj_step(m,d)
   angles[i]=d.qpos;torque[i]=d.actuator_force
   for n in np.flatnonzero(d.efc_type==kind):
    forces[i,d.efc_id[n]-1]=abs(d.efc_force[n])
   buf=np.zeros(6)
   for n,(a,b)in enumerate(d.contact.geom):
    if a!=G and b!=G:continue
    body=m.geom_bodyid[b if a==G else a]
    grp=1 if body==6 else 2 if body==16 else 3 if body in (7,8,9,10,11) else 0
    mj.mj_contactForce(m,d,n,buf)
    touch[i,grp]+=buf[0]
 tilt=np.degrees(np.arccos(np.clip(up(angles[:,3:7])@up(m.key_qpos[0,3:7]),-1,1)))
 good=(tilt<5)&(abs(angles[:,2]-m.key_qpos[0,2])<.012)&(np.linalg.norm(velocity[:,:3],axis=1)<.06)
 good&=np.linalg.norm(velocity[:,3:6],axis=1)<.45
 good&=np.all(touch[:,1:3]>3,axis=1)&(touch[:,0]+touch[:,3]<1)
 err=np.maximum(m.jnt_range[1:,0]-angles[:,7:],angles[:,7:]-m.jnt_range[1:,1])/RAD
 def window(s):
  r=forces[s];e=err[s];w=velocity[s,6:];t=torque[s]
  return dict(active_peak_rad_s=np.max(np.where(w*t>.001,abs(w),0.)),absolute_peak_rad_s=abs(w).max(),
   angle_excess_deg=e.max(),motor_peak_Nm=abs(t).max(),peak_5ms_head_neck_N=np.convolve(touch[s,3],np.full(5,.2),'valid').max(),
   passive_joint_limit_reaction={m.joint(i+1).name:dict(peak_Nm=r[:,i].max(),ms_above_001_Nm=(r[:,i]>.01).sum(),peak_over_deg=e[:,i].max())for i in range(15)if r[:,i].max()>0})
 return dict(initial=c,selected=pi.kind,stable_last_second=bool(good[-1000:].all()),free_settle=window(slice(0,2000)),active=window(slice(2000,None)),
             command_rate_max_deg_s=np.max(abs(np.diff(goal,axis=0)))*50/RAD)
if __name__=='__main__':
 p=argparse.ArgumentParser(description=__doc__)
 p.add_argument('--xml',type=Path,required=True);p.add_argument('--folder',type=Path,required=True);opt=p.parse_args()
 sys.path.insert(0,str(opt.folder.resolve()))
 resp={'mujoco':mj.__version__,'sha256':{p.name:hashlib.sha256(p.read_bytes()).hexdigest()for p in [opt.xml,opt.folder/'front_policy.py',opt.folder/'prone.npy',opt.folder/'ff.npy']}}
 resp['trials']=[evaluate(opt.xml,opt.folder,c)for c in ['prone','ff']]
 print(json.dumps(resp,ensure_ascii=False,default=lambda x:x.tolist(),indent=2))
