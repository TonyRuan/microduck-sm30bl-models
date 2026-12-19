from pathlib import Path
import json,sys,os,math
import numpy as np, mujoco as mj
D=Path(__file__).resolve().parent;P=D.parents[1]/'p4dev/MicroDuck_SM30BL_P4';XML=P/'simulation/balance.xml'
sys.path.insert(0,str(P/'recovery'))
from validate_recovery import build,setup,up,TMAX,WMAX
def step(m,d,goal):
 d.ctrl[:]=goal;a=d.qvel[6:]/WMAX
 m.actuator_forcerange[:,0]=-TMAX*np.clip((1+a)*3,.0001,1.)
 m.actuator_forcerange[:,1]=TMAX*np.clip((1-a)*3,.0001,1.)
 mj.mj_step(m,d)
def obs(m,d):
 print(np.round([d.time],1)[0],up(d.qpos[3:7]).round(3),np.round(d.qpos[2],3),'speed',np.round(np.linalg.norm(d.qvel),2),'contacts',list(set(m.geom(c.geom[1]).name.removeprefix('floor_')for c in d.contact)))
def side(m,c):
 d=setup(m,c);obs(m,d)
 for t in range(3000):
  step(m,d,m.key_ctrl[0])
  if t in [99,299,499,799,1199,1599,1999,2999]:obs(m,d)
 print('qdeg',(d.qpos[7:]*180/np.pi).round(2),'tau',d.actuator_force.round(3))
if __name__=='__main__':
 m=build(XML);print(m.body_mass.sum(),m.opt.timestep,m._address,mj.__path__)
 for c in ['left','right','back','prone']:side(m,c)
