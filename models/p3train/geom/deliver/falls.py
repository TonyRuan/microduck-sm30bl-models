"""Keep the stand target fixed for 2 s, sampling every 1 ms."""
from pathlib import Path
import mujoco as mj,numpy as np, json
from floor import model,DEFAULT,D
angles={'stand':(0,0),'ff':(28,0),'fb':(-41,0),'fl':(-12,-47),'fr':(-12,47),'prone':(90,0),'back':(-90,0),'left':(0,-90),'right':(0,90)}
def start(m,case):
 d=mj.MjData(m);mj.mj_resetDataKeyframe(m,d,0)
 if case!='stand':
  p,r=np.deg2rad(angles[case])*.5
  d.qpos[3:7]=[np.cos(p)*np.cos(r),np.cos(p)*np.sin(r),np.sin(p)*np.cos(r),-np.sin(p)*np.sin(r)]
  d.qpos[:3]=0;mj.mj_forward(m,d)
  h=min(c.dist for c in d.contact if m.geom('ground').id in c.geom)
  d.qpos[2]=.002-h
 mj.mj_forward(m,d);return d
def run(m,out):
 out.mkdir(exist_ok=True)
 for case in angles:
  d=start(m,case)
  q=np.empty((2001,m.nq));q[0]=d.qpos
  h=np.zeros(len(q))
  for i in range(1,len(q)):
   mj.mj_step(m,d);q[i]=d.qpos;h[i]=min([c.dist for c in d.contact if 0 in c.geom]+[0.])*1000
  np.savez(out/(case+'.npz'),qpos=q,proxy_z=h)
  print(out.name,case,round(d.time,3),round(d.qpos[2],4),round(h.min(),3),flush=True)
if __name__=='__main__':
 m0=mj.MjModel.from_xml_path(str(DEFAULT));m=model()
 for field in ['body_mass','body_ipos','body_inertia','jnt_range','actuator_forcerange','actuator_ctrlrange','actuator_gainprm','actuator_biasprm','key_qpos','key_ctrl']:
  np.testing.assert_allclose(getattr(m0,field),getattr(m,field),atol=0.,rtol=0.)
 def pairlist(m):
  return sorted((m.geom(i).name,m.geom(j).name)for i,j in zip(m.pair_geom1,m.pair_geom2))
 assert pairlist(m0)==pairlist(m)
 run(m0,D/'original');run(m,D/'patched');run(model(head_guard=True),D/'guarded')
