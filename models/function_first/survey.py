from pathlib import Path
import json,numpy as np, mujoco as mj
D=Path(__file__).resolve().parent
M=D.parent/'agile_hardware/model/full.xml'
m=mj.MjModel.from_xml_path(str(M));d=mj.MjData(m);mj.mj_resetDataKeyframe(m,d,0)
for pt in [-14,0,40,70,90]:
 d.qpos[3:7]=[np.cos(np.deg2rad(pt/2)),0,np.sin(np.deg2rad(pt/2)),0]
 print('torso',pt,'pitch angles 0 head')
 for i in [-55,-45,-35,-25,-15,-5,0,10,17]:
  d.qpos[12]=np.radians(i);d.qpos[13]=0;mj.mj_forward(m,d)
  print(i,np.round(d.qfrc_bias[11:13],3))
