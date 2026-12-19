from prepare import *
import numpy as np, mujoco as mj
import csv
q=np.vstack([np.load(p)['qpos'][2000::50]for p in sorted((H/'out/nominal_new').glob('*.npz'))])
def mech(root):
 m=mj.MjModel.from_xml_path(str(root/'P6/simulation/seat.xml'));d=mj.MjData(m);mj.mj_resetDataKeyframe(m,d,0)
 d.qvel[:]=0
 names=[m.actuator(i).name for i in range(m.nu)]
 def code():
  mj.mj_forward(m,d)
  M=np.zeros((m.nv,m.nv))
  mj.mj_fullM(m,d,M)
  return np.stack([d.qfrc_bias[6:].copy(),np.diag(M)[6:]])
 neutral=code();out=[]
 for y in q:
  d.qpos[:]=y;out.append(code())
 return names,neutral,np.stack(out)
names,a,b=mech(G);_,c,e=mech(H)
res=dict(n=len(q),mode='Same P6H poses at rest. Locked-other-coordinate diagonal mass matrix includes armature. Gravity is free body bias at zero velocity.',axis={})
with open(H/'data/同姿态对照.csv','w',encoding='utf-8-sig')as fp:
 w=csv.writer(fp);w.writerow(['轴','站姿等效惯量旧 kg·m²','站姿等效惯量新 kg·m²','站姿惯量下降 %','同姿态惯量下降中位 %','同姿态重力矩绝对峰值旧 N·m','同姿态重力矩绝对峰值新 N·m'])
 for j,n in enumerate(names):
  y=[a[1,j],c[1,j],100*(1-c[1,j]/a[1,j]),np.median(100*(1-e[:,1,j]/b[:,1,j])),abs(b[:,0,j]).max(),abs(e[:,0,j]).max()]
  w.writerow([n,*y]);res['axis'][n]=y
  if j in [2,3,4,5,6]:print(n,np.round(y,6),flush=True)
save(H/'data/matched.json',res)
