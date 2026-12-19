from prepare import *
import mujoco as mj,numpy as np
def run(f):
 m=mj.MjModel.from_xml_path(str(f));d=mj.MjData(m)
 out={}
 for s,j,sg in [('left',3,1),('right',13,-1)]:
  test=[]
  for ang in np.linspace(-86,50,545):
   d.qpos[2]=1.;d.qpos[7:]=0.;d.qpos[7+j]=sg*np.deg2rad(ang);mj.mj_forward(m,d)
   for c in d.contact:
    n=[m.geom(i).name for i in c.geom]
    if any('knee'in k or 'shin' in k or 'thigh' in k for k in n):test.append([ang,n,round(c.dist*1000,3)])
  print(f.name,s,len(test),test[:1],test[-1:],flush=True)
  out[s]=test
 return out
if __name__=='__main__':
 S=H/'P6/simulation'
 for f in sorted(S.glob('test*.xml')):run(f)
