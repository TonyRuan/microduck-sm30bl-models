import sys
from pathlib import Path
D=Path(__file__).resolve().parent
sys.path.insert(0,str(D/'P6'))
from core import *
m=load()
for f in sys.argv[1:]:
 t=np.load(f);a=t['stop'][2000:,:]
 print(f)
 for i in range(15):
  z=np.where(a[:,i]>.001)[0]
  if len(z):print(m.actuator(i).name,len(z),z.min(),z.max(),round(a[:,i].max(),3))
 for j in range(2000,3900,100):
  q=t['qpos'][j];pitch=np.arctan2(-fwd(q[3:7])[0],fwd(q[3:7])[2])/RAD
  print(j,np.round([pitch,*q[9:14]/RAD,*t['ctrl'][j//20,5:7]/RAD,*t['touch'][j,0:3],*t['torque'][j,5:7]],1))
