from pathlib import Path
import sys
P4=Path(__file__).resolve().parents[2]/'p4dev/MicroDuck_SM30BL_P4'
sys.path.insert(0,str(P4/'geom'))
from cadcheck import *
g=Guard(P4/'simulation/balance.xml')
for rr in range(-12,13,2):
 out=[]
 for yaw in range(-10,16,5):
  for p in range(59,87):
   q=np.zeros(15);q[:5]=[yaw,rr,p,-35,12];q[10:]=-q[:5]
   h=g.contacts(np.radians(q))
   if h:break
  out.append(p-1)
 print(rr,out,flush=True)
