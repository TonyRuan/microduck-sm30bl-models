from pathlib import Path
import sys
here=Path(__file__).resolve().parent
pkg=here.parent/'p5dev/MicroDuck_P5'
sys.path.insert(0,str(pkg))
from core import *
import csv
m=load()
d=mj.MjData(m)
def static(case):
 data=np.load(pkg/'verified'/(case+'.npz'))
 sel=2000+np.where(data['stop'][2000:,5]>.01)[0]
 snap=data['qpos'][sel].copy()
 rows=[];alts=[];static=[]
 for label,angles in [('recorded',None),('tucked',[-20,-17])]:
  q=snap.copy()
  if angles:q[:,12:14]=np.deg2rad(angles)
  values=[]
  for k,s in enumerate(q):
   d.qpos[:]=s;mj.mj_forward(m,d);values.append(d.qfrc_bias[6:].copy())
  v=np.array(values)
  p=abs(v).max(axis=0)
  rows.append(dict(case=case,pose=label,touch_count=int(np.sum(data['touch'][sel,2]>1)),ms=len(q),neck_gravity_min_Nm=min(abs(v[:,5])),neck_gravity_max_Nm=p[5],head_gravity_max_Nm=p[6],over_ms=int(np.sum(abs(v[:,5])>LIMIT)),actual_head_force_N_max=np.max(data['touch'][sel,2]) if angles is None else None,actual_stop_Nm_peak=np.max(data['stop'][sel,5])if angles is None else None))
  if angles:alts=q
 np.save(here/(case+'_static.npy'),alts)
 return rows
if __name__=='__main__':
 rows=sum((static(c)for c in ['prone','ff']),[])
 save(here/'static.json',rows)
 print(rows)
