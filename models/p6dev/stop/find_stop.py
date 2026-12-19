from geom.cadcheck import Guard
from pathlib import Path
import numpy as np, trimesh as tm, fcl
import csv
from scipy.spatial.transform import Rotation
g=Guard(Path('../P6/simulation/balance.xml'),exact=True)
def measure(j,deg,near=8.):
 q=np.zeros(15);q[j]=np.radians(deg)
 R,t=g.fk(q);R=R[0];t=t[0];ids=[g.parents[j],j+1]
 for i in np.flatnonzero(np.isin(g.node,ids)):
  g.objects[i].setTransform(fcl.Transform(R[g.node[i]],t[g.node[i]]))
 a,b=g.pairs(R,t,gap=near);results={}
 for i,k in zip(a,b):
  if set([g.node[i],g.node[k]])!=set(ids):continue
  d=fcl.DistanceResult()
  gap=fcl.distance(g.objects[i],g.objects[k],fcl.DistanceRequest(enable_nearest_points=True),d)
  if gap>near:continue
  pts=np.asarray(d.nearest_points)
  if g.node[i]!=ids[0]:i,k=k,i;pts=pts[::-1]
  results[(g.names[i],g.names[k])]=(gap,pts)
 return results
if __name__=='__main__':
 for j,a0,s in [(2,-54,-1),(12,54,1),(5,-55,-1)]:
  print(g.joints[j],g.anchors[j],g.axes[j]);rows=[measure(j,a0+s*u) for u in [-2,0,1,2,3,4,6,8,10]]
  for k,(u,v) in sorted(rows[1].items(),key=lambda x:x[1][0]):
   vals=[round(z.get(k,[9])[0],3) for z in rows]
   if vals[0]-vals[4]>.04 or min(vals)<.2:print(k,vals,v.round(2).tolist())
  for n,b,v,f in g.raw:
   if b in (g.parents[j],j+1) and n.startswith(('left_roll_pitch','left_hip_pitch','neck_pitch','neck_front','trunk')):
    m=tm.Trimesh(v,f);m.export(n.replace('/','__')+'.stl')
