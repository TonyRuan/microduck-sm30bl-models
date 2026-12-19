"""Inter-link clearances in mm for pairs implicated by P5 nominal supine recovery."""
from pathlib import Path
import sys
here=Path(__file__).resolve().parent
pkg=here.parent/'p5dev/MicroDuck_P5'
sys.path.insert(0,str(pkg/'geom'))
from cadcheck import *
import csv
g=Guard(pkg/'simulation/balance.xml',exact=True)
bad=json.loads((pkg/'verified/back_cad.json').read_text())['hits']
rows=[]
def measure(a,b,j,s):
 i,k=g.names.index(a),g.names.index(b)
 assert set([g.node[i],g.node[k]])=={j+1,g.parents[j]}
 A,B=g.objects[i],g.objects[k]
 def gap(x):
  q=np.zeros(15);q[j]=np.deg2rad(x*s);R,t=g.fk(q)
  for n in (i,k):g.objects[n].setTransform(fcl.Transform(R[0,g.node[n]],t[0,g.node[n]]))
  if fcl.collide(A,B,fcl.CollisionRequest(),fcl.CollisionResult()):return -1.
  return float(fcl.distance(A,B,fcl.DistanceRequest(),fcl.DistanceResult()))
 lim=float(np.rad2deg(max(g.lim[j]*s)))
 start=lim-10
 end=lim+1
 print(a,b,lim,[(round(x,4),round(gap(x),5)) for x in [start,lim-5,lim-3,lim-2,lim-1,lim-.25,lim-.1,lim-.02,lim,lim+.01,lim+.1,lim+.5,lim+1]],flush=True)
 for target in [.8,.5,.3,0]:
  l,r=start,end
  assert gap(r)<=target
  if gap(l)<target:continue
  for _ in range(21):
   m=(l+r)/2
   if gap(m)>target:l=m
   else:r=m
  print('cross',target,round(l,5),round(r,5),flush=True)
  rows.append([a,b,g.joints[j],s,round(lim,4),target,round(l,5),round(r,5)])
if __name__=='__main__':
 for pair in bad:
  a,b=pair.split(' <> ');j,s=(5,1)if a=='body_R'else (12,-1)if 'right' in a else (2,1)
  measure(a,b,j,s)
 with (here/'pairs.csv').open('w',encoding='utf-8-sig') as f:
  w=csv.writer(f);w.writerow(['零件A','零件B','轴','角度方向','XML端点绝对值 °','目标间隙 mm','大于目标值一侧 °','触及目标值一侧 °']);w.writerows(rows)
