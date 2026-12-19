from design import *
from geom.cadcheck import Guard
import csv
g=Guard(P/'simulation/balance.xml',exact=True)
def test(k,j,s):
 d=config[k][0]
 # exact stop mesh relative to joint frame
 a=mesh(pad(k)).apply_transform(transform(k))
 A=make(a.vertices,a.faces)
 before=g.objects[g.names.index(k)]
 new=tm.load(root/f'cad/{k}.stl')
 after=make(new.vertices,new.faces)
 name=config[k][-1]+'/F02_moving_fork'
 b=g.objects[g.names.index(name)]
 c=g.anchors[j]
 def pose(angle):
  M=Rotation.from_rotvec(g.axes[j]*np.radians(angle*s)).as_matrix()
  t=fcl.Transform(M,c-M@c)
  for obj in (A,before,after):obj.setTransform(t)
 def gap(x,y):
  if fcl.collide(x,y,fcl.CollisionRequest(),fcl.CollisionResult()):return -1.
  return fcl.distance(x,y,fcl.DistanceRequest(),fcl.DistanceResult())
 def hit(obj):
  lo,hi=-d-3.,-d+1
  for it in range(30):
   m=(lo+hi)*.5;pose(m)
   if gap(obj,b)<0:lo=m
   else:hi=m
  return hi
 roots=[hit(x) for x in (before,after)]
 print(k,roots,flush=True)
 other={};fixed={};steps=[]
 pose(0.)
 for i,(n,node,v,f) in enumerate(g.raw):
  if node==j+1 and n!=k:fixed[n]=gap(A,g.objects[i])
 for angle in np.linspace(-d,17. if j==5 else 86.,round((d+(17 if j==5 else 86))*10)+1):
  pose(angle)
  for i,(n,node,v,f) in enumerate(g.raw):
   if node==g.parents[j]:
    x=gap(A,g.objects[i])
    if n not in other or x<other[n][0]:other[n]=[x,angle]
  if angle<-d+5:steps.append([angle,gap(before,b),gap(after,b)])
 print(k,sorted(fixed.items(),key=lambda x:x[1])[:5],sorted(other.items(),key=lambda x:x[1])[:5],flush=True)
 v=dict(hit_old_new=roots,fixed_gap_mm=fixed,rotating_gap_mm_angle=other,stop_mm=steps)
 (root/f'checks/{k}_gap.json').write_text(json.dumps(v,indent=2))
 assert min(fixed.values())>.1 and min(x[0] for x in other.values())>0
for k,j,s in [('left_thigh',2,1),('right_thigh',12,-1),('neck_front',5,1)]:test(k,j,s)
