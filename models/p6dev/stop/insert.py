"""Conservative continuous translation check for additive wedge geometry only."""
from design import *
from geom.cadcheck import Guard
import csv
g=Guard(P/'simulation/balance.xml',exact=True)
def safety(object3,v):
 m=mesh(v);A=make(m.vertices,m.faces)
 return fcl.distance(A,object3,fcl.DistanceRequest(),fcl.DistanceResult())
rows=list(csv.reader((P/'guide/装配顺序.csv').open(encoding='utf-8-sig')))[1:]
pads={k:np.asarray(mesh(pad(k)).apply_transform(transform(k)).vertices) for k in config}
out=[]
for row in rows:
 i=row[0]
 if i not in ('10','14','15','19','20','23','24','28','29','30','31','31A','32','33','34'):continue
 a,b=[set(s.split(' + ')) for s in row[-2:]]
 if i in ('30','31'):
  pts=np.array([[0,0,0],[-2,3.5,2.5],[-4,5,7.5],[-48,60,90]])
  if i=='30':pts[:,1]*=-1
 else:pts=np.array([[0,0,0],np.fromstring(row[5],sep=' ')*-120])
 for k,p in pads.items():
  if k not in a|b:continue
  moving=k in a;other=b if moving else a
  nearest=(np.inf,None);best=None
  for start,end in zip(pts[:-1],pts[1:]):
   v=np.vstack([p+start*(1 if moving else -1),p+end*(1 if moving else -1)])
   solid=mesh(md.Manifold.hull_points(v))
   A=make(solid.vertices,solid.faces)
   for l,(n,node,_,_) in enumerate(g.raw):
    if n.split('/')[0] not in other:continue
    gap=fcl.distance(A,g.objects[l],fcl.DistanceRequest(),fcl.DistanceResult())
    if gap<nearest[0]:nearest=(gap,n)
    if n in pads:
     B=make(tm.convex.convex_hull(pads[n]).vertices,tm.convex.convex_hull(pads[n]).faces)
     gap=fcl.distance(A,B,fcl.DistanceRequest(),fcl.DistanceResult())
     if gap<nearest[0]:nearest=(gap,n+'/pad')
  out.append(dict(step=i,part=k,nearest=nearest[1],gap_mm=nearest[0]))
  print(i,k,nearest,flush=True)
(root/'checks/insert.json').write_text(json.dumps(out,indent=2))
