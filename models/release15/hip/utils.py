from pathlib import Path
import json,sys,numpy as np
D=Path(__file__).resolve().parent;R=D.parent.parent
sys.path.insert(0,str(R/'form15'))
import check15
import fcl, trimesh as tm, manifold3d as md
g=check15.cad('plain')
si=g.names.index('trunk')
stock=tm.load(R/'fit_42/revisions/trunk.stl')
trunk=g.objects[si]
sides=['left','right']
keys=[g.names.index(x+'_hip_roll/F03_drive_cheek')for x in sides]
req=fcl.DistanceRequest(enable_nearest_points=True)
col=fcl.CollisionRequest(num_max_contacts=40,enable_contact=True)
def rot(j,deg):
 rad=np.deg2rad(deg);a=np.eye(3)+np.sin(rad)*g.skew[j]+(1-np.cos(rad))*g.skew2[j]
 b=np.eye(4);b[:3,:3]=a;b[:3,3]=g.centers[j]-a@g.centers[j]
 return b
def eff(j,y,r):
 q=j*10;mat=rot(q,y)@rot(q+1,r)
 return fcl.Transform(mat[:3,:3],mat[:3,3])
def distance(obj,trunk=trunk):
 res=fcl.DistanceResult();a=fcl.distance(obj,trunk,req,res)
 return a,np.array(res.nearest_points)
def poses(i):
 return [(s*(-1)**i,y*(-1)**i) for s in [0,4,5,6,6.5,7] for y in [-11,-8.55,-6,0,6,11]]
if __name__=='__main__':
 print(stock.bounds,stock.volume,stock.is_volume,stock.body_count)
 for i,k in enumerate(keys):
  print(g.names[k],g.mid[k],g.half[k],g.centers[10*i:10*i+2])
  obj=g.objects[k]
  for y,r in poses(i):
   obj.setTransform(eff(i,y,r));a,p=distance(obj);print(y,r,round(a,3),p.round(2).tolist())
   if a<0:
    res=fcl.CollisionResult();fcl.collide(obj,trunk,col,res)
    ps=np.array([v.pos for v in res.contacts]);print(len(ps),np.stack([ps.min(0),ps.max(0)]).round(3))
 print([(k,v,g.node[k])for k,v in enumerate(g.names)if ('right_hip' in v)][:55])
