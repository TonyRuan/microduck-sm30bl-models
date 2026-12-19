from data import *
from eq import *
def hits(q,P,F,r=1.5):
 p=point(q,P);v=F-p
 B=tm.geometry.align_vectors([0,0,1],v/np.linalg.norm(v))[:3,:3]
 cap=fcl.CollisionObject(fcl.Capsule(r,float(np.linalg.norm(v))),fcl.Transform(B,.5*(p+F)))
 ret=[]
 for i in np.flatnonzero((g.node<=6)):
  R0,t0=g.node[i],0
  if R0 not in [0,6]:continue
  if R0==6:
   if g.mid[i,2]<178: continue
   R=Rotation.from_rotvec(g.axes[5]*np.deg2rad(q)).as_matrix()
   t=O-R@O
  else:R=np.eye(3);t=np.zeros(3)
  mid=R@g.mid[i]+t;half=abs(R)@g.half[i]
  if any(mid-half>np.maximum(p,F)+r) or any(mid+half<np.minimum(p,F)-r):continue
  obj=g.objects[i];obj.setTransform(fcl.Transform(R,t))
  if fcl.collide(obj,cap,fcl.CollisionRequest(),fcl.CollisionResult()):ret.append(g.names[i])
 return ret
if __name__=='__main__':
 for x,z in [(-50,230),(-50,239),(-34,240),(-24,223),(-14,223),(-4,224),(-20,238)]:
  print('option',x,z,flush=True)
  for y in [-9,3]:
   m={}
   for q in range(-55,18,2):
    for name in hits(q,[18,y,285],np.array([x,y,z])):m.setdefault(name,[]).append(q)
   print(y,{k:[min(v),max(v)]for k,v in m.items()},flush=True)
