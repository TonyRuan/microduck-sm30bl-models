from sweep import *
from eq import *
def scan(R,t,p,F,r):
 v=F-p;length=np.linalg.norm(v)
 B=tm.geometry.align_vectors([0,0,1],v/length)[:3,:3]
 cap=fcl.CollisionObject(fcl.Capsule(r,float(length)),fcl.Transform(B,.5*(p+F)))
 rr=R[g.node]
 mid=(rr@g.mid[:,:,None]).squeeze(2)+t[g.node]
 extent=(abs(rr)@g.half[:,:,None]).squeeze(2)
 mask=((mid-extent<=np.maximum(p,F)+r)&(mid+extent>=np.minimum(p,F)-r)).all(axis=1)
 ret=[]
 for i in np.flatnonzero(mask):
  obj=g.objects[i];obj.setTransform(fcl.Transform(R[g.node[i]],t[g.node[i]]))
  if fcl.collide(obj,cap,fcl.CollisionRequest(),fcl.CollisionResult()):ret.append(g.names[i])
 return ret
if __name__=='__main__':
 q=np.array(list(itertools.product(np.arange(-55,18,6),[-55,-30,0,30,55],[-10,0,8],[-8,0,11],[0,30])))
 a=np.zeros((len(q),15));a[:,5:10]=np.deg2rad(q)
 R,t=g.fk(a)
 print('grid',len(q),flush=True)
 result=[]
 for y in [-9,3]:
  F=np.array([-24,y,223]);P=[18,y,285]
  m={};n=0
  for v,rot,pos in zip(q,R,t):
   hit=scan(rot,pos,point(v[0],P),F,1.5)
   if hit:n+=1
   for name in hit:m.setdefault(name,[]).append(v.tolist())
  print(y,n,{k:(len(vs),vs[0])for k,vs in m.items()},flush=True)
  result.append(dict(y=y,tested=len(q),collisions=n,counts={k:len(v)for k,v in m.items()},first={k:v[0]for k,v in m.items()}))
 dump(D/'spherecheck.json',result)
