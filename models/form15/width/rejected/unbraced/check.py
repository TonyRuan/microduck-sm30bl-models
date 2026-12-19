"""Compare a replacement shin to neighbouring modules and original port fittings."""
from make import *
import fcl
def collision_obj(m):
 model=fcl.BVHModel();model.beginModel(len(m.vertices),len(m.faces));model.addSubModel(np.array(m.vertices),np.array(m.faces,np.int32));model.endModel()
 return fcl.CollisionObject(model)
def check(d,ax,side='left',inc=.5):
 p=D/label(d,ax)
 sign=1 if side=='left' else -1
 name=side+'_shin'
 m=tm.load(p/(name+'.stl'))
 obj=collision_obj(m)
 info=load(p/(name+'.json'));shift=np.array(info['shift'])
 pm=load(F/'training/model/parameters.json')['joints']
 req=fcl.CollisionRequest();dr=fcl.DistanceRequest()
 hits={};margins={};n=0
 for i,part in enumerate(meta['components']):
  joint=part['motion'];k=part['name']
  if joint not in [side+'_hip_pitch',side+'_knee',side+'_ankle'] or k==name:continue
  src=loadpart(k)
  if k.startswith(side+'_ankle/') or k.endswith(side+'_foot'):src.apply_translation(shift)
  o=collision_obj(src); mid=src.bounds.mean(0);half=src.extents/2
  if joint==side+'_knee': qs=[0]
  else:
   j=side+'_ankle' if joint==side+'_ankle' else side+'_knee'
   lo,hi=pm[j]['joint_range_deg'];qs=np.arange(lo,hi+.00001,inc)
  for q in qs:
   if joint!=side+'_knee':
    T=motion(j,q if joint==side+'_ankle' else -q);R=T[:,:3];vec=T[:,3]
    if joint==side+'_ankle':vec+=shift-R@shift
    if ((np.abs(R@mid+vec-m.bounds.mean(0))-np.abs(R)@half-m.extents/2)>1.5).any():continue
    o.setTransform(fcl.Transform(R,vec))
   n+=1
   if fcl.collide(obj,o,req,fcl.CollisionResult()):
    hits.setdefault(k,[]).append(q)
   elif joint!=side+'_knee':
    val=fcl.distance(obj,o,dr,fcl.DistanceResult())
    if k not in margins or margins[k][0]>val:margins[k]=[val,q]
 seats=[];tools=[]
 for c,nrm,holes in info['ports']:
  nrm=np.asarray(nrm)
  for h in np.array(holes):
   tools+=[pin(h,nrm,3.51,120,3.05)]
 s=solid(m)
 paths=[max(0,(s^t).volume())for t in tools]
 rep=dict(tests=n,hits=hits,margins=margins,tool_mm3=paths)
 print(name,d,ax,n,list(hits),[min(v)for v in hits.values()],[(k,round(r[0],3))for k,r in margins.items()if r[0]<1.5],max(paths),flush=True)
 dump(p/(name+'_check.json'),rep)
if __name__=='__main__':
 for s in ['left','right']:check(*map(float,sys.argv[1:3]),s)
