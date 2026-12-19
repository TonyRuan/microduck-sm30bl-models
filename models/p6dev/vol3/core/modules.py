from sweep import *
sys.path.insert(0,str(here.parent))
import place
def runmods():
 selected={k:f for k,f in place.parts().items() if k.startswith('F0') or k=='trunk'}
 g=place.setup(selected);b=g.objects[g.names.index('trunk')];out={}
 for side,basej in [('left',0),('right',10)]:
  axes,c,lim=params(side)
  for off in [1,2]:
   ix=np.where(g.node==basej+off)[0]
   angles=np.linspace(*lim[0],int(round(np.ptp(lim[0])*(10 if off==1 else 2)))+1)
   rolls=[0.] if off==1 else np.linspace(*lim[1],int(round(np.ptp(lim[1])*2))+1)
   pairs=np.array(np.meshgrid(angles,rolls)).reshape(2,-1).T
   A,B=[Rotation.from_rotvec(n*np.radians(x[:,None])).as_matrix()for n,x in zip(axes,pairs.T)]
   R=A@B;t=c[0]+A@(c[1]-c[0])-R@c[1]
   for i in ix:
    if i not in g.changed:continue
    obj=g.objects[i];req=fcl.CollisionRequest(num_max_contacts=1,enable_contact=False);hits=[]
    for row,(mat,d) in enumerate(zip(R,t)):
     obj.setTransform(fcl.Transform(mat,d))
     if fcl.collide(b,obj,req,fcl.CollisionResult()):hits.append(row)
    out[g.names[i]]=dict(samples=len(pairs),hits=len(hits),example=pairs[hits[0]]if hits else None)
 print(len(out),sum(q['samples']for q in out.values()),sum(q['hits']for q in out.values()))
 put(here/'data/modules.json',dict(sha={k:sha(v)for k,v in selected.items()},results=out))
if __name__=='__main__':runmods()
