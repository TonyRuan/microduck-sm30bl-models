from optimize import *
from horncheck import params,tally,component
from scipy.spatial.transform import Rotation
import fcl
G=old.parent/'P6G_Sim/P6'
sys.path.insert(0,str(G/'geom'))
from cadcheck import Guard
def check(m):
 obj=solid(m);origb=solid(orig('trunk'))
 loss=max(abs(((origb^p)-(obj^p)).volume())+abs(((obj^p)-(origb^p)).volume())for p,q in plugs.hardware('trunk'))
 entry=max(abs((obj^q).volume())for p,q in plugs.hardware('trunk'))
 r=dict(ports_xor_mm3=loss,entry=entry,neck=plugs.axis_clearance(m),plugs=plugs.check(m))
 for side in ['left','right']:
  v=r[side]=dict(horn=tally(m,side,'full_rotation',.1,True))
  for key in ['cheek','fork']:
   a=v[key]=tally(m,side,key,.5,True);c=params(side)[1];verts=component(side,key).vertices
   droll=np.linalg.norm(verts[:,1:]-c[1,1:],axis=1).max()
   dyaw=np.hypot((verts[:,0]-c[0,0]),np.linalg.norm(verts[:,1:]-c[1,1:],axis=1)).max()
   a['lower_bound']=a['min_gap_mm']-np.deg2rad(.25)*(droll+dyaw)
   print(side,key,a,flush=True)
 return r
def run():
 g=Guard(G/'simulation/seat.xml',exact=True)
 items={};result={}
 for k in keys:
  raw=g.raw[g.names.index(k)][2];m=ref(k)
  gap=cKDTree(m.vertices).query(raw)[0].max();print(k,gap,flush=True);assert gap<1.e-4
  items[k]=plugs.asfcl(tm.load(here/'cad'/(k+'.stl')))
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
    name=g.names[i]
    group=[(name,g.objects[i])] if name not in items else [(name,items[name]),(name+'_P6G',g.objects[i])]
    for k,obj in group:
     req=fcl.CollisionRequest(num_max_contacts=1,enable_contact=False);hits=[]
     for row,(mat,d) in enumerate(zip(R,t)):
      obj.setTransform(fcl.Transform(mat,d))
      if fcl.collide(items['trunk'],obj,req,fcl.CollisionResult()):hits.append(row)
     result[k]=dict(samples=len(pairs),hits=len(hits),example=pairs[hits[0]]if hits else None)
     if hits:print(k,result[k],flush=True)
 print('sweep',len(result),sum(q['samples']for q in result.values()),sum(q['hits']for q in result.values()),flush=True)
 put(here/'data/sweep.json',dict(sha={k:sha(here/'cad'/(k+'.stl'))for k in keys},items=result))
 for sub in ('cad','print'):
  m=tm.load(here/sub/'trunk.stl')
  if sub=='print':m.apply_transform(np.linalg.inv(align('trunk')))
  put(here/'data'/('sweep_'+sub+'.json'),check(m))
if __name__=='__main__':run()
