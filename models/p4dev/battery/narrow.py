from base import *
import fcl
g,obj=load()
def test(x,y,z,dx,dy,dz):
 target=fcl.CollisionObject(fcl.Box(dx,dy,dz),fcl.Transform(np.array([x,y,z],float)))
 coll=[]
 for n,(j,t)in obj.items():
  if n in ('rear_tray','cargo_and_nuts'):continue
  if ((t.bounds[1]<np.array([x,y,z])-0.5*np.array([dx,dy,dz]))|(t.bounds[0]>np.array([x,y,z])+0.5*np.array([dx,dy,dz]))).any():continue
  if fcl.collide(target,make(np.asarray(t.vertices,float),np.asarray(t.faces,np.int32)),fcl.CollisionRequest(),fcl.CollisionResult()): coll.append(n)
 return coll
for a in [60,62,64,66,68]:
 for z in [165,172,175]:
  print(a,z,test(-55,0,z,26,a,76))
  print(a,z,'rear',test(-82,0,z,29,a,84))
