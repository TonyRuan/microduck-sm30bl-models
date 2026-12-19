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
for yx in [-64,-68,-71,-74,-77,-80]:
 for zz in [142,166,183,204]:
  print(yx,zz,test(yx,0,zz,49,56,158))
print('others')
for n,(j,t)in obj.items():
 if j in [0,1,6,7,8,9] and t.bounds[0,0]<0 and t.bounds[1,2]>228 and t.bounds[0,2]<322:
  print(n,j,t.bounds.round(1).tolist())
