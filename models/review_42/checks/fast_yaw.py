from revise import *
import fcl
def coll(m):
    s=fcl.BVHModel();s.beginModel(len(m.vertices),len(m.faces));s.addSubModel(np.ascontiguousarray(m.vertices),np.ascontiguousarray(m.faces,dtype=np.int32));s.endModel()
    return fcl.CollisionObject(s)
def dist(a,b):
    res=fcl.DistanceResult()
    d=fcl.distance(a,b,fcl.DistanceRequest(enable_nearest_points=True),res)
    return d,np.round(res.nearest_points[0],3)
tr=coll(tm.load_mesh(REV/'trunk.stl'))
angles={}
for a in ['left','right']:
 c=np.array(joints[a+'_hip_yaw']['center'])
 base=coll(tm.load_mesh(REV/(a+'_yaw_roll.stl')))
 angles[a]=[]
 for angle in range(-22,23,1):
  r=Rotation.from_euler('z',angle,degrees=True).as_matrix()
  tran=fcl.Transform(r,c-r@c);base.setTransform(tran)
  angles[a].append((dist(base,tr)[0],angle,tran,dist(base,tr)[1]))
 item=min(angles[a],key=lambda t:t[0])
 print(a,item[0:2],item[3],flush=True)
L,R=[coll(tm.load_mesh(REV/f'{side}_yaw_roll.stl')) for side in ['left','right']]
best=(999,None)
for i in angles['left'][::2]:
 L.setTransform(i[2])
 for j in angles['right'][::2]:
  R.setTransform(j[2]);d,pt=dist(L,R)
  if d<best[0]:best=(d,(i[1],j[1],pt))
print(best)
