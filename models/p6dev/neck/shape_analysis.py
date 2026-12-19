from base import *
shell=tm.load(A)
plug=body('neck_pitch/rear_plugs')
print('plugs',plug.vertices)
obj=g.objects[g.names.index('body_R')];plugobj=g.objects[g.names.index('neck_pitch/rear_plugs')]
for deg in [10,13,14,15,16,17,17.4,18,19]:
 q=np.zeros(15);q[5]=np.deg2rad(deg);R,t=g.fk(q)
 plugobj.setTransform(fcl.Transform(R[0,6],t[0,6]))
 ds=fcl.DistanceResult()
 distance=fcl.distance(obj,plugobj,fcl.DistanceRequest(enable_nearest_points=True),ds)
 print('d',deg,distance,ds.nearest_points,ds.b1,ds.b2)
 if deg==17:
  print(shell.triangles[ds.b1],shell.face_normals[ds.b1]);print(plug.vertices@R[0,6].T+t[0,6])
for y in [-18,-20,-22,-24,-26,-28,-30,-32,-34,-36,-38]:
 section=shell.section([0,1,0],[0,y,0])
 for line in section.discrete:
  m=line[(line[:,0]>22)&(line[:,2]>215)]
  if len(m):print(y,len(m),np.round(m[:16,::2],2))
