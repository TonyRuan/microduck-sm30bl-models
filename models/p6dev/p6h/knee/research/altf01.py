from geom import *
from mixed import mix
cfg=mix()
g=setup(cfg)
for s,j,sign in [('left',3,1),('right',13,-1)]:
 i=g.names.index(s+'_hip_pitch/F01_fixed_saddle')
 for name in ['vol3','p6h']:
  fn=basefiles[s+'_shin'] if name=='vol3'else D/f'alt/cad/{s}_shin.stl'
  mesh0=tr.load(fn);x=make(mesh0.vertices,mesh0.faces)
  q=np.eye(15)[j]*sign*np.deg2rad(50);r,t=g.fk([q]);R,T=r[0,j+1],t[0,j+1]
  x.setTransform(fcl.Transform(R,T));request=fcl.DistanceRequest(enable_nearest_points=True);result=fcl.DistanceResult()
  d=fcl.distance(x,g.objects[i],request,result)
  print(s,name,d,result.nearest_points,(result.nearest_points[0]-T)@R,flush=True)
