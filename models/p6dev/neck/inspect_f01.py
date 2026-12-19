from ranges import *
setup()
j=5;i=g.names.index('body_R')
for n in ['neck_pitch/F01_fixed_saddle','neck_pitch/rear_plugs','neck_pitch/fixed_hardware','neck_pitch/REF_SM30BL_case']:
 k=g.names.index(n);A=g.objects[i];B=g.objects[k]
 for d in [15,16,17,17.8]:
  q=np.zeros(15);q[5]=np.deg2rad(d);r,t=g.fk(q);B.setTransform(fcl.Transform(r[0,6],t[0,6]))
  ds=fcl.DistanceResult()
  dist=fcl.distance(A,B,fcl.DistanceRequest(enable_nearest_points=True),ds)
  print(n,d,round(dist,4),np.round(ds.nearest_points,3).tolist())
