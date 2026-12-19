from geom import *
from mixed import mix
cfg=mix();g=setup(cfg)
data=read(D/'points.json')
for s,j,sign in [('left',3,1),('right',13,-1)]:
 k=s+'_shin';m=tr.load(D/f'cad/{k}.stl');x=make(m.vertices,m.faces)
 def d(i,q):
  R=Rotation.from_euler('y',-q,degrees=True).as_matrix();t=g.anchors[j]-R@g.anchors[j]
  x.setTransform(fcl.Transform(R,t));req=fcl.DistanceRequest(enable_nearest_points=True);res=fcl.DistanceResult()
  gap=fcl.distance(x,g.objects[i],req,res);u,v=res.nearest_points
  return dict(shin_zero=(u-t)@R,shin_at_sample=u,thigh_or_F01=v,gap_mm=gap,angle_deg=sign*q)
 for p,label in [(s+'_thigh','thigh'),(s+'_hip_pitch/F01_fixed_saddle','hip_F01')]:
  i=g.names.index(p)
  lo,hi=50.,57.
  assert d(i,hi)['gap_mm']<=0
  for _ in range(24):
   mid=(lo+hi)/2
   if d(i,mid)['gap_mm']>0:lo=mid
   else:hi=mid
  record=dict(first_contact_deg=sign*lo,at_50=d(i,50.),near_touch=d(i,lo-.004))
  data[s][label]=record;print(label,s,round(lo,4),record['near_touch'],flush=True)
save(D/'points.json',data)
