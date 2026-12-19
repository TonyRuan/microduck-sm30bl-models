from safe import *
from scipy.spatial.transform import Rotation
H=Guard(G.parent/'seat.xml')
for k,other,axis in [('body_L','left_yaw_roll',0),('body_R','right_yaw_roll',10)]:
 o=H.objects[H.names.index(other)]
 b,_,t,_=plan(k)
 for ps in (t,solid(tm.load(D/'trials/11047/cad'/(k+'.stl')).apply_transform(layout(k)[1]))):
  geo=[p for p in (ps-b).decompose()if p.volume()>1]
  print(k,len(geo))
  for p in geo:
   m=mesh(p).apply_transform(layout(k)[1]);a=make(m.vertices,m.faces);gaps=[]
   for ang in np.linspace(*np.rad2deg(H.lim[axis]),101):
    ctr=H.anchors[axis];U=Rotation.from_rotvec(np.deg2rad(ang)*H.axes[axis]).as_matrix()
    o.setTransform(fcl.Transform(U,ctr-U@ctr))
    gaps.append(fcl.distance(a,o,fcl.DistanceRequest(),fcl.DistanceResult()))
   print('extra',m.bounds.round(2).tolist(),min(gaps),sum(np.asarray(gaps)<1e-6))
