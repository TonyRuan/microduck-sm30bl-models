from align import *
from cadcheck import fcl
g=Guard(S/'seat.xml',exact=True)
for j,sign,side in [(3,1,'left'),(13,-1,'right')]:
 i,k=[g.names.index(side+'_'+n)for n in ['yaw_roll','shin']]
 for ang in [49.,50.,51.,52.]:
  q=np.zeros(15);q[j]=np.deg2rad(ang*sign);r,t=g.fk(q)
  for z in (i,k):g.objects[z].setTransform(fcl.Transform(r[0,g.node[z]],t[0,g.node[z]]))
  ans=fcl.DistanceResult();d=fcl.distance(g.objects[i],g.objects[k],fcl.DistanceRequest(enable_nearest_points=True),ans)
  print(side,ang,d,ans.nearest_points if ang==50. else '',flush=True)
