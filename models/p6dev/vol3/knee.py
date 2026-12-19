from mixed import *
g=setup(mix())
data={}
for side,j,sign in [('left',3,1),('right',13,-1)]:
 i,h=[g.names.index(side+'_'+k)for k in ['thigh','shin']]
 def dist(a,old):
  q=np.zeros(15);q[j]=sign*np.deg2rad(a);rr,tt=g.fk([q]);objs=g.orig if old else g.objects
  for b in (i,h):objs[b].setTransform(fcl.Transform(rr[0,g.node[b]],tt[0,g.node[b]]))
  return fcl.distance(objs[i],objs[h],fcl.DistanceRequest(),fcl.DistanceResult())
 def hits(old):
  out={}
  for gap in [0,.3,.6,1.]:
   lo,hi=0.,50.
   for _ in range(20):
    m=(lo+hi)/2
    if dist(m,old)>gap:lo=m
    else:hi=m
   out[str(gap)]=sign*lo
  return out
 data[side]=dict(original=hits(True),candidate=hits(False),samples={str(a):dist(a,False) for a in [0,20,30,34,36,38,39,40,41,42,43,44,45]})
 print(side,data[side],flush=True)
save(D/'knee_limit.json',data)
