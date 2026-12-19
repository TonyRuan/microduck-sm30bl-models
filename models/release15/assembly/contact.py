from review import *
st=init()
for k in (13,22):
 st.ready=set(range(1,k));row=next(r for r in assembled()if r['seq']==k); A=st.members(row['moving']);B=st.members(row['fixed'])
 i=next(i for i in A if st.names[i].endswith('_shin'));j=next(i for i in B if st.names[i].endswith('REF_SM30BL_case'))
 m=as_mesh(st.body(i));n=as_mesh(st.body(j)); print(k,'bounds',m.bounds,n.bounds)
 for q in (0.,.01,.1,.2,.5,1.,2.,3.,5.):
  r,t=path(row,q);st.solids[i].setTransform(fcl.Transform(r,t))
  rr=fcl.DistanceResult();dist=fcl.distance(st.solids[i],st.solids[j],fcl.DistanceRequest(enable_nearest_points=True),rr)
  print(q,dist,rr.nearest_points)
 st.solids[i].setTransform(fcl.Transform())
 for t in ((.1,0,0),(-.1,0,0),(0,.1,0),(0,-.1,0),(0,0,.1),(0,0,-.1)):
  clash=st.body(i).translate(t)^st.body(j)
  print(t,clash.volume(),clash.bounding_box())
