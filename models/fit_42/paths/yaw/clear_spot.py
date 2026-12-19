from tilt import *
st=FinalBench()
for s in [1,-1]:
 P=Tilt(st,s);m=st.solids[P.a]
 for q in np.arange(0.,5.,.125):
    r,t=path({'seq':18 if s==1 else 27,'tilt':True},q)
    m.setTransform(fcl.Transform(r,t));res=fcl.DistanceResult()
    d=fcl.distance(m,st.solids[P.B[0]],P.req,res)
    if d<.45:print(s,q,round(d,3),res.nearest_points[1].round(2), (r.T@(res.nearest_points[0]-t)).round(2),flush=True)
