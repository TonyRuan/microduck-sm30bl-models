from review import *
st=init();st.ready=set(range(1,31));row=next(r for r in assembled() if r['seq']==31)
A=st.names.index('trunk');B=[st.names.index('right_'+s) for s in ['hip_roll/F01_fixed_saddle','yaw_roll','hip_roll/REF_SM30BL_case','hip_yaw/F01_fixed_saddle','hip_roll/rear_plugs']]
def probe(pos):
 st.solids[A].setTranslation(pos)
 out=[]
 for j in B:
  rr=fcl.DistanceResult()
  d=fcl.distance(st.solids[A],st.solids[j],fcl.DistanceRequest(enable_nearest_points=True),rr)
  n=rr.nearest_points[0]-rr.nearest_points[1]
  out.append((round(d,3),(n/max(1e-6,d)).round(2).tolist()))
 print(pos.round(2),out)
for q in np.r_[0.,.5,1.,2.,2.875,4.,5.,6.,7.,8.,9.,9.5,10,11,12.,13.,15.]:probe(path(row,q)[1])
