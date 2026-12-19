from review import *
st=init()
used=[]
for row in assembled():
 k=row['seq']
 if k>370:break
 if not row.get('lock_only'):
  A=st.members(row['moving']);B=st.members(row['fixed'])
  aa,bb=np.where(np.all(np.minimum(st.high[A,None,:],st.high[B])-np.maximum(st.low[A,None,:],st.low[B])>-.45,axis=2))
  for i,j in zip(A[aa],B[bb]):
   rr=fcl.DistanceResult();dist=fcl.distance(st.solids[i],st.solids[j],fcl.DistanceRequest(enable_nearest_points=True),rr)
   if dist<.28:
    ti,tj=(st.names[ii]for ii in (i,j));kt=ti+' | '+tj
    if k<37 and ti.endswith(row['receiver']) and tj==row['joint']+('/F02_moving_fork'if row['port']=='moving' else '/F01_fixed_saddle'):continue
    print(k,kt,round(dist,5),rr.nearest_points[0].round(4),flush=True)
 st.ready.add(k)
