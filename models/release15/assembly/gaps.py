from review import *
st=init();out={}
for k in (18,27,13,22,20,29):
 st.ready=set(range(1,k))
 row=next(r for r in assembled()if r['seq']==k); A=st.members(row['moving']);B=st.members(row['fixed'])
 kmap={18:'yaw_roll',27:'yaw_roll',13:'shin',22:'shin',20:'foot',29:'foot'}
 A=np.array([i for i in A if st.names[i].endswith('_'+kmap[k])]);print(k,len(A))
 best={};out[k]=best
 for q in np.r_[np.arange(0.,10.01,.05),np.arange(10.2,55,.2)]:
  r,t=path(row,q)
  mid=(st.high[A]+st.low[A])*.5@r.T+t;ext=(st.high[A]-st.low[A])*.5@np.abs(r.T)
  aa,bb=np.where(np.all(np.minimum((mid+ext)[:,None,:],st.high[B])-np.maximum((mid-ext)[:,None,:],st.low[B])>-1.2,axis=2))
  if not len(aa):continue
  for i in np.unique(A[aa]):st.solids[i].setTransform(fcl.Transform(r,t))
  for i,j in zip(A[aa],B[bb]):
   if st.names[j].endswith('F02_moving_fork') and k not in [13,22] or (k in [13,22] and st.names[j].endswith('F01_fixed_saddle')):continue
   rr=fcl.DistanceResult();dist=fcl.distance(st.solids[i],st.solids[j],fcl.DistanceRequest(enable_nearest_points=True),rr)
   if dist<1.2:
    nm=st.names[i]+' | '+st.names[j];v=best.setdefault(nm,dict(min=1.2))
    if dist<v['min']:v.update(min=dist,q=q)
  for i in np.unique(A[aa]):st.solids[i].setTransform(fcl.Transform())
 print('gap',k,sorted([(round(v['min'],4),name,round(v['q'],2))for name,v in best.items()])[:8],flush=True)
 (D/'local_gaps.json').write_text(json.dumps(out,indent=2))
