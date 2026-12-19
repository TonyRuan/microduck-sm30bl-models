from review import *
from curves import fast,path2
st=init();probe=float(sys.argv[1]);tag=sys.argv[2];sub=list(map(int,sys.argv[3:]))
out={};ref={v['seq']:v['end_mm']for v in read(D/'final.json')['steps']};angle=0.
for row in assembled():
 k=row['seq']
 if k>370:break
 if not row.get('lock_only') and (not sub or k in sub):
  if row.get('mouth_deg',0.)!=angle:angle=row.get('mouth_deg',0.);st.open_bill(angle)
  if k in (30,31):row.update(path2(-1 if k==30 else 1,fast))
  A=st.members(row['moving']);B=st.members(row['fixed']);best={};out[k]=best
  for q in np.r_[np.arange(0.,min(ref[k],10.),.15),np.arange(10.,ref[k],.4)]:
   r,t=path(row,q);mid=(st.high[A]+st.low[A])*.5@r.T+t;ext=(st.high[A]-st.low[A])*.5@np.abs(r.T)
   aa,bb=np.where(np.all(np.minimum((mid+ext)[:,None,:],st.high[B])-np.maximum((mid-ext)[:,None,:],st.low[B])>-probe,axis=2))
   if not len(aa):continue
   for i in np.unique(A[aa]):st.solids[i].setTransform(fcl.Transform(r,t))
   for i,j in zip(A[aa],B[bb]):
    ti,tj=(st.names[ii]for ii in (i,j));kt=ti+' | '+tj
    if k<37 and ti.endswith(row['receiver']) and tj==row['joint']+('/F02_moving_fork'if row['port']=='moving' else '/F01_fixed_saddle'):continue
    if k==10 and tj=='neck_pitch/F01_fixed_saddle'and ti=='neck_front':continue
    if k in (32,33) and tj=='rear_tray':continue
    if k==370 and tj in ('skin/head_L','skin/head_R'):continue
    rr=fcl.DistanceResult();dist=fcl.distance(st.solids[i],st.solids[j],fcl.DistanceRequest(enable_nearest_points=True),rr)
    if dist<probe:
     v=best.setdefault(kt,dict(min=probe))
     if dist<v['min']:v.update(min=dist,q=q,p=[n.tolist() for n in rr.nearest_points])
   for i in np.unique(A[aa]):st.solids[i].setTransform(fcl.Transform())
  print('gap',k,sorted([(round(v['min'],4),name,round(v['q'],2))for name,v in best.items()])[:6],flush=True)
  (D/(tag+'.json')).write_text(json.dumps(out,indent=2))
 st.ready.add(k)
