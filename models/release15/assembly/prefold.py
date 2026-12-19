from review import *
def tilt(st,sr,q):
 key=sr+'_hip_yaw';j=read(R/'training/cad_guard/geometry.json')['joints'][key]
 if not hasattr(st,'saved'):st.saved={}
 for i,c in enumerate(st.parts):
  if (c['motion'] or '').startswith(sr+'_'):
   if i not in st.saved:st.saved[i]=st.body(i)
   st.replace(i,st.saved[i].transform(matrix(*about(j['axis'],j['center'],q))))
def test(st,side,az,dense=False):
 seq=31 if side=='right'else 30
 st.ready=set(range(1,seq))
 row=next(i for i in assembled() if i['seq']==seq)
 tilt(st,side,az)
 A=st.members(row['moving']);B=st.members(row['fixed'])
 if not dense:
  A=np.array([st.names.index('trunk')]);B=np.array([i for i in B if not st.names[i].startswith(side+'_hip_yaw/F01')])
 best={}
 for q in (np.r_[np.arange(.0,12.,.25),np.arange(12.,36.,1)] if not dense else np.r_[np.arange(.0,12.05,.10),np.arange(12.5,93.,.5)]):
  r,t=path(row,q)
  lo=st.low[A]+t;hi=st.high[A]+t
  aa,bb=np.where(np.all(np.minimum(hi[:,None,:],st.high[B])-np.maximum(lo[:,None,:],st.low[B])>-1.7,axis=2))
  if not len(aa):continue
  for i in np.unique(A[aa]):st.solids[i].setTranslation(t)
  for i,j in zip(A[aa],B[bb]):
   if st.names[i]=='trunk' and st.names[j].endswith('hip_yaw/F01_fixed_saddle'):continue
   rr=fcl.DistanceResult()
   dist=fcl.distance(st.solids[i],st.solids[j],fcl.DistanceRequest(enable_nearest_points=True),rr)
   if dist<1.7:
    k=st.names[i]+' | '+st.names[j];b=best.setdefault(k,dict(min=1.7))
    if dist<b['min']:b.update(min=dist,q=q,p=[u.round(4).tolist() for u in rr.nearest_points])
  for i in np.unique(A[aa]):st.solids[i].setTransform(fcl.Transform())
 print('gap',side,az,sorted([(round(v['min'],3),k,round(v['q'],2))for k,v in best.items()])[:4],flush=True)
 return best
if __name__=='__main__':
 st=init();data={}
 for side,sign in [('right',-1),('left',1)]:
  data[side]={}
  for ang in (0,1,2,3,4,5,-1,-2):
   data[side][str(ang*sign)]=test(st,side,ang*sign)
  tilt(st,side,0)
 (D/'prefold.json').write_text(json.dumps(data,indent=2))
