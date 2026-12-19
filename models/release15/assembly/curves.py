from review import *
def path2(s,keys):
 return dict(seq=30 if s<0 else 31,axis=[1.,0.,0.],pivot=[0.,0.,0.],trajectory=[[q,-x,s*y,z,0.]for q,x,y,z in keys])
fast=[[0,0,0,0],[5,2,3.5,2.5],[10,4,5,7.5],[120,48,60,90]]
high=[[0,0,0,0],[5,1.5,3.5,2.5],[10,3.5,5,7.5],[100,35,50,75]]
def probe(st,s,keys,full=False):
 st.ready=set(range(1,31 if s>0 else 30))
 sr='right' if s>0 else 'left'
 row=next(r for r in assembled()if r['seq']==(31 if s>0 else 30));row.update(path2(s,keys));A=st.members(row['moving']);B=st.members(row['fixed'])
 if not full:
  A=np.array([st.names.index('trunk')]);B=np.array([st.names.index(sr+'_'+n)for n in ('hip_roll/F01_fixed_saddle','yaw_roll','hip_roll/REF_SM30BL_case','hip_yaw/F01_fixed_saddle')])
 best={}
 for q in (np.r_[np.arange(0,13,.2),np.arange(13,43,.4)] if not full else np.r_[np.arange(0,14,.10),np.arange(14,120.01,.4)]):
  r,t=path(row,q);lo=st.low[A]+t;hi=st.high[A]+t
  aa,bb=np.where(np.all(np.minimum(hi[:,None,:],st.high[B])-np.maximum(lo[:,None,:],st.low[B])>-1.20,axis=2))
  if not len(aa):continue
  for i in np.unique(A[aa]):st.solids[i].setTranslation(t)
  for i,j in zip(A[aa],B[bb]):
   if st.names[i]=='trunk' and st.names[j].endswith('hip_yaw/F01_fixed_saddle') and q<2.0:continue
   rr=fcl.DistanceResult()
   dist=fcl.distance(st.solids[i],st.solids[j],fcl.DistanceRequest(enable_nearest_points=True),rr)
   if dist<1.20:
    k=st.names[i]+' | '+st.names[j];b=best.setdefault(k,dict(min=1.20))
    if dist<b['min']:b.update(min=dist,q=q,p=[u.round(4).tolist() for u in rr.nearest_points])
  for i in np.unique(A[aa]):st.solids[i].setTransform(fcl.Transform())
 print('gap',sr,keys[1:3],sorted([(round(v['min'],3),k,round(v['q'],2))for k,v in best.items()])[:6],flush=True)
 return best
if __name__=='__main__':
 st=init();out=[]
 for sign in [1,-1]:
  for keys in [fast,high,[[0,0,0,0],[5,2,3,2.5],[10,4,5.4,7.5],[100,40,54,75]],[[0,0,0,0],[5,2,3,2],[10,4,5,7],[100,40,50,70]],[[0,0,0,0],[5,2,3,2.5],[10,4.5,5,7.5],[100,45,50,75]]]:
   out.append(probe(st,sign,keys))
   (D/'curves.json').write_text(json.dumps(out,indent=1))
