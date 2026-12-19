"""Post-publication gap sweep. Includes seated shanks via FinalBench and checks all component pairs."""
from tilt import *
def inspect(st,row):
 seq=row['seq'];A=st.members(row['moving']);B=st.members(row['fixed']);close={}
 steps=np.r_[np.arange(0.,6.,.025),np.arange(6.,51.01,.125)]
 for q in steps:
    r,t=path(row,q);mid=(st.high[A]+st.low[A])*.5@r.T+t;ext=(st.high[A]-st.low[A])*.5@np.abs(r.T)
    lo=mid-ext;hi=mid+ext
    aa,bb=np.where(np.all(np.minimum(hi[:,None,:],st.high[B])-np.maximum(lo[:,None,:],st.low[B])>-.95,axis=2))
    if not len(aa):continue
    xf=fcl.Transform(r,t)
    for i in np.unique(A[aa]):st.solids[i].setTransform(xf)
    for i,j in zip(A[aa],B[bb]):
        res=fcl.DistanceResult()
        d=fcl.distance(st.solids[i],st.solids[j],fcl.DistanceRequest(enable_nearest_points=True),res)
        if d>=.95:continue
        key=st.names[i]+' | '+st.names[j];data=close.setdefault(key,{})
        for h in [0.,.5,1.,2.,3.,4.,5.]:
            if q<h:continue
            if d<data.get(str(h),{}).get('mm',.95):data[str(h)]={'mm':d,'q':q,'nearest':res.nearest_points[0].tolist()}
    for i in np.unique(A[aa]):st.solids[i].setTransform(fcl.Transform())
 print(seq,[(k,round(v['0.0']['mm'],5),round(v.get('2.0',{}).get('mm',.95),5)) for k,v in close.items()],flush=True)
 return dict(seq=seq,steps=len(steps),gaps=close)
if __name__=='__main__':
 st=FinalBench();results=[]
 for row in assembled():
    if row['seq'] in (18,27):results.append(inspect(st,row))
    st.ready.add(row['seq'])
 out('tilt_check.json',results)
