from joined import *
st=FinalBench()
result=[]
for row in assembled():
    k=row['seq']
    if k in (16,17,18,19,25,26,27,28,30,31):
        A=st.members(row['moving']);B=st.members(row['fixed'])
        close={}
        for q in np.unique(np.r_[.01,.05,.10,np.arange(.25,6.,.125),np.arange(6.,101.,.5)]):
            r,t=path(row,q)
            mid=(st.high[A]+st.low[A])*.5@r.T+t
            ext=(st.high[A]-st.low[A])*.5@np.abs(r.T)
            lo=mid-ext;hi=mid+ext
            aa,bb=np.where(np.all(np.minimum(hi[:,None,:],st.high[B])-np.maximum(lo[:,None,:],st.low[B])>-1.25,axis=2))
            if not len(aa):continue
            xf=fcl.Transform(r,t)
            for i in np.unique(A[aa]):st.solids[i].setTransform(xf)
            for i,j in zip(A[aa],B[bb]):
                req=fcl.DistanceRequest(enable_nearest_points=True)
                res=fcl.DistanceResult()
                d=fcl.distance(st.solids[i],st.solids[j],req,res)
                key=st.names[i]+' | '+st.names[j]
                if d<1.25:
                    m=close.setdefault(key,dict(min=1.25,from2=1.25,from5=1.25))
                    for label,h in (('min',.0),('from2',2.),('from5',5.)):
                        if q>=h and d<m[label]:m.update({label:d,label+'_q':q,label+'_point':res.nearest_points[0].tolist()})
            for i in np.unique(A[aa]):st.solids[i].setTransform(fcl.Transform())
        result.append(dict(seq=k,gaps=close))
        print(k,sorted([(round(m['from2'],4),m.get('from2_q'),key) for key,m in close.items()])[:3],flush=True)
    st.ready.add(k)
(HERE/'inserts.json').write_text(json.dumps(result,indent=2))
