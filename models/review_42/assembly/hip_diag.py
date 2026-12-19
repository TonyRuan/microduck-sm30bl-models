from hip_fit import *
def run(st):
    out=[]
    for seq in [18,27]:
        t=next(r for r in read(HERE/'routes.json') if r['seq']==seq)
        A=gather(st,t['moving']);B=gather(st,t['fixed'])
        for slope in [.25,.35,.45,.55,.65,.75,.85]:
            peaks={}
            for z in np.r_[0.,.1,.2,.3,.4,.5,.6,.8,1.,1.5,2.,3.,4.,5.,6.,8.,10.,12.,15.,18.,22.,26.,30.,35.,40.,50.,60.]:
                delta=np.array([0.,(-1 if seq==18 else 1)*slope*z,-z])
                valid=np.all(np.minimum(st.high[A,None,:]+delta,st.high[B])-np.maximum(st.low[A,None,:]+delta,st.low[B])>0.,axis=2)
                for i,j in zip(*np.where(valid)):
                    a,b=A[i],B[j]
                    obj=st.body(a).translate(delta.tolist())^st.body(b)
                    key=st.names[a]+' vs '+st.names[b]
                    v=obj.volume()
                    if v>peaks.get(key,{}).get('volume',1e-7):peaks[key]=dict(volume=v,z=z)
            print(seq,slope,peaks,flush=True)
            out.append(dict(seq=seq,slope=slope,peaks=peaks))
    (BASE/'hip_diag.json').write_text(json.dumps(out,indent=1)+'\n')
if __name__=='__main__':run(BooleanStation())
