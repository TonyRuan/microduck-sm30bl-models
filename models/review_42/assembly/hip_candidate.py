from hip_fit import *
def run(st):
    out=[]
    for seq in [18,27]:
        t=next(r for r in read(HERE/'routes.json') if r['seq']==seq)
        A=gather(st,t['moving']);B=gather(st,t['fixed']);sign=1 if seq==18 else -1
        pivot=np.array([4.86,sign*18.,175.])
        for rate,slope in [(2.5,-.12)]:
            peaks={}
            for z in np.r_[np.arange(0.,10.,.05),np.arange(10.,20.,.1),np.arange(20.,61.,.25)]:
                rot=Rotation.from_rotvec([np.deg2rad(sign*min(z*rate,11.)),0.,0.]).as_matrix()
                delta=np.array([0.,-sign*slope*min(z,4.4),-z])+pivot-rot@pivot
                for a in A:
                    
                    aa=st.body(a).transform(np.c_[rot,delta].tolist());box=aa.bounding_box()
                    for b in B[np.all(np.minimum(box[3:],st.high[B])-np.maximum(box[:3],st.low[B])>0.,axis=1)]:
                        key=st.names[a]+' vs '+st.names[b]
                        v=(aa^st.body(b)).volume()
                        if v>peaks.get(key,{}).get('volume',1e-7):peaks[key]=dict(volume=v,z=z)
            print(seq,rate,slope,peaks,flush=True)
            out.append(dict(seq=seq,slope=slope,rate=rate,peaks=peaks))
    (BASE/'hip_candidate.json').write_text(json.dumps(out,indent=1)+'\n')
if __name__=='__main__':run(BooleanStation())
