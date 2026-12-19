from hip_fit import *
def run(st):
    out=[]
    for seq in [18,27]:
        t=next(r for r in read(HERE/'routes.json') if r['seq']==seq)
        A=gather(st,t['moving']);B=gather(st,t['fixed'])
        maxes={}
        for z in np.r_[0.,np.arange(.1,3.1,.1),np.arange(3.5,50,.5),np.arange(50,110,1.)]:
            delta=np.array([0.,0.,-z])
            valid=np.all(np.minimum(st.high[A,None,:]+delta,st.high[B])-np.maximum(st.low[A,None,:]+delta,st.low[B])>0.,axis=2)
            for i,j in zip(*np.where(valid)):
                a,b=A[i],B[j]
                obj=st.body(a).translate(delta.tolist())^st.body(b)
                key=st.names[a]+' vs '+st.names[b]
                v=obj.volume()
                if v>maxes.get(key,{}).get('volume',1e-7): maxes[key]=dict(volume=v,z=z,box=obj.bounding_box())
        print(seq,maxes,flush=True)
        out.append(dict(seq=seq,maxes=maxes))
    (BASE/'hip_yaw.json').write_text(json.dumps(out,indent=1)+'\n')
if __name__=='__main__':run(BooleanStation())
