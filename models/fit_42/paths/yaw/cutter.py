from common import *
def frame(d):
    z=-np.array(d,dtype=float)
    z/=np.linalg.norm(z);x=np.array([0.,1.,0.]);x-=x@z*z;x/=np.linalg.norm(x);y=np.cross(z,x)
    return np.c_[np.stack([x,y,z]),np.zeros(3)]
def moves(side):
    return [-1.,side*.085,.066]
def probe(st,seq):
    A,B=membership(st,seq);a=A[0];s=st.body(a)
    T=frame(moves(1 if seq==17 else -1))
    t=s.transform(T.tolist())
    print(t.bounding_box(),flush=True)
    for b in B:
        f=st.body(b).transform(T.tolist())
        bounds=f.bounding_box();v=t ^ f.project().offset(.35).extrude(100.).translate([0,0,bounds[2]-.35])
        print(st.names[b], 'bounds',np.round(bounds,1),'cross', round(v.volume(),1),flush=True)
if __name__=='__main__':probe(StockStation(),17)
