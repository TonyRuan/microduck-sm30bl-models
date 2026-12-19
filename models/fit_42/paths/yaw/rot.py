from audit import *
def rotcheck(st,seq):
 A,B=membership(st,seq);name=st.names[A[0]];s=1 if seq==17 else -1
 C=np.array([40.738948,31.5*s,141.247952]);g=st.body(A[0])
 valid=[b for b in B if any(x in st.names[b] for x in ['moving_fork','moving_hardware','roll_pitch','drive_cheek'])]
 peaks={}
 for deg in np.arange(*((-14,22.1,.5) if s==1 else (-13,11.1,.5))):
    R=Rotation.from_rotvec([np.deg2rad(-deg),0.,0.]).as_matrix()
    shape=g.transform(np.c_[R,C-R@C].tolist())
    for key,v,box in hits(st,shape,np.array(valid)):
        if v>peaks.get(key,{}).get('mm3',1e-4):
            A=st.body(st.names.index(key)).transform(np.c_[R.T,C-R.T@C].tolist())
            note(peaks,key,v,(A^g).bounding_box(),deg)
 print(seq,peaks,flush=True)
if __name__=='__main__':
 st=Candidate()
 for i in (17,26):rotcheck(st,i)
