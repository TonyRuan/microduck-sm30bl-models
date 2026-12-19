"""Check positive-volume overlap and a split-installation option."""
from hip_fit import *
def run(st):
    out=[]
    idx=st.names.index
    for t in read(HERE/'routes.json'):
        seq=t['seq']
        if seq not in (16,17,18,19,25,26,27,28):continue
        a,b=t['blocked']['pair'];n=np.array(t['direction'])
        A=st.body(idx(a));B=st.body(idx(b))
        values={str(z):(A.translate((z*n).tolist())^B).volume() for z in (0,.05,.2,.5,1.,3.,6.,10.,16.)}
        row=dict(seq=seq,bridge=a,other=b,axial_mm3=values)
        if seq in [18,27]:
            fork=st.body(idx(b.split('/')[0]+'/F02_moving_fork'))
            Z=[0.,.1,.5,1.,1.5,2.,3.,4.,5.,6.,8.,10.,15.,20.,25.,30.,35.,40.,45.,50.,55.,60.,65.,70.,80.,90.,100.]
            row['split_yaw_max_mm3']={
                'bridge_from_fork_axial':max((A.translate((z*n).tolist())^fork).volume() for z in Z),
                'cheek_from_bridge_down':max((B.translate([0.,0.,-z])^A).volume() for z in Z),
                'both_from_bridge_up':max((A.translate([0.,0.,-z])^(B+fork)).volume() for z in Z)}
        print(row,flush=True);out.append(row)
    (BASE/'hip_volume.json').write_text(json.dumps(out,indent=1)+'\n')
if __name__=='__main__':run(BooleanStation())
