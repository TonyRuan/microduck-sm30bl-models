"""Rigid disassembly about each bolt pad center. No geometry modified."""
from hip_fit import *

def collide(st,ia,ib,pivot,d,rot,step):
    mov=st.solids[ia]
    r=Rotation.from_rotvec(rot*step).as_matrix()
    mov.setTransform(fcl.Transform(r,pivot-r@pivot+step*d))
    c=fcl.collide(mov,st.solids[ib],fcl.CollisionRequest(),fcl.CollisionResult())
    mov.setTransform(fcl.Transform())
    return c

def run(st):
    rnd=np.random.default_rng(12)
    results=[]
    for t in read(HERE/'routes.json'):
        seq=t['seq']
        if seq not in (16,17,18,19,25,26,27,28):continue
        a,b=t['blocked']['pair'];n=np.array(t['direction'])
        p=next(p for rec,p in ports() if rec==a and p['joint']==b.split('/')[0])
        pivot=np.array(p['center']);ia=st.names.index(a);ib=st.names.index(b)
        success=[]
        for k in range(1600):
            d=rnd.normal(size=3)
            if d@n<0:d*=-1
            if k%4==0:d=n.copy()
            d/=np.linalg.norm(d)
            rot=rnd.normal(size=3)
            rot*=np.radians([1.,2.,.5,4.,8.][k%5])/np.linalg.norm(rot)
            if collide(st,ia,ib,pivot,d,rot,.15):continue
            success.append(dict(direction=d.tolist(),rotvec_per_mm=rot.tolist(),first_collision=next((step for step in [.05,.25,.5,1.,2.,3.,5.,8.,12.,16.,20.] if collide(st,ia,ib,pivot,d,rot,step)),None)))
        rec=dict(seq=seq,bridge=a,other=b,center_mm=pivot.tolist(),probes=1600,count_free_015=len(success),count_free_1=sum(1 for s in success if (s['first_collision'] or 99)>1.),best=sorted(success,key=lambda s:-(s['first_collision'] or 99))[:4])
        print(rec,flush=True);results.append(rec)
    (BASE/'hip_paths.json').write_text(json.dumps(results,indent=1)+'\n')
if __name__=='__main__':run(BooleanStation())
