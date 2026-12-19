from coupled import *
def run(tag):
    d=D/'trials'/f'trunk_{tag}'
    out={}
    for prefix in ['cad','print']:
        m=tm.load(d/(prefix+'.stl'))
        if prefix=='print':m.apply_transform(np.linalg.inv(Tmap))
        obj=solid(m);origb=solid(orig('trunk'))
        loss=max(abs(((origb^p)-(obj^p)).volume())+abs(((obj^p)-(origb^p)).volume())for p,q in hardware('trunk'))
        entry=max(abs((obj^q).volume())for p,q in hardware('trunk'))
        r=out[prefix]=dict(ports_xor_mm3=loss,entry=entry,neck=axis_clearance(m),plugs=check(m))
        print(tag,prefix,loss,entry,flush=True)
        for side in ['left','right']:
            v=r[side]=dict(horn=tally(m,side,'full_rotation',.1,True))
            for key in ['cheek','fork']:
                # The fork is long, so use an adaptive clearance bound in each
                # grid cell if a global half-step angular estimate is insufficient.
                a=v[key]=tally(m,side,key,.5,True);c=params(side)[1];verts=component(side,key).vertices
                droll=np.linalg.norm(verts[:,1:]-c[1,1:],axis=1).max()
                dyaw=np.hypot((verts[:,0]-c[0,0]),np.linalg.norm(verts[:,1:]-c[1,1:],axis=1)).max()
                a['lower_bound']=a['min_gap_mm']-np.deg2rad(.25)*(droll+dyaw)
                print(side,key,a,flush=True)
    (d/'coupled_check.json').write_text(json.dumps(out,indent=2,default=lambda q:q.tolist()))
if __name__=='__main__':run(int(sys.argv[1]))
