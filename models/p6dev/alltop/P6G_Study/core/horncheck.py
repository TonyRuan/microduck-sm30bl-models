from hornfit import *
from functools import lru_cache
@lru_cache(None)
def base(key):
 return {'F':lambda:orig('trunk'),'100':lambda:tm.load('trials/trunk_100/cad.stl'),'101':lambda:tm.load('trials/trunk_101/cad.stl'),'101ipr':lambda:tm.load('trials/trunk_101/print.stl').apply_transform(np.linalg.inv(Tmap))}[key]()
def tally(m,side,name='horn',step=1.,distance=False,pairs=None):
    a=asfcl(m);axes,c,lim=params(side)
    horn=name=='full_rotation'
    q=shroud(side,0) if horn else component(side,name)
    u=asfcl(q);hits=[];low=1.e9;worst=None
    if pairs is None:
        y=np.linspace(*lim[0],round(np.ptp(lim[0])/step)+1)
        r=np.array([0.]) if horn or name=='case' else np.linspace(*lim[1],round(np.ptp(lim[1])/step)+1)
        pairs=np.array(np.meshgrid(y,r)).reshape(2,-1).T
    A,B=[Rotation.from_rotvec(n*np.radians(x[:,None])).as_matrix()for n,x in zip(axes,pairs.T)]
    R=A@B;t=c[0]+A@(c[1]-c[0])-R@c[1]
    for idx,(mat,off) in enumerate(zip(R,t)):
        u.setTransform(fcl.Transform(mat,off))
        if fcl.collide(a,u,fcl.CollisionRequest(),fcl.CollisionResult()):hits.append(idx)
        if distance:
            d=fcl.distance(a,u,fcl.DistanceRequest(),fcl.DistanceResult())
            if d<low:low=d;worst=pairs[idx]
    result=dict(checked=len(pairs),hits=len(hits),first_hit=pairs[hits[0]] if hits else None)
    if distance:
        ry=np.linalg.norm(np.cross(q.vertices-c[0],axes[0]),axis=1).max()
        err=ry*np.deg2rad(step/2)
        result.update(min_gap_mm=low,worst_pair=worst,lower_bound=low-err if horn else None)
    return result
def main():
    L=D.parent/'P6G_Sim/out/blind_new';files=[]
    for f in L.glob('*cad.json'):
        r=read(f);ix=r.get('hits',{}).get('trunk <> left_hip_roll/REF_SM30BL_horn')
        if ix:
            q=np.degrees(np.load(f.with_name(f.name.replace('_cad.json','.npz')))['qpos'][ix,7:9])
            files.append((f.name,q))
    cache=D/'horn_hit_frames.npz'
    if cache.is_file():
        pairs=np.vstack(list(dict(np.load(cache)).values()))
    else:
        pairs=np.vstack([p for _,p in files])
        np.savez_compressed(cache,**{f:p for f,p in files})
    out={}
    for key in ['101','101ipr','F','100']:
        m=base(key);q=out[key]={}
        q['observed']=tally(m,'left',pairs=pairs)
        print(key,'observed',q['observed'],flush=True)
        for side in ['left','right']:
            u=q[side]=tally(m,side,'full_rotation',.1,True)
            print(key,side,'envelope',u,flush=True)
    for key in ['101','F','100']:
        m=base(key)
        for side in ['left','right']:
            v=out[key][side]['actual_grid']={}
            for name in ['horn','cheek','fork','screws','case']:
                t=.5 if name=='horn' else 1.
                u=v[name]=tally(m,side,name,t)
                print(key,side,name,u,flush=True)
    (D/'horn_check.json').write_text(json.dumps(out,indent=2,default=lambda x:x.tolist()))
if __name__=='__main__':main()
