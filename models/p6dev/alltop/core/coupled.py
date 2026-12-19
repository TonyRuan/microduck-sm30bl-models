from horncheck import *
def shell(side,name,t=.53):
    q=component(side,name);axis,c,lim=params(side);v=q.convex_hull.vertices
    # Cover every roll-yaw pair at <= 3 degrees, with chord interpolation and radius extension.
    y,r=[np.linspace(lo,hi,int(np.ceil((hi-lo)/3.0))+1) for lo,hi in lim]
    A=Rotation.from_rotvec(axis[0]*np.radians(y[:,None])).as_matrix();B=Rotation.from_rotvec(axis[1]*np.radians(r[:,None])).as_matrix()
    cloud=np.einsum('aij,bj->abi',B,v-c[1]).reshape(-1,3)+c[1]
    u=tm.convex.convex_hull(cloud).vertices
    x=np.einsum('aij,bj->abi',A,u-c[0]).reshape(-1,3)+c[0]
    h=tm.convex.convex_hull(x).vertices
    offsets=tm.creation.icosphere(subdivisions=1,radius=t).vertices
    return solid(tm.convex.convex_hull((h[:,None]+offsets[None]).reshape(-1,3)))
def create(tag,t,front_only=False):
    o=solid(base('101'));b=o
    for side in ['left','right']:
        for name in ['cheek','fork']:
            c=shell(side,name,t)
            if name=="fork" and front_only:c=c.trim_by_plane([1,0,0],25.)
            i=b^c
            print(tag,side,name,round(i.volume()),np.round(i.bounding_box(),1),flush=True)
            b=b-c
    bits=sorted(b.decompose(),key=lambda k:-k.volume())
    m=clean(mesh(bits[0]),Tmap)
    u=asstl(m);v=asstl(m.copy().apply_transform(Tmap))
    print(tag,t,'uid',u.is_volume,v.is_volume,u.body_count,v.body_count,len(bits),u.volume,'delta',o.volume()-u.volume,'added',(solid(u)-o).volume(),flush=True)
    if not(u.is_volume and v.is_volume and u.body_count==v.body_count==1):return
    dest=D/'trials'/f'trunk_{tag}';dest.mkdir(exist_ok=True)
    m.export(dest/'cad.stl');m.apply_transform(Tmap).export(dest/'print.stl')
    info=read(D/'trials/trunk_101/spec.json')
    info.update(coupled=dict(extra=t,front_only=front_only,removed_mm3=o.volume()-u.volume),volume=float(u.volume))
    (dest/'spec.json').write_text(json.dumps(info,indent=2,default=lambda q:q.tolist()))
if __name__=='__main__':
 for i,t in enumerate([.605,.35,.21]):create(102+i,t)
 for i,t in enumerate([.60,.565,.61,.49,.43]):create(105+i,t,True)
 for i,t in enumerate([.61,.63,.58,.54]):create(110+i,t)
