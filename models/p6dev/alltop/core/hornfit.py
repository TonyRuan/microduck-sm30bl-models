from horn import *
from scipy.spatial import ConvexHull
def shroud(side,extend=.66):
    n,c,lim=params(side)
    assert np.allclose(n[1],[1,0,0])
    h=xr(side)
    x0=h[:,0].min()-extend;x1=h[:,0].max()+extend
    R=(h[:,1].max()+extend)/np.cos(np.pi/72)
    u=np.arange(72)*(np.pi/36)
    v=np.vstack([np.c_[np.full(len(u),x),c[1,1]+R*np.cos(u),c[1,2]+R*np.sin(u)] for x in [x0,x1]])
    return tm.Trimesh(v,process=False).convex_hull
def sweep(side,extend=.66):
    n,c,lim=params(side);m=shroud(side,extend)
    pts=np.vstack([(m.vertices-c[0])@Rotation.from_rotvec(n[0]*np.radians(yaw)).as_matrix().T+c[0]for yaw in np.linspace(*lim[0],25)])
    return solid(tm.convex.convex_hull(pts))
def generate():
    src=D/'trials/trunk_100';info=read(src/'spec.json');old=tm.load(src/'cad.stl');b=solid(old)
    for extra in [.66,.68,.70,.72,.75,.78]:
        g=b
        for side in ['left','right']:g-=sweep(side,extra)
        m=clean(mesh(max(g.decompose(),key=lambda u:u.volume())),Tmap)
        u=asstl(m);v=asstl(m.copy().apply_transform(Tmap))
        print('removed',extra,b.volume()-u.volume,u.is_volume,v.is_volume,flush=True)
        if not(u.is_volume and v.is_volume and u.body_count==v.body_count==1):continue
        if abs((solid(u)-b).volume())>.005:continue
        dest=D/'trials/trunk_101';dest.mkdir(exist_ok=True)
        m.export(dest/'cad.stl');m.apply_transform(Tmap).export(dest/'print.stl')
        info.update(horn_clearance=dict(radial_and_axial_extra=extra,removed_mm3=b.volume()-u.volume),volume=float(u.volume))
        (dest/'spec.json').write_text(json.dumps(info,indent=2,default=lambda q:q.tolist()))
        return
    raise RuntimeError('no sweep candidate')
if __name__=='__main__':generate()
