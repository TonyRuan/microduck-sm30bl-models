"""Parametric windowed body shells, millimetres in assembly frame.
Build after frame.py, using P6B_FDM and P6C folders at ../../.
"""
from frame import *
from shapely.geometry import MultiPoint
def cut(norm,points,r,lo,hi):
    # round convex profile from its fillet centres
    poly=MultiPoint(points).convex_hull.buffer(r,quad_segs=12)
    ring=np.array(poly.exterior.coords)[:-1]
    pts=np.vstack([np.column_stack([ring,np.full(len(ring),q)])for q in (lo,hi)])
    return tm.convex.convex_hull(pts[:,[[2,0,1],[0,2,1],[0,1,2]][norm]])
def windows(style):
    # cast through one wall only. Areas of elevated strain energy kept.
    if style=='guarded':
        return [
            cut(2,[(-60.3,13.3),(-39.7,13.3),(-40.3,16.9),(-60.3,16.9)],3.55,221.,245.),
            cut(2,[(-35.7,32.5),(-16.9,32.5),(-16.9,37.4),(-33.,37.4)],3.4,220.,243.),
            cut(0,[(7.8,180.),(8.7,180.4),(9.4,191.7),(7.8,192.1)],3.55,21.,44.),
            cut(1,[(-44.,224.6),(-18.,224.6),(-18.,225.4),(-44.,226.2)],2.6,41.,60.),
            cut(1,[(-50.,196.),(-41.,196.),(-41.,203.),(-43.,203.)],3.0,41.,60.)]
    assert style=='open'
    cutters=[]
    cutters.append(cut(2,[(-60.,8.6),(-39.8,8.6),(-40.2,16.3),(-60.3,16.3)],3.75,221.,245.))
    cutters.append(cut(2,[(-35.7,32.5),(-16.9,32.5),(-16.9,37.4),(-33.,37.4)],3.4,220.,243.))
    cutters.append(cut(0,[(8.4,182.1),(15.1,183.2),(16.9,191.),(8.4,191.5)],4.,21.,44.))
    cutters.append(cut(1,[(-44.,224.6),(-18.,224.6),(-18.,225.4),(-44.,226.2)],2.6,41.,60.))
    cutters.append(cut(1,[(-52.,196.),(-41.,197.),(-41.,203.),(-46.,203.)],3.0,41.,60.))
    return cutters
def asman(m):
    a=md.Manifold(md.Mesh64(np.ascontiguousarray(m.vertices),np.ascontiguousarray(m.faces,dtype=np.uint64)))
    assert a.status()==md.Error.NoError
    return a
def mk(style,side,export=False):
    f='body_'+side+'.stl'
    p=tm.load(P/'P6B_FDM/print'/f,process=False)
    b=tm.load(P/'P6C/P6/simulation/assets'/f,process=False)
    A=np.column_stack([b.vertices,np.ones(len(b.vertices))])
    T=np.linalg.lstsq(A,p.vertices,rcond=None)[0]
    assert np.linalg.norm(A@T-p.vertices,axis=1).max()<1e-5
    print_to_sim=np.linalg.inv(np.column_stack([T,[0,0,0,1]]).T)
    if side=='R':print_to_sim[1]*=-1.
    p.process(); stock=asman(p)
    cuts=[asman(w.apply_transform(np.linalg.inv(print_to_sim))) for w in windows(style)]
    new=stock-md.Manifold.batch_boolean(cuts,md.OpType.Add)
    assert new.status()==md.Error.NoError
    t=new.to_mesh64()
    out=tm.Trimesh(t.vert_properties,t.tri_verts)
    assert out.is_volume and out.body_count==1 and np.allclose(out.bounds,p.bounds,atol=1e-5)
    dest=D/style
    dest.mkdir(exist_ok=True)
    fn=(D.parent/'models' if export else dest)/f
    out.export(fn)
    out=tm.load(fn)
    assert out.is_volume and out.body_count==1 and np.allclose(out.bounds,p.bounds,atol=1e-5)
    rep=dict(sha256=hashlib.sha256(fn.read_bytes()).hexdigest(),old_mm3=p.volume,new_mm3=out.volume,removed_pct=100*(1-out.volume/p.volume),bounds=out.bounds.tolist(),watertight=out.is_watertight,volumes=out.body_count,genus_change=(p.euler_number-out.euler_number)//2,added_mm3=(asman(out)-stock).volume())
    assert abs(rep['added_mm3'])<.01 and rep['genus_change']==len(cuts)
    print(side,style,rep,flush=True)
    (dest/(f+'.json')).write_text(json.dumps(rep,indent=2,default=lambda q:q.item())+'\n')
    out.apply_transform(print_to_sim)
    if not export:
        att=dest/'assembly';att.mkdir(exist_ok=True)
        sim=out.copy()
        if side=='R':sim.apply_scale([1,-1,1])
        sim.export(att/f)
    return out
if __name__=='__main__':
    style=sys.argv[1]
    for side in ['L','R']:
        m=mk(style,side,'--release' in sys.argv)
        for dx in map(float,[s for s in sys.argv[2:] if s!='--release']):run(style,side,m,dx)
