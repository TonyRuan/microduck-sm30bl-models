"""Map the physical density isocontours into one-sided through-wall cutters."""
from domain import *
from skimage.measure import find_contours
from scipy.ndimage import gaussian_filter
from functools import lru_cache
@lru_cache(None)
def exact(side,a):
    m=original(side);t=m.triangles
    # Projection of outward-facing skin, avoid cutouts and bosses.
    q=t[(m.face_normals[:,a]>.37)&(t[:,:,a].min(1)>lo[a]-.1)]
    pol=shp.polygons(q[:,:,[i for i in range(3) if i!=a]])
    return shp.union_all(pol).buffer(.08).buffer(-.08)
@lru_cache(None)
def layout(side):
    f='body_'+side+'.stl'
    p=tm.load(P/'P6B_FDM/print'/f,process=False)
    b=tm.load(P/'P6C/P6/simulation/assets'/f,process=False)
    A=np.column_stack([b.vertices,np.ones(len(b.vertices))]);T=np.linalg.lstsq(A,p.vertices,rcond=None)[0]
    assert np.linalg.norm(A@T-p.vertices,axis=1).max()<1e-5
    print_to_sim=np.linalg.inv(np.column_stack([T,[0,0,0,1]]).T)
    if side=='R':print_to_sim[1]*=-1.
    p.process()
    return p,print_to_sim
def asman(m):
    a=md.Manifold(md.Mesh64(np.ascontiguousarray(m.vertices),np.ascontiguousarray(m.faces,dtype=np.uint64)))
    assert a.status()==md.Error.NoError
    return a
def cutter(p,a):
    w=tm.creation.extrude_polygon(p,height=35,engine='manifold');w.apply_translation([0,0,lo[a]])
    T=np.eye(4);T[:3,:3]=np.eye(3)[[[2,0,1],[0,2,1],[0,1,2]][a]]
    return asman(w.apply_transform(T))
def windows(side,data,threshold=0.50,margin=2.6,r=2.6):
    for a in range(3):
        ids=data[f'ids{a}'];u,v=[data[k+str(a)]for k in 'uv']
        rho=np.where(ids>=0,data['density'][-1][ids],1)
        d=gaussian_filter(rho,.75)
        shape=Polygon()
        for c in find_contours(d,threshold):
            if len(c)<4:continue
            q=Polygon(c+np.array([u[0,0],v[0,0]])).buffer(0)
            shape=shape.symmetric_difference(q)
        smooth=shape.intersection(exact(side,a).buffer(-margin)).difference(blocker(side,a).buffer(.55))
        radius=4.0 if a==2 else r
        smooth=smooth.buffer(-radius).buffer(radius-.1).buffer(1.8).buffer(-1.8).difference(blocker(side,a).buffer(.55))
        for q in shp.get_parts(smooth):
            if q.area<37 or q.interiors:continue
            q=q.simplify(.15).buffer(-.9).buffer(.89).simplify(.046)
            if not q.is_empty and q.geom_type=='Polygon' and q.area>=35:yield a,q
def export(side,frac,thresh,tag,margin=2.6,r=2.6):
    data=np.load(D/f'{side}_{frac}.npz');p,T=layout(side)
    stock=asman(p)
    cuts=[];meta=[]
    for a,q in sorted(windows(side,data,thresh,margin,r),key=lambda pair:-pair[1].area):
        c=cutter(q,a).transform(np.linalg.inv(T)[:3]);ex=cutter(q.buffer(2.1),a).transform(np.linalg.inv(T)[:3])
        cut=stock^c
        thick=stock-ex
        gap=min([(stock^f).min_gap(cut,6) for f in cuts]+[6])
        valid=len(cut.decompose())==1 and (stock-c).genus()==stock.genus()+1 and len(thick.decompose())==1 and thick.genus()==stock.genus()+1 and gap>=3 and q.intersection(blocker(side,a)).area<1e-6
        print(a,q.bounds,round(q.area,1),int(cut.volume()),'guard',valid,gap,len(cut.decompose()),(stock-c).genus()-stock.genus(),len(thick.decompose()),thick.genus()-stock.genus(),q.intersection(blocker(side,a)).area,flush=True)
        if not valid:continue
        cuts.append(c)
        meta.append(dict(projection=a,contour=list(q.exterior.coords),area=q.area,removed=cut.volume(),gap=gap))
    new=stock-md.Manifold.batch_boolean(cuts,md.OpType.Add)
    assert new.status()==md.Error.NoError
    t=new.to_mesh64()
    out=tm.Trimesh(t.vert_properties,t.tri_verts)
    assert out.is_volume and out.body_count==1 and np.allclose(out.bounds,p.bounds,atol=1e-5)
    dest=D/tag;dest.mkdir(exist_ok=True);fn=dest/f'body_{side}.stl'
    out.export(fn)
    out=tm.load(fn)
    assert out.is_volume and out.body_count==1 and np.allclose(out.bounds,p.bounds,atol=1e-5)
    rep=dict(sha256=hashlib.sha256(fn.read_bytes()).hexdigest(),old_mm3=p.volume,new_mm3=out.volume,removed_pct=100*(1-out.volume/p.volume),bounds=out.bounds.tolist(),watertight=out.is_watertight,volumes=out.body_count,genus_change=(p.euler_number-out.euler_number)//2,added_mm3=(asman(out)-stock).volume())
    assert abs(rep['added_mm3'])<.09 and rep['genus_change']==len(cuts)
    print(side,tag,rep,flush=True)
    rep.update(physical_isovalue=thresh,active_fraction=frac,edge_margin=margin,smoothing=r,openings=meta)
    fn.with_suffix('.json').write_text(json.dumps(rep,indent=1,default=lambda q:q.item())+'\n')
    return out.apply_transform(T)
if __name__=='__main__':
 for s in 'LR':export(s,float(sys.argv[1]),float(sys.argv[2]),sys.argv[3],*map(float,sys.argv[4:]))
