from domain import *
from scipy.ndimage import gaussian_filter
from skimage.measure import find_contours
from functools import lru_cache
import io
@lru_cache(None)
def full(k):return solid(stock(k))
@lru_cache(None)
def project(k,a):
    # exact projected boundary offset, without treating internal cavities as solid
    view=full(k).transform(np.eye(3,4)[[[1,2,0],[2,0,1],[0,1,2]][a]])
    shape=Polygon()
    for r in view.project().to_polygons():
        if len(r)<3:continue
        if a==1:r=r[:,::-1]
        shape=shape.symmetric_difference(Polygon(r).buffer(0))
    if k=='rear_tray':
        # protect the uprights, strap and shelf attachment strips
        q=view.slice(27).to_polygons()
        protect=shp.union_all([Polygon(r[:,::-1]).buffer(1.2)for r in q])
        shape=shape.intersection(shp.box(-115,127,-44,213)).difference(protect)
    return shape.buffer(.08).buffer(-.08)
def windows(k,t):
    f=np.load(D/f'{k}.npz');dx=options(k)[0]
    for a in range(3):
        if f'ids{a}' not in f:continue
        ids=f[f'ids{a}'];u,v=[f[s+str(a)] for s in 'uv']
        rho=np.where(ids>=0,f['density'][-1][ids],1)
        d=gaussian_filter(rho,.46)
        shape=Polygon()
        for c in find_contours(d,t):
            if len(c)<4:continue
            q=Polygon(c*dx+np.array([u[0,0],v[0,0]])).buffer(0)
            shape=shape.symmetric_difference(q)
        margin={'trunk':2.9,'rear_tray':2.65}.get(k,2.55)
        radius={'trunk':2.25,'rear_tray':1.95}.get(k,1.7)
        bound=project(k,a).buffer(-margin)
        shape=shape.intersection(bound).buffer(-radius).buffer(radius).buffer(1.67).buffer(-1.67).intersection(bound)
        if k=='trunk' and a==0:shape=shape.intersection(shp.box(-40,200.5,40,219.))
        if k=='trunk' and a==1:shape=shape.intersection(shp.box(-50,125,66,197.))
        for q in shp.get_parts(shape):
            if q.area<22:continue
            q=q.simplify(.14).buffer(-1.4).buffer(1.38).simplify(.045)
            if q.is_empty or q.geom_type!='Polygon' or q.area<22:continue
            if q.interiors:q=Polygon(q.exterior)
            yield a,q
def tool(k,a,q):
    if k=='trunk'and a==0:return cutter(q,a,-56,-20.4)
    if k=='rear_tray':
        # no partial-depth pockets or trapped bottom skins
        p=cutter(q,1,22.,25.75)
        return p+p.mirror([0,1,0])
    return cutter(q,a)
def split(o):return sorted(o.decompose(),key=lambda u:-abs(u.volume()))
def asstl(m):return tm.load(io.BytesIO(m.export(file_type='stl')), file_type='stl')
def clean(m,T):
    # Collapse only zero-length float32 edges in *either* coordinate system
    # on their common index graph before writing paired STL meshes.
    for _ in range(3):
        for v in [m.vertices,tm.transform_points(m.vertices,T)]:
            _,j,inv=np.unique(np.array(v,np.float32),axis=0,return_index=True,return_inverse=True)
            if len(j)==len(v):continue
            f=j[inv][m.faces];a,b,c=f.T
            m=tm.Trimesh(m.vertices,f[(a!=b)&(b!=c)&(a!=c)])
            m.remove_unreferenced_vertices()
    _,j,n=np.unique(np.sort(m.faces,axis=1),axis=0,return_inverse=True,return_counts=True)
    m.update_faces(n[j]==1);m.remove_unreferenced_vertices()
    return m
def trim_pinches(c,T):
    from keel import pin
    for i in range(5):
        m=clean(mesh(c),T)
        if m.is_volume:return m
        edges=m.vertices[m.edges_unique[np.flatnonzero(np.bincount(m.edges_unique_inverse)>2)]]
        if not len(edges):break
        punches=[]
        for start,end in edges:
            d=end-start;l=np.linalg.norm(d);r=.071+i*.02
            punches.append(pin(r,start,d/l,-r,l+r))
        c=split(c-combine(punches))[0]
    return m
def emit(k,t,save=True,levels=None,tag=None):
    o=full(k);cuts=[];areas=[];polys=[]
    contours=list(windows(k,t))
    if levels:
        assert k=='trunk' and len(contours)==len(levels)
        contours=[min([(i,r)for i,r in windows(k,level)if i==a],key=lambda item:item[1].centroid.distance(q.centroid))for (a,q),level in zip(contours,levels)]
        for i,(a,q) in enumerate(contours):
            for j,r in contours[:i]:
                if a==j:assert q.distance(r)>2.45,(i,q.distance(r))
        entry_levels=levels
    for a,q in sorted(contours,key=lambda pair:-pair[1].area):
        c=tool(k,a,q)
        v=(o^c).volume()
        if v<95:continue
        cuts.append(c);areas.append((a,round(q.area,2),int(v)));polys.append(dict(axis=int(a),vertices=np.array(q.exterior.coords).tolist()))
    if not cuts:print(k,t,'no cut');return
    p=o-combine(cuts);parts=split(p)
    out=parts[0]
    v=[round(w.volume(),3) for w in parts[1:]]
    xfm=align(k);entry={}
    for tol in (0,.00015,.0007,.003,.008,.02):
        c=out if not tol else out.simplify(tol)
        m=mesh(c)
        if k=="trunk":m=trim_pinches(c,xfm)
        sim=asstl(m);pr=asstl(m.copy().apply_transform(xfm))
        if sim.is_volume and pr.is_volume and sim.body_count==pr.body_count==1 and solid(sim).status()==solid(pr).status()==md.Error.NoError:break
    else:print(k,t,'FAIL STL',flush=True);return
    entry.update(key=k,local_levels=levels,threshold=t,windows=areas,polygons=polys,isolated_removed_mm3=v,stl_tolerance_mm=tol,volume=sim.volume,old=orig(k).volume,restored_volume=stock(k).volume,genus_delta=c.genus()-o.genus(),print_transform=xfm.tolist())
    print(k,t,len(cuts),c.genus()-o.genus(),round(sim.volume),round(100*(1-sim.volume/entry['old']),2),tol,len(v),round(sum(v)),[a[-1]for a in areas],flush=True)
    if save:
        path=D/'trials'/f'{k}_{tag or int(round(t*100)):02d}';path.mkdir(exist_ok=True,parents=True)
        m.export(path/'cad.stl');m.apply_transform(xfm).export(path/'print.stl')
        (path/'spec.json').write_text(json.dumps(entry,indent=1,default=float))
    return entry
if __name__=='__main__':
    for k in sys.argv[1:]:
        for t in ([.52,.66,.80]if k in keys[:2]else [.18,.36,.55]):
            emit(k,t)
