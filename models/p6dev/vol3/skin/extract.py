"""3D density isosurface, supported ends only; no through-wall tied variables."""
from model import *
from skimage.measure import marching_cubes
from scipy import ndimage as nd
def shoal(k):
    d=np.load(D/f'{k}.npz')
    v=d['cells'];sel=d['free'];h=float(d['h'])
    low=v[sel].min(0)-6;high=v[sel].max(0)+7
    weight=np.zeros(high-low)
    rho=np.ones(len(v));rho[sel]=d['rho'][-1]
    use=((v>=low)&(v<high)).all(1)
    I=tuple((v[use]-low).T);weight[I]=1.
    values=np.zeros_like(weight);values[I]=rho[use]
    dist,idx=nd.distance_transform_edt(1-weight,return_indices=True)
    # Extend the smoothly filtered 3D local field just outside surfaces to allow open windows.
    vals=values[tuple(idx)]
    support=nd.gaussian_filter(weight,.75)
    field=nd.gaussian_filter(values,.75)/np.maximum(support,1e-7)
    field=0.65*field+.35*vals
    field=np.maximum(field,np.clip((dist-1.6)/1.65,0.,1.))
    field=nd.gaussian_filter(field,.44)
    return field,d['origin']+(low+.5)*h,h
def iso(field,org,h,threshold,rad):
    # Morphology in XYZ to avoid knife edges, followed by subcell density extraction.
    f=field
    if rad>0:
        q=np.indices((3,3,3))-1
        sph=(q*q).sum(0)<=rad**2
        v=nd.grey_opening(-f,footprint=sph)
        f=-nd.grey_closing(v,footprint=sph)
        f=nd.gaussian_filter(f,.53)
    verts,faces,_,_=marching_cubes(f,level=threshold,allow_degenerate=False)
    m=tm.Trimesh(verts.astype(float)*h+org,faces)
    if m.volume<0:m.invert()
    o=solid(m)
    # Suppress small disconnected cutter fragments
    return M.batch_boolean([p for p in o.decompose()if p.volume()>23],md.OpType.Add).simplify(.028)
def candidate(k,t,y,stock,base,info,paths):
    cutter=iso(*info,t,y)
    raw=stock-cutter
    parts=sorted(raw.decompose(),key=lambda p:p.volume(),reverse=True)
    retained=parts[0]
    assert retained.status()==md.Error.NoError
    lost=[round(p.volume(),4)for p in parts[1:]]
    a,T=layout(k)
    for tol in (.0002,.0008,.003,.008,.012):
        z=retained.simplify(tol)
        w=mesh(z)
        trial=[]
        for frame in [a,T]:
            m=w.copy().apply_transform(frame)
            m.vertices=np.asarray(m.vertices,dtype=np.float32)
            m.merge_vertices()
            m.update_faces((np.diff(np.sort(m.faces,axis=1),axis=1)>0).all(axis=1))
            m.remove_unreferenced_vertices()
            b=tm.load(tm.util.wrap_as_stream(m.export(file_type='stl')),file_type='stl')
            if not b.is_volume or not b.body_count==1:break
            trial.append(m)
        if len(trial)==2 and w.is_volume:break
    else:raise ValueError('bad STL')
    signatures={}
    for name,m in zip(['print','cad'],trial):
        fn=paths/name/(k+'.stl');fn.parent.mkdir(exist_ok=True,parents=True)
        fn.write_bytes(m.export(file_type='stl'));signatures[name]=hashlib.sha256(fn.read_bytes()).hexdigest()
    diff=(z-base)
    rec=dict(threshold=t,morph=y,estimated_mm3=z.volume(),pieces_removed=lost,genus=z.genus(),extra_mm3=diff.volume(),removed_mm3=(base-z).volume(),tolerance=tol,print_to_cad=(T@np.linalg.inv(a)).tolist(),sha256=signatures)
    save(paths/(k+'.json'),rec)
    print(k,t,y,round(z.volume()),z.genus(),round(rec['extra_mm3']),len(lost),sum(lost),tol,flush=True)
    return rec
def row(k,thresholds,y):
    b,o,t,r=plan(k)
    data=shoal(k)
    for a in thresholds:
        path=D/'trials'/str(round(a*100)+round(100*y)*100)
        try:candidate(k,a,y,t,b,data,path)
        except Exception as e:print(k,a,type(e).__name__,e,flush=True)
if __name__=='__main__':row(sys.argv[1],list(map(float,sys.argv[3:])),float(sys.argv[2]))
