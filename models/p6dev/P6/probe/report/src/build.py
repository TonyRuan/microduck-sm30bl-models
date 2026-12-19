from design import *
release=root
root=report/'rebuilt'
def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def make_one(k):
 src=P/f'simulation/assets/{k}.stl';pr=P/f'print/{k}.stl'
 a=tm.load(src);b=tm.load(pr)
 x=a.triangles.reshape(-1,3);y=b.triangles.reshape(-1,3)
 u,z,v=np.linalg.svd((x-x.mean(0)).T@(y-y.mean(0)));r=u@v;t=y.mean(0)-x.mean(0)@r
 assert np.max(abs(x@r+t-y))<1e-5 and np.linalg.det(r)>.99
 T=np.eye(4);T[:3,:3]=r.T;T[:3,3]=t
 filler=pad(k).transform(transform(k)[:3].tolist())
 new=mesh((shape(a)+filler).simplify(0.000035))
 cad=root/f'cad/{k}.stl';prt=root/f'print/{k}.stl'
 new.export(cad);o=tm.load(cad)
 assert o.is_volume and o.euler_number==a.euler_number and o.body_count==1
 p=o.copy().apply_transform(T)
 T[:3,3]-=p.bounds[0]
 p.apply_translation(-p.bounds[0]);p.export(prt);p=tm.load(prt)
 assert p.is_volume and p.body_count==1 and p.euler_number==a.euler_number
 err=cKDTree(p.vertices).query(tm.transform_points(o.vertices,T))[0].max()
 s=mesh(filler).apply_transform(T)
 info=dict(key=k,stock_sha256=sha(src),cad_sha256=sha(cad),print_sha256=sha(prt),com_cad_mm=o.center_mass,unit_inertia_m2=o.moment_inertia/o.volume*1e-6,print_transform_mm=T,print_extents_mm=p.extents,stock_extents_mm=b.extents,added_volume_mm3=o.volume-a.volume,cad_to_print_error_mm=err,stop_bounds_print_mm=s.bounds)
 (root/f'{k}.json').write_text(json.dumps(info,indent=2,default=lambda a:a.tolist())+'\n')
 expected=json.loads((release/f'{k}.json').read_text())
 assert all(info[f]==expected[f] for f in ('cad_sha256','print_sha256','stock_sha256')),k
 print(k,'matched')
if __name__=='__main__':
 for f in ('cad','print','checks'):(root/f).mkdir(exist_ok=True,parents=True)
 for k in config:make_one(k)
