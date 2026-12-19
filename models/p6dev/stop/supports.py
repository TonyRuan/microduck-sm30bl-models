from design import *
from shapely import MultiPoint,contains_xy
results=[]
for k in config:
 m=tm.load(root/f'print/{k}.stl');meta=json.loads((root/f'{k}.json').read_text())
 T=np.array(meta['print_transform_mm'])
 a=mesh(pad(k)).apply_transform(transform(k)).apply_transform(T)
 footprint=MultiPoint(a.vertices[:,:2]).convex_hull.buffer(.25)
 rows=np.array(json.loads((root/f'tmp/{k}.json').read_text()))
 xy=.5*(rows[:,1:3]+rows[:,3:5])-110.+m.extents[:2]/2
 z=.2*rows[:,0]+.1;sel=contains_xy(footprint,*xy.T)&(z<a.bounds[0,2])
 p=np.column_stack((xy[sel],z[sel]))
 dirs=np.vstack((np.eye(3),-np.eye(3)))
 n=np.column_stack([~m.ray.intersects_any(p,np.tile(d,(len(p),1))) for d in dirs])
 print(k,len(p),p.min(0),p.max(0),n.sum(0),np.sum(~n.any(1)),flush=True)
 results.append(dict(part=k,n_segments=len(p),bounds_mm=[p.min(0),p.max(0)],open_axes_counts=n.sum(0),all_axes_blocked=int(np.sum(~n.any(1))),first_layer_untouched=bool(a.bounds[0,2]>.2)))
(root/'report/supports.json').write_text(json.dumps(results,default=lambda a:a.tolist(),indent=2))
