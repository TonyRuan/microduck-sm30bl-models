from design import *
from scipy.ndimage import gaussian_filter,distance_transform_edt
from skimage.measure import find_contours
from shapely import affinity
def carve(shapes,a,l,r):
 out=[]
 for q in shapes:
  m=tm.creation.extrude_polygon(q,r-l,engine='manifold')
  m.apply_translation([0,0,l])
  t=np.eye(4);t[:3,:3]=np.eye(3)[[[2,0,1],[0,2,1],[0,1,2]][a]]
  out.append(solid(m.apply_transform(t)))
 return out
def patches(k,data,t):
 h=float(data['h'])
 for i,(a,l,r,allowed) in enumerate(area(k)):
  xy=data[f'map{i}'];p=xy[:,:2];p0=p.min(0)-h*4;uv=np.rint((p-p0)/h).astype(int)
  vals=np.full(uv.max(0)+5,np.nan)
  vals[tuple(uv.T)]=data['rho'][-1,xy[:,2].astype(int)]
  vals=vals[tuple(distance_transform_edt(np.isnan(vals),return_distances=False,return_indices=True))]
  vals=gaussian_filter(vals,.63)
  vals[[0,-1]]=1;vals[:,[0,-1]]=1
  q=sh.Polygon()
  for z in find_contours(vals,t):
   if len(z)>3:q=q.symmetric_difference(sh.Polygon(z*h+p0).buffer(0))
  q=q.intersection(allowed)
  if k!=1:q=q.intersection(affinity.scale(q,xfact=-1,origin=(0,0)).buffer(.01))
  rad=1.28 if k<4 else .95
  # discard unprintably narrow strips, avoid small island notches
  q=q.buffer(-rad).buffer(rad).buffer(.94).buffer(-.94).intersection(allowed).buffer(-.67).buffer(.67)
  shapes=[sh.Polygon(s.exterior).simplify(.055)for s in sh.get_parts(q)if s.area>=6.5 and s.geom_type=='Polygon' and allowed.buffer(.03).covers(sh.Polygon(s.exterior))]
  shapes=[s for s in shapes if s.area>0 and all(s==j or j.distance(s)>1.8 or s.area>j.area for j in shapes)]
  if shapes:
   yield from carve(shapes,a,l,r)
   if k==1:yield from carve(shapes,a,-r,-l)
def proposal(k,data,t,out):
 m=blank(k);b=solid(m);s=solid(old(k))
 cuts=list(patches(k,data,t))
 w=b-md.Manifold.batch_boolean(cuts,md.OpType.Add) if cuts else b
 n=mesh(w);assert np.max(abs(m.bounds-n.bounds))<1e-4
 a=keys[k];d=D/'trials'/out;pr=d/'print';pr.mkdir(exist_ok=True,parents=True)
 n.export(d/(a+'.stl'));T=read(P.parent/'compact_small/outputs/joint/print/print_placement.json')[a]['local_to_print']
 n.copy().apply_transform(T).export(pr/(a+'.stl'));assert tm.load(pr/(a+'.stl')).is_volume
 r=dict(tag=out,windows=(m.euler_number-n.euler_number)//2,stock_mm3=m.volume,old_mm3=s.volume(),new_mm3=n.volume,backfilled_mm3=(b-s).volume(),restored_mm3=(w-s).volume(),removed_mm3=(s-w).volume())
 print(k,out,r['windows'],'mm3',round(s.volume()-n.volume),round(r['restored_mm3']),flush=True)
 (d/f'{k}.json').write_text(json.dumps(r,indent=1))
if __name__=='__main__':
 for k in [1,2,3,4]:
  for key in ['']+(['high'] if k in [1,2] else []):
   data=np.load(D/key/f'{k}.npz')
   for t in [.12,.22,.34,.48,.64,.83]:
    try:proposal(k,data,t,key+str(round(t*100)))
    except Exception as exc:print('FAIL',k,t,exc)
