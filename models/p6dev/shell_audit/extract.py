"""Surface cuts generated from solver fields. Axial and oblique projections plus fixed masks."""
from solve import *
import cut as cutter
from base import guards
from cut import T,panel,plane_shapes,prism,pieces,sh,box,Polygon,find_contours
from scipy.ndimage import gaussian_filter,distance_transform_edt
def views(s):
 sign=1 if s=='L' else -1
 roof=np.diag([1.,sign,1.])
 flank=roof[[0,2,1]]
 yield 'plate',roof,344,350.8
 yield 'floor',roof,316,343.4
 yield 'roof',roof,394,440
 yield 'side',flank,32,85
 yield 'back',roof[[1,2,0]],-55,-19
 for i in [32,54]:
  a=np.radians(i);v=np.sin(a);u=np.cos(a)
  rot=np.array([[1.,0,0],[0,u,-v],[0,v,u]])@roof
  yield 'arch'+str(i),rot,362*u+37*v,430*u+85*v
def charts(s,m,v,rho,fix):
 for tag,rot,d0,d1 in views(s):
  lo0=(m.vertices@rot.T).min(0);hi0=(m.vertices@rot.T).max(0)
  lo=np.r_[np.floor(lo0[:2])-4,d0];hi=np.r_[np.ceil(hi0[:2])+4,d1]
  slab=(solid(m)^panel(rot,lo,hi)).transform(T(rot))
  silhouette=plane_shapes(slab.project().to_polygons()).buffer(0)
  wall=silhouette.buffer(-2.85)
  for h in [d0+.04,d1-.04]:wall=wall.difference(plane_shapes(slab.slice(h).to_polygons()).buffer(2.7))
  if tag=='plate':wall=wall.intersection(box(83.2,5.35,100.5,48))
  if tag in ('floor','roof'):wall=wall.intersection(box(-55,5.2,132,73))
  if tag=='back':wall=wall.intersection(box(5.2,300,78,432))
  if tag.startswith('arch'):wall=wall.intersection(box(-45,-450,130,500))
  u=v@rot.T
  wh=np.rint(hi[:2]-lo[:2]).astype(int)+1
  j=np.rint(u[:,:2]-lo[:2]).astype(int)
  valid=(u[:,2]>d0-.35)&(u[:,2]<d1+.35)
  size=tuple(wh[::-1]);r=np.full(size,-1.)
  np.maximum.at(r,(j[valid,1],j[valid,0]),rho[valid])
  dist,ij=distance_transform_edt(r<0,return_indices=True)
  r=r[tuple(ij)];r[dist>1.7]=1.
  force=np.zeros(size,bool);t=valid&fix;force[j[t,1],j[t,0]]=True
  f=gaussian_filter(r,1.15)
  f[[0,-1],:]=1;f[:,[0,-1]]=1
  if force.any():
   dg=distance_transform_edt(~force);dg[[0,-1],:]=0;dg[:,[0,-1]]=0
   # Exclude rather than merely blur the non-design voxels.
   mask=plane_shapes([p[:,::-1]+lo[:2]for p in find_contours(dg,1.92)])
   wall=wall.intersection(mask)
  yield tag,rot,d0,d1,lo,f,wall,u
def calc(s,thresholds):
 mode='C'if s=='L' else 'B'
 m=get(s,mode);A=solid(m);origin=src(s);before=solid(origin)
 q=np.load(D/mode/f'field{s}.npz');v=q['xyz'];fix=q['fixed'];rho=q['rho'][-1];assert len(q['rho'])==51
 g=np.load(P/f'head_review/head_{s}.npz');contact=g['v'][g['gap'].min(0)<=.5]
 keep=guards(s);del keep['bill']
 runs=list(charts(s,m,v,rho,fix))
 for key in thresholds:
  th=key%100
  out=D/f'trial{key}';out.mkdir(exist_ok=True);cand=[];reason={}
  for tag,rot,d0,d1,lo,f,wall,u in runs:
   if key>=200 and s=='L' and tag in ['back','arch32','arch54','roof']:
    # Guard the newly repaired area from grazing apertures in the last manufacturing filter.
    repair=md.Manifold.cube((31.,26.,54.)).translate((-35.5,2.5,373.))
    critical=(A^repair^panel(rot,lo,np.r_[250,500,d1])).transform(T(rot))
    if not critical.is_empty():wall=wall.difference(plane_shapes(critical.project().to_polygons()).buffer(1.35))
   sub=plane_shapes([p[:,::-1]+lo[:2]for p in find_contours(f,th/100)]).intersection(wall)
   sub=sub.buffer(1.).buffer(-1.).intersection(wall).buffer(-2.4).buffer(2.32)
   for w in pieces(sub):
    if w.area<42 or w.interiors:continue
    w=sh.orient_polygons(w.simplify(.09));c=prism(w,rot,d0,d1);rem=A^c
    if rem.volume()<35:continue
    def omit(k):reason[k]=reason.get(k,0)+1
    if len(rem.decompose())!=1 or rem.genus()!=0 or (A-c).genus()!=A.genus()+1:omit('opening');continue
    if any(rem.min_gap(ex,4)<(1. if k=='seam'else 1.65)for k,ex in keep.items()):omit('mount');continue
    if tr.proximity.closest_point(mesh(rem),contact)[1].min()<5.:omit('ground');continue
    large=prism(sh.orient_polygons(w.buffer(2.4)),rot,d0,d1)
    over=A-large
    if len(over.decompose())!=1 or over.genus()!=A.genus()+1:omit('narrow');continue
    ids=sh.contains_xy(w,*u[:,:2].T)&(u[:,2]>d0)&(u[:,2]<d1)
    if fix[ids].any() or ids.sum()<20:omit('mask');continue
    cand.append((c,rem,ids,dict(tag=tag,rho=float(rho[ids].mean()),mm3=rem.volume(),bounds=list(rem.bounding_box()),outline=np.asarray(w.exterior.coords).tolist())))
  # Maximize removed volume across competing projection directions with exact conflicts.
  from scipy.optimize import milp,LinearConstraint,Bounds
  conflicts=[]
  for i,(_,a,_,_)in enumerate(cand):
   for j,(_,b,_,_) in enumerate(cand[:i]):
    if a.min_gap(b,4)<3.2 or (a^b).volume()>1.e-5:conflicts.append((i,j))
  n=len(cand);M=np.zeros((len(conflicts),n))
  for i,(a,b) in enumerate(conflicts):M[i,[a,b]]=1
  res=milp(-np.array([q[1].volume()for q in cand]),integrality=1,bounds=Bounds(0,1),constraints=LinearConstraint(M,0,1))
  assert res.success
  chosen=[q for q,r in zip(cand,res.x)if r>.5]
  cuts=md.Manifold.batch_boolean([c for c,_,_,_ in chosen],md.OpType.Add)
  b=(A-cuts).simplify(.002)
  print(s,th,len(cand),len(chosen),'remove',round(A.volume()-b.volume()),'vs pre',round(before.volume()-b.volume()),'lost',reason,flush=True)
  assert len(b.decompose())==1 and b.genus()==A.genus()+len(chosen)
  def clean(m):
   from scipy.sparse import coo_matrix
   from scipy.sparse.csgraph import connected_components
   i,j=m.edges_unique[m.edges_unique_length<.00018].T
   n=len(m.vertices)
   count,ids=connected_components(coo_matrix((np.ones(len(i)),(i,j)),shape=(n,n)),directed=False)
   v=np.stack([np.bincount(ids,p)/np.bincount(ids)for p in m.vertices.T],axis=1)
   f=ids[m.faces];f=f[(np.diff(np.sort(f,axis=1),axis=1)>0).all(axis=1)]
   m2=tr.Trimesh(v,f)
   assert m2.euler_number==m.euler_number and m2.is_volume
   return m2
  def save(f,m):
   m.export(f);k=tr.load(f)
   assert k.is_volume and k.body_count==1 and k.euler_number==m.euler_number
   assert solid(k).status()==md.Error.NoError
   return k
  ff=out/'cad';ff.mkdir(exist_ok=True)
  cadm=save(ff/f'head_{s}.stl',clean(mesh(b)))
  orig,X=layout(s);Y=np.linalg.inv(X)
  pm=cadm.copy().apply_transform(Y);pm.apply_translation(-pm.bounds[0])
  pm=save(out/f'head_{s}.stl',pm)
  assert np.allclose(pm.bounds,orig.bounds,atol=.0002)
  masks=np.savez_compressed(out/f'cut{s}.npz',cut=np.logical_or.reduce([x[2]for x in chosen]))
  info=dict(s=s,th=th,volume=b.volume(),new_mm3=(b-before).volume(),gone_mm3=(before-b).volume(),min_pair_mm=min(a[1].min_gap(d[1],20.)for i,a in enumerate(chosen)for d in chosen[:i]),min_patch_mm=float(tr.proximity.closest_point(mesh(A^cuts),contact)[1].min()),choices=[v[3]for v in chosen],rejected=reason)
  (out/f'info{s}.json').write_text(json.dumps(info,indent=1))
if __name__=='__main__':calc(sys.argv[1],list(map(int,sys.argv[2:])))
