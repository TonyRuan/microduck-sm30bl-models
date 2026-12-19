"""Extract full 3D marching-cubes voids. Every input design cell was independent."""
from engine import *
from scipy.ndimage import distance_transform_edt as edt, gaussian_filter, label, generate_binary_structure
from skimage.measure import marching_cubes
from scipy.spatial import cKDTree
def mesh(s):
 t=s.to_mesh64();m=tm.Trimesh(t.vert_properties[:,:3],t.tri_verts)
 return m
def roundtrip(m):return tm.load(io.BytesIO(m.export(file_type='stl')),file_type='stl')
class Candidate:
 def __init__(self,name):
  a=self.a=Part(name);d=np.load(D/f'fields/{name}.npz')
  h=self.h=float(d['h']);pad=5
  indices=d['inds']+pad
  self.origin=d['org']+(.5-pad)*h
  if a.k==3:self.origin+=np.array([.00143,-.00091,.00246])  # dephase exactly coplanar 50.4 mm plane
  if a.k==2:self.origin+=np.array([.00143,-.00091,.00246])
  self.xyz=d['cells'];self.sel=d['active']
  self.v=np.ones(len(d['cells']))
  self.v[self.sel]=d['rho'][-1]
  self.original=self.v.copy()
  if a.k==1:
   dist,idx=cKDTree(self.xyz).query(self.xyz*[-1.,1.,1.])
   self.v=np.where(dist<.12,np.maximum(self.v,self.v[idx]),self.v)
  grid=np.full(indices.max(0)+pad,np.nan)
  grid[tuple(indices.T)]=self.v
  distance,nearest=edt(np.isnan(grid),return_indices=True)
  field=grid[tuple(nearest)]
  field[distance>2.34]=1.
  self.field=gaussian_filter(field,.54)
  self.stock=solid(a.stock);self.old=solid(a.old)
  self.backfill=self.stock-self.old
  self.eligible=d['active'].sum()
 def extract(self,t,mode=0):
  # Only remove regions connected to free exterior and large enough for printing.
  a=self.a;k=a.k;g=self.field.copy();h=self.h
  minvol={1:4.,2:5.,3:2.5,4:1.,'thigh':16.,'foot':25.,'shin':24.}[k]
  if t<=g.min():return self.stock,[]
  lb,n=label(g<t)
  bins=np.bincount(lb.ravel());low=np.isin(lb,np.where(bins*h**3<minvol)[0])
  g[low]=1.
  if t<=g.min():return self.stock,[]
  verts,faces,_,_=marching_cubes(g,t,allow_degenerate=False)
  z=tm.Trimesh(verts.astype('f8')*h+self.origin,faces)
  if z.volume<0:z.invert()
  if not z.is_volume:raise ValueError('invalid MC')
  cut=solid(z).simplify(.045 if not a.joint else .021)
  components=[];accepted=[];q=self.stock
  for m in cut.decompose():
   if m.volume()<minvol:continue
   v=q^m
   if v.volume()<minvol:continue
   if len(v.decompose())>1:continue
   w=q-m
   if len(w.decompose())!=1:
    # Detached specks at cubic fork corner are outside the load-bearing manifold.
    parts=sorted(w.decompose(),key=lambda z:-z.volume())
    if k==2 and sum(abs(z.volume()) for z in parts[1:])<.10 and min(z.volume()for z in parts)>-1e-8:
     w=parts[0]
    else:continue
   if w.genus()<q.genus() or w.genus()>q.genus()+3:continue
   if np.any(abs(np.array(w.bounding_box())-self.a.stock.bounds.ravel())>.02):continue
   # Prevent coarse spurs from lightly grazing an existing hole, perimeter, or protected seat.
   if w.volume()<.56*self.stock.volume():continue
   q=w
   accepted.append(float(v.volume()))
  return q,accepted
 def trial(self,t,mode=0):
  a=self.a;k=a.k
  q,accepted=self.extract(t,mode)
  raw=q
  for tol in ([.001,.0025,.004,.008,0.] if k==2 else [0.,.001,.0025,.004,.008]):
   q=raw.simplify(tol) if tol else raw
   n=mesh(q)
   if tol:
    n.vertices[:]=np.clip(n.vertices,*a.stock.bounds)
    n=tm.Trimesh(n.vertices,n.faces,validate=True)
    if not n.is_volume:continue
    q=solid(n)
   mm=roundtrip(n.copy().apply_transform(a.mat))
   pr=roundtrip(n.copy().apply_transform(a.print_T))
   if all(m.is_volume and m.body_count==1 and m.euler_number==n.euler_number for m in (mm,pr)):break
  else:raise ValueError('STL rounding changed topology')
  assert abs(pr.bounds[0,2])<.0001 and np.allclose(pr.bounds,tm.load(a.file).bounds,atol=.0003)
  info=dict(name=a.name,threshold=t,simplify_mm=tol,cuts_mm3=accepted,cad_mm3=mm.volume,stock_mm3=a.stock.volume,base_mm3=a.old.volume,stock_added_mm3=self.backfill.volume(),new_mm3=(q-self.old).volume(),removed_mm3=(self.old-q).volume(),relative_mm3=mm.volume/a.old.volume,genus=q.genus(),area=n.area,old_area=a.old.area)
  return mm,pr,info
def trials(name,ts):
 c=Candidate(name);k=c.a.k
 for t in ts:
  try:
   mm,pr,info=c.trial(t)
   out=D/'tests'/(str(round(t*1000)))
   for key,m in zip(['cad','print'],[mm,pr]):
    (out/key).mkdir(exist_ok=True,parents=True)
    m.export(out/key/(name+'.stl'))
   write(out/(name+'.json'),info)
   print(name,t,round(info['relative_mm3'],4),round(info['new_mm3'],2),info['genus'],len(info['cuts_mm3']),round(info['area']/info['old_area'],3),flush=True)
  except Exception as e:print(name,t,'failed',type(e).__name__,e,flush=True)
if __name__=='__main__':
 for n in sys.argv[1:]:
  if (D/f'fields/{n}.npz').exists():trials(n,[.097,.185,.275,.385,.493,.625,.735,.85])
