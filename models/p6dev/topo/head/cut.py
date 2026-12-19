"""Convert solved low-density fields to through-holes; no pre-drawn window profiles.
Restrict to accessible lobes of the curved wall and protect the edge stock.
"""
from base import *
import shapely as sh,sys
from scipy.ndimage import gaussian_filter
from skimage.measure import find_contours
from functools import lru_cache
from PIL import Image,ImageDraw
from shapely import Polygon,box
def plane_shapes(arr):
 acc=Polygon()
 for ls in arr:
  if len(ls)>2:acc=acc.symmetric_difference(Polygon(ls).buffer(0))
 return acc
def T(m):return np.c_[m,np.zeros(3)]
def panel(U,lo,hi):return md.Manifold.cube(np.subtract(hi,lo)).translate(lo).transform(T(U.T))
def pieces(p):
 if p.is_empty:return []
 return [p] if p.geom_type=='Polygon' else [v for q in sh.get_parts(p) if q.geom_type in ('Polygon','MultiPolygon') for v in pieces(q)]
def charts(s):
 # Orthographic machining directions in CAD space, mirrored onto the same plotting domain
 a=1 if s=='L' else -1
 side=np.array([[1,0,0],[0,0,1],[0,a,0.]])
 roof=np.diag([1,a,1.])
 rear=np.array([[0,a,0.],[0,0,1],[1,0,0.]])
 return [('floor',roof,[-55,0,317],[60,85,343.4]),('roof',roof,[-40,0,395],[129,85,440]),
         ('flank',side,[-43,351,33],[125,420,85]),('skirt',side,[-41,331,42],[63,347,84]),
         ('rear',rear,[0,331,-55],[53,397,-22])]
def prism(w,rot,d0,d1):
 o=md.CrossSection(np.array(w.exterior.coords[:-1]))
 return o.extrude(d1-d0).translate([0.,0.,d0]).transform(T(rot.T))
class Shell:
 def __init__(self,s,frac):
  self.s=s;self.frac=frac
  a,X=layout(s);self.stock=a;self.X=X;self.Y=np.linalg.inv(X)
  self.A=solid(a.copy().apply_transform(X))
  self.keep=guards(s)
  self.og=solid(a)
  F=np.load(D/f'v{frac}/field{s}.npz')
  v=F['xyz'];rho=F['rho'][-1];self.xyz=v;self.rho=rho
  g=np.load(H/f'head_{s}.npz');self.contact=g['v'][g['gap'].min(0)<=.5]
  self.views={}
  for tag,rot,lo,hi in charts(s):
   lo=np.array(lo);hi=np.array(hi)
   piece=(self.A^panel(rot,lo,hi)).transform(T(rot))
   outline=plane_shapes(piece.project().to_polygons()).buffer(0)
   working=outline.buffer(-2.95).intersection(box(*(lo[:2]+[1,1]),*(hi[:2]-[1,1])))
   # Leave 6.2 mm at half-shell seam on roof and floor and preserve socket projection.
   if tag in ['floor','roof']:working=working.intersection(box(-60,6.2,130,80))
   if tag=='rear':working=working.intersection(box(6.2,300,80,440))
   # Exclude seams, stock near internal ribs, screw seats, edges of the clipping slab.
   ends=lo[2] if tag in ['flank','skirt','roof'] else hi[2]
   for d in [-.3,.3]:
    section=plane_shapes(piece.slice(float(ends+d)).to_polygons())
    working=working.difference(section.buffer(2.6))
   width,height=np.ceil(hi[:2]-lo[:2]).astype(int)+1
   uvw=v@rot.T
   cid=(uvw[:,2]>=lo[2]-.6)&(uvw[:,2]<=hi[2]+.6)
   j=np.rint(uvw[:,:2]-lo[:2]).astype(int)
   cid&=(j>=0).all(1)&(j<[width,height]).all(1)
   rr=np.full((height,width),-1.)
   np.maximum.at(rr,(j[cid,1],j[cid,0]),rho[cid])
   # Only fill small raster gaps, do not treat holes or shadows as low density.
   from scipy.ndimage import distance_transform_edt
   dist,ids=distance_transform_edt(rr<0,return_indices=True)
   rr=rr[tuple(ids)];rr[dist>1.9]=1.
   field=gaussian_filter(rr,1.18)
   field[[0,-1],:]=1;field[:,[0,-1]]=1
   self.views[tag]=(rot,lo,hi,working,field)
 def regions(self,th,smooth=2.65):
  for tag,(rot,lo,hi,working,field) in self.views.items():
   sub=plane_shapes([p[:,::-1]+lo[:2] for p in find_contours(field,th)])
   sub=sub.intersection(working)
   # Smooth re-entrant corners first, then round exposed ends. Size filter avoids pinholes.
   sub=sub.buffer(1.5).buffer(-1.5).intersection(working).buffer(-smooth).buffer(smooth-.06)
   for w in sorted(pieces(sub),key=lambda x:-x.area):
    if w.area<58 or w.interiors:continue
    w=sh.orient_polygons(w.simplify(.09))
    yield tag,rot,lo[2],hi[2],w
 def generate(self,th,debug=False):
  candidates=[]
  for tag,rot,d0,d1,w in self.regions(th):
   c=prism(w,rot,d0,d1);removed=self.A^c
   obj=mesh(removed);v=obj.vertices
   if not len(v):continue
   flag=None
   if len(removed.decompose())!=1 or removed.genus()!=0:flag='split'
   if not flag and (self.A-c).genus()!=self.A.genus()+1:flag='opening'
   if not flag and any(removed.min_gap(keep,5)<1.7 for keep in self.keep.values()):flag='protected'
   if not flag and tr.proximity.closest_point(obj,self.contact)[1].min()<5.:flag='ground'
   # A hole grown by 2.45 mm must still be a distinct through-hole.
   if not flag:
    large=prism(sh.orient_polygons(w.buffer(2.45)),rot,d0,d1)
    ext=self.A-large
    if len(ext.decompose())!=1 or ext.genus()!=self.A.genus()+1:flag='narrow'
   if debug:print(self.s,tag,round(removed.volume()),np.round(w.bounds,1),flag)
   if flag:continue
   u=self.xyz@rot.T;inside=sh.contains_xy(w,*u[:,:2].T)&(u[:,2]>d0)&(u[:,2]<d1)
   if inside.sum()<45:continue
   candidates.append((removed.volume(),c,removed,dict(view=tag,outline=np.asarray(w.exterior.coords).round(5).tolist(),vol=removed.volume(),rho=float(self.rho[inside].mean()),n=int(inside.sum()))))
  chosen=[]
  for cc in sorted(candidates,key=lambda x:-x[0]):
   if all(cc[2].min_gap(x[2],6.)>=3.2 for x in chosen):chosen.append(cc)
  return chosen
 def export(self,w,name):
  removed=md.Manifold.batch_boolean([r[1]for r in w],md.OpType.Add).transform(self.Y[:3])
  o=self.og-removed
  assert len(o.decompose())==1
  b=tr.load_mesh(BytesIO(mesh(o).export(file_type='stl')),file_type='stl')
  assert b.is_volume and b.is_watertight and b.body_count==1 and b.euler_number==self.stock.euler_number-2*len(w)
  assert np.allclose(b.bounds,self.stock.bounds,atol=1.e-5)
  path=D/name;path.mkdir(exist_ok=True)
  b.export(path/f'head_{self.s}.stl')
  (path/f'head_{self.s}.json').write_text(json.dumps(dict(budget=self.frac,windows=[r[3]for r in w],volume_loss=self.stock.volume-b.volume),indent=1))
  print(self.s,name,len(w),round(self.stock.volume-b.volume),flush=True)
if __name__=='__main__':
 for s in 'LR':
  obj=Shell(s,int(sys.argv[1]))
  for t in sys.argv[2:]:
   w=obj.generate(float(t),debug=True)
   if w:obj.export(w,'shape'+sys.argv[1]+'_'+str(int(float(t)*100)))
