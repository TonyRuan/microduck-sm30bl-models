"""Smooth cut-through windows from a single threshold on the optimized density field."""
from solve import *
from skimage.measure import find_contours
from scipy.ndimage import gaussian_filter
import shapely
from itertools import combinations

def arrays(d,i=-1):
 ij=d['ij'];h=float(d['h']);origin=d['org'][:2]
 start=ij.min(0)-5
 field=np.ones(np.ptp(ij,axis=0)+11)
 field[tuple((ij-start).T)]=d['rho'][i]
 return field,origin+(start+.5)*h,h
def windows(d,level=.4,rad=2.6):
 f,c,h=arrays(d)
 a=gaussian_filter(f,.7/h)
 void=Polygon()
 for line in find_contours(a,level):
  void=void.symmetric_difference(Polygon(c+line*h).buffer(0))
 # Close tiny islands left between adjacent pockets, smooth necks/edges
 void=void.buffer(1.95).buffer(-1.95-rad).buffer(rad)
 void=void.intersection(shapely.box(97.15,-56.8,128.5,56.8))
 # Original transverse ribs are mandatory non-design areas.
 for y in [-19,19]:void=void.difference(shapely.box(96,y-2.6,130,y+2.6))
 void=void.buffer(-rad).buffer(rad)
 holes=[Polygon(q.exterior).simplify(.055) for q in shapely.get_parts(void) if q.area>42]
 assert all(x.is_valid for x in holes)
 return holes
def make(name,n,level,rad=2.6):
 d=np.load(D/(name+'.npz'))
 holes=windows(d,level,rad)
 W=md.Manifold.batch_boolean([md.CrossSection([np.array(shapely.orient_polygons(poly).exterior.coords[:-1])]).extrude(10).translate([0,0,325.])for poly in holes],md.OpType.Add).transform(np.linalg.inv(T)[:3])
 A=body(m); B=A-W; u=B.to_mesh64()
 f=D/(n+'.stl')
 tr.Trimesh(u.vert_properties[:,:3],u.tri_verts,process=False).export(f)
 b=tr.load(f)
 assert b.is_volume and b.body_count==1 and b.euler_number==m.euler_number-2*len(holes)
 assert max(abs(b.bounds-m.bounds).ravel())<1e-5
 lost=A^W
 assert len(lost.decompose())==len(holes)
 v=tr.transform_points(lost.to_mesh64().vert_properties[:,:3],T)
 assert v[:,0].min()>97 and v[:,0].max()<129 and abs(v[:,1]).max()<57 and v[:,2].max()<330.66
 assert abs(m.volume-b.volume-lost.volume())<.02
 gap=min((a.distance(w)for a,w in combinations(holes,2)),default=100)
 # Conservative lower bound on ground clearance throughout all original episodes.
 old=D.parents[1]/'light/bill/ground.npz'
 planes=np.load(old if old.is_file() else D/'ground.npz')['root']; low=planes[:,3]+np.minimum(planes[:,:3]*v.min(0),planes[:,:3]*v.max(0)).sum(1)
 assert low.min()>7.
 res=dict(density=name,threshold=level,radius_mm=rad,windows=len(holes),area_mm2=[x.area for x in holes],gap_mm=gap,removed_mm3=lost.volume(),percent_removed=100*lost.volume()/m.volume,ground_clearance_bound_mm=low.min(),ground_samples=len(low),aabb_removed=[v.min(0).tolist(),v.max(0).tolist()],sha256=hashlib.sha256(f.read_bytes()).hexdigest())
 print(n,len(holes),np.round(res['area_mm2'],1),round(gap,2),round(lost.volume()),round(res['percent_removed'],1),'%',flush=True)
 (D/(n+'.json')).write_text(json.dumps(res,indent=2))
 return b,holes

def assess(variant,h,redo=False):
 out=D/f'check_{variant}_{h}.json'
 if out.exists()and not redo:return json.loads(out.read_text())
 file={'P6B':p,'P6D':D.parents[1]/'P6D_FDM/print/lower_bill.stl'}.get(variant,D/f'{variant}.stl')
 fe=FEM(h,s if variant=='P6B' else tr.load(file).apply_transform(T));C=fe.solve(np.ones(len(fe.ij)),1.)[0]
 d=fe.report.copy(); d['compliance_mm_per_N']=C.tolist()
 d['sha256']=hashlib.sha256(file.read_bytes()).hexdigest()
 if variant!='P6B':
  b=assess('P6B',h)
  for i in ('patches','flange','pivot'):assert d[i]==b[i]
  d['relative_stiffness']=(b['compliance_mm_per_N']/C).tolist()
  print(variant,h,np.round(d['relative_stiffness'],3),flush=True)
 out.write_text(json.dumps(d,indent=2))
 return d
if __name__=='__main__':
 src,tag,*levels=sys.argv[1:]
 assess('P6B',1.05);assess('P6D',1.05)
 for step in levels:
  key=tag+step
  m1,holes=make(src,key,int(step)*.01)
  assess(key,1.05,True)
