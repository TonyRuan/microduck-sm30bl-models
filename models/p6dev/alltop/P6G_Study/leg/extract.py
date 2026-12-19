"""Extract smooth, protected, printable through cuts from material-density contours."""
from solve import *
from robust import Hard,robust_params
from skimage.measure import find_contours
from scipy.ndimage import gaussian_filter
from itertools import combinations
def arrays(d,dom,i=-1):
 ij=d['ij'];h=float(d['h']);origin=d['org'][list(dom.uv)]
 start=ij.min(0)-5
 field=np.ones(np.ptp(ij,axis=0)+11)
 field[tuple((ij-start).T)]=d['rho'][i]
 return field,origin+(start+.5)*h,h
def windows(d,dom,level,rad=2.6,offset=0.,minarea=36):
 f,c,h=arrays(d,dom)
 a=gaussian_filter(f,.8/h)
 void=Polygon()
 for line in find_contours(a,level):
  void=void.symmetric_difference(Polygon(c+line*h).buffer(0))
 void=void.buffer(1.8+offset).buffer(-1.8).intersection(dom.free)
 void=void.buffer(-rad).buffer(rad)
 holes=[]
 for q in sh.get_parts(void):
  if q.area<minarea or len(q.interiors):continue
  w=Polygon(q.exterior).simplify(.045)
  if dom.free.buffer(.05).covers(w):holes.append(w)
 return holes
def make(name,tag,level,rad=2.6,offset=0.,minarea=36,accept=None):
 isrob=tag.startswith("R")
 dom=(Hard if isrob else Domain)(name);m=dom.p
 d=np.load(D/('robust' if isrob else 'history')/(name+'.npz'))
 holes=windows(d,dom,level,rad,offset,minarea)
 if accept is not None:
  holes=[q for q in holes if accept(q)]
 if not holes:return
 low,high=dom.region
 W=md.Manifold.batch_boolean([md.CrossSection([np.array(sh.orient_polygons(poly).exterior.coords[:-1])]).extrude(high-low).translate([0,0,low]) for poly in holes],md.OpType.Add)
 if dom.kind=='thigh':W=W.transform([[1,0,0,0],[0,0,1,0],[0,1,0,0]])
 W=W.transform(np.linalg.inv(dom.T)[:3]); A=body(m); B=A-W; u=B.to_mesh64()
 folder=D/'candidates'/tag;folder.mkdir(parents=True,exist_ok=True)
 f=folder/(name+'.stl')
 tr.Trimesh(u.vert_properties[:,:3],u.tri_verts,process=False).export(f)
 b=tr.load(f)
 assert b.is_volume and b.body_count==1
 assert max(abs(b.bounds-m.bounds).ravel())<1e-5
 lost=A^W
 v=tr.transform_points(lost.to_mesh64().vert_properties[:,:3],dom.T)
 assert abs(m.volume-b.volume-lost.volume())<.04
 gap=min((a.distance(w)for a,w in combinations(holes,2)),default=None)
 res=dict(density=name,iteration=len(d['rho']),threshold=level,radius_mm=rad,offset=offset,minarea=minarea,windows=len(holes),area_mm2=[x.area for x in holes],gap_mm=gap,removed_mm3=lost.volume(),percent_removed=100*lost.volume()/m.volume,aabb_removed=[v.min(0).tolist(),v.max(0).tolist()],sha256=hashlib.sha256(f.read_bytes()).hexdigest(),P6F_sha256=hashlib.sha256(paths(name)[0].read_bytes()).hexdigest(),export_check=dict(watertight=b.is_watertight,is_volume=b.is_volume,component_count=int(b.body_count),tunnel_increase=int((m.euler_number-b.euler_number)//2),removed_components=len(lost.decompose()),volume_error_mm3=abs(m.volume-b.volume-lost.volume())),cut_perimeters=[np.array(q.exterior.coords).tolist() for q in holes])
 print(tag,name,len(holes),np.round(res['area_mm2'],1),round(gap or 0,2),round(lost.volume()),round(res['percent_removed'],1),'%',int((m.euler_number-b.euler_number)//2),len(lost.decompose()),flush=True)
 (folder/(name+'.json')).write_text(json.dumps(res,indent=2))
 return b,holes
def assess(name,tag,h,redo=False):
 out=D/'fea'/tag/(name+'_%g.json'%h);out.parent.mkdir(parents=True,exist_ok=True)
 base=tag in ('P6F','RP6F')
 file=paths(name)[0] if base else D/'candidates'/tag/(name+'.stl')
 sig=hashlib.sha256(file.read_bytes()).hexdigest()
 if out.exists() and not redo:
  d=json.loads(out.read_text())
  if d['sha256']==sig:return d
 dom=(Hard if tag.startswith("R") else Domain)(name)
 mesh=tr.load(file).apply_transform(dom.T)
 fe=FEM(h,dom,mesh);C=fe.solve(np.ones(len(fe.ij)),1.)[0]
 d=fe.report.copy(); d['compliance_mm_per_N']=C.tolist()
 d['sha256']=sig
 if not base:
  b=assess(name,'RP6F' if tag.startswith('R') else 'P6F',h)
  assert d['patches']==b['patches'],(name,h,tag,d['patches'],b['patches'])
  d['relative_stiffness']=(b['compliance_mm_per_N']/C).tolist()
  print(name,tag,h,'min',round(min(d['relative_stiffness']),4),np.round(d['relative_stiffness'],3),flush=True)
 out.write_text(json.dumps(d,indent=2))
 return d
if __name__=='__main__':
 name=sys.argv[1]
 h=params[name.split('_')[1]][0]
 assess(name,'P6F',h)
 for s in sys.argv[2:]:
  if make(name,s,int(s)/100.):assess(name,s,h)
