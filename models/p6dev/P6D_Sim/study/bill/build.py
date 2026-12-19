"""Three smooth windows within existing lower bill bays. Coordinates in mm.
Input P6B print and P6C assembly meshes share triangle order, verified here.
Example: python ground.py && python build.py small --publish
"""
import numpy as np, trimesh as tr, manifold3d as md
from pathlib import Path
import json, hashlib, argparse
D=Path(__file__).resolve().parent
p=D.parents[1]/'P6B_FDM/print/lower_bill.stl'
a=D.parents[1]/'P6C/P6/simulation/assets/lower_bill.stl'
m=tr.load(p); s=tr.load(a)
# pairwise rigid alignment, no scale or reflections
T,q,err=tr.registration.procrustes(m.triangles.reshape(-1,3),s.triangles.reshape(-1,3),scale=False,reflection=False)
assert np.linalg.norm(q-s.triangles.reshape(-1,3),axis=1).max()<1e-5
# width, height in each lateral bay, height in central bay, fillet radius
designs={'small':(23,26,24,7),'regular':(28,31,29,7.5),'wide':(30,33,31,8),'max':(31,34,32,7.5)}
def body(m):return md.Manifold(md.Mesh64(np.array(m.vertices,dtype='f8'),np.array(m.faces,dtype='u8')))
# half-span minus setbacks, width of diagonal / axial retained rib
designs.update(truss=(31,34,32,3.5),chevron=(31,34,32,3.5),diagonal=(30,32,30,4.5),wave=(30,32,30,4.5),blade=(31,34,32,4.0),split=(30,32,30,4.2))
designs.update(soft=(22,32,30,7),middle=(24,32,30,7),broad=(26,30,28,7),fan=(31,31,31,4),wing=(28,31,30,4))
designs.update(vee=(31,33,31,4),vsmall=(27,33,31,4.8),vlarge=(31,34,32,3.5))
def win(name):
 w,l,c,r=designs[name]
 # Three apertures, leave both factory ribs and retain central rear lip.
 for y in (-39,0,39):
  h=l if y else c
  dx=112.15 if name in ('soft','middle','broad','wing') else 113.45
  if name in ('truss','chevron','diagonal','wave','blade','split','fan','wing','vee','vsmall','vlarge'):
   # split bays into mirrored triangular or tapered holes
   t=0 if name=='split' else (9 if name in ('truss','diagonal') else w/2)
   if y==0 and name not in ('truss','diagonal'):t=0
   if name=='blade':t=9 if y else 0
   if name.startswith("v"):t=-t
   ratio=t/(w/2)
   b=.5*r*np.sqrt(1+ratio**2)
   if y<0 and name not in ('truss','diagonal'):ratio=-ratio
   for sign in (-1,1):
    # clip against y=-h/2
    import shapely
    p=shapely.Polygon([(-w/2,-h),(w/2,-h),(w/2,ratio*w/2-b),(-w/2,-ratio*w/2-b)]).intersection(shapely.box(-w/2,-h/2,w/2,h/2))
    q=shapely.orient_polygons(p.buffer(-3.5,join_style='mitre')).exterior.coords[:-1]
    yield md.CrossSection([np.array(q)*sign]).offset(3.5,md.JoinType.Round,quality=80).extrude(9).translate([dx,y,326.])
   continue
  yield md.CrossSection.square([w-2*r,h-2*r],True).offset(r,md.JoinType.Round,quality=96).extrude(9).translate([dx,y,326.])
def make(name,publish=False):
 b=body(m)
 W=md.Manifold.batch_boolean(list(win(name)),md.OpType.Add).transform(np.linalg.inv(T)[:3])
 u=b-W
 assert u.status()==md.Error.NoError
 lost=b^W
 assert len(lost.decompose()) in (3,6)
 v=lost.to_mesh64().vert_properties[:,:3]; v=tr.transform_points(v,T)
 assert v[:,0].min()>97 and v[:,0].max()<130 and abs(v[:,1]).max()<57 and v[:,2].max()<330.66
 r=u.to_mesh64(); f=D/(name+'.stl')
 tr.Trimesh(vertices=r.vert_properties[:,:3],faces=r.tri_verts,process=False).export(f)
 z=tr.load(f)
 assert z.is_volume and z.body_count==1 and z.euler_number==m.euler_number-2*len(lost.decompose())
 assert np.allclose(z.bounds,m.bounds,atol=1e-6)
 assert abs(m.volume-z.volume-lost.volume())<.01
 props=dict(name=name,sha256=hashlib.sha256(f.read_bytes()).hexdigest(),stock_sha256=hashlib.sha256(p.read_bytes()).hexdigest(),
   parameters=designs[name],volume_before_mm3=m.volume,volume_after_mm3=z.volume,removed_ml=lost.volume()/1000,
   area_before_mm2=m.area,area_after_mm2=z.area,area_windows_mm2=W.volume()/9,
   percent_volume_removed=100*lost.volume()/m.volume,closed_solid=z.is_volume,solid_count=int(z.body_count),
   removed_aabb_mm=[v.min(0).tolist(),v.max(0).tolist()])
 if (D/'ground.npz').exists():
  planes=np.load(D/'ground.npz')['root']; low=planes[:,3]+np.minimum(planes[:,:3]*v.min(0),planes[:,:3]*v.max(0)).sum(1)
  props.update(checked_samples=len(low),removed_zone_min_ground_gap_lower_bound_mm=low.min())
  assert low.min()>8.
 print(name,round(props['percent_volume_removed'],1),'% removed',round(props['removed_ml'],2),'ml',flush=True)
 (D/(name+'.json')).write_text(json.dumps(props,indent=2))
 if publish:
  (D.parent/'models').mkdir(exist_ok=True);(D.parent/'models/lower_bill.stl').write_bytes(f.read_bytes())
 return z
if __name__=='__main__':
 ap=argparse.ArgumentParser();ap.add_argument('variant',nargs='?',default='all'); ap.add_argument('--publish',action='store_true'); args=ap.parse_args()
 if args.variant=='all':
  for name in designs:make(name)
 else:make(args.variant,args.publish)
