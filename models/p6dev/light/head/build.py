"""P6B head perforation. Geometry-only screen, mm, no change to the P6B print bed placement."""
from pathlib import Path
import numpy as np, manifold3d as md, trimesh as tr, json, hashlib
from scipy.spatial import cKDTree,ConvexHull
from io import BytesIO
D=Path(__file__).resolve().parent
P=D.parents[1];K=P/'P6B_FDM/print';V=P/'P6C/P6/simulation/assets';H=P/'head_review';O=D.parent/'models'
def solid(m):
 o=md.Manifold(md.Mesh64(np.ascontiguousarray(m.vertices,dtype='float64').copy(), np.ascontiguousarray(m.faces,dtype='uint64').copy()))
 assert o.status()==md.Error.NoError
 return o
def mesh(o):
 q=o.to_mesh64()
 return tr.Trimesh(np.asarray(q.vert_properties[:,:3]),np.asarray(q.tri_verts))
def windows(s,shrink=0.,selection=None):
 """Smooth tapered openings, oriented in assembly coordinates. One screened surface at a time."""
 W={}
 def add(name,plane,points,r,fr,to):
  pts=np.asarray(points,dtype=float)
  base=md.CrossSection(pts[ConvexHull(pts).vertices])
  if selection is not None:
   if name not in selection:return
   trim=selection[name]
   if trim is not None:
    x0,y0,x1,y1,r=trim
    base=base^md.CrossSection.square([x1-x0,y1-y0]).translate([x0,y0])
  rc=base.offset(-r,md.JoinType.Miter).offset(r-shrink,md.JoinType.Round,quality=48)
  assert rc.area()>2,name
  bar=rc.extrude(to-fr).translate([0,0,fr])
  if plane=='side':bar=bar.transform(np.array([[1.,0.,0.,0.],[0.,0.,1.,0.],[0.,1.,0.,0.]]))
  if s=='R':bar=bar.scale((1.,-1.,1.))
  W[name]=bar
 # Front cheek lower expansion stops at the first internal face-panel gusset.
 add('fore_cheek','side',[(76.8,354.2),(115.8,354.2),(99.5,383.1),(85,379.4),(76.8,377.5)],5,52,86)
 # Crown in front of vents, leaving circumferential rib at X=127.
 add('brow','roof',[(104,5.9),(123.6,5.9),(123.6,46.2),(114,46.2),(104,22)],4,397,440)
 # Lower rear port follows the existing mouth drive opening on the left, forward on right.
 if s=='L':
  add('aft_cheek','side',[(-11.2,359),(8.5,359),(11.6,385.3),(-4,379.7),(-11.2,375)],4.3,35,75)
 else:
  add('aft_cheek','side',[(9.3,354.2),(21.6,354.2),(23,386.6),(2.8,381.8)],4.3,35,75)
 # Two cheek ducts are separated by the boss of the lower seam.
 add('lower_aft','side',[(10,335.5),(22,335.5),(22,344.5),(10,344.5)],3.8,50,75)
 # Keep centerline seam and both groups of screw mounts.
 add('rear_crown','roof',[(0.8,6.3),(13.7,6.3),(13.7,25.6),(0.8,25.6)],4,395,430)
 add('central_crown','roof',[(23,30.3),(38.6,28.7),(60.5,18.7),(60.5,30.4),(23,35.2)],3.6,390,430)
 if s=='R':
  add('far_crown','roof',[(21,39),(60.8,34.5),(60.8,50.1),(31,51.2),(21,47.7)],4.5,380,430)
  add('mid_cheek','side',[(21.5,389),(40,381.5),(59,382.5),(59,389),(42,392.2),(22,389.5)],3.,50,75)
 # Underside webs remain distinct from both the rear indexing feature and the lead-out.
 if s=='L':add('belly','roof',[(-35,8),(-21.5,8),(-19.5,36),(-26,36)],3.2,319,333)
 else:add('belly','roof',[(-34,20),(-20,20),(-18,38),(-25,38)],3.,319,333)
 if s=='R':add('belly_in','roof',[(-13.8,23),(3,28),(12,44),(-10,41)],4.,319,333)
 # Curved lower skirt of the rear. Stay away from rear edge and end of existing side opening.
 if s=='L':
  add('rear_dorsal','side',[(-12,334.5),(1,334.5),(1,344),(-12,344)],3.8,48,75)
 return W

def layout(s):
 p=K/f'head_{s}.stl';v=V/p.name
 a=tr.load_mesh(p,process=False);b=tr.load_mesh(v,process=False)
 X,_,err=tr.registration.procrustes(a.vertices,b.vertices,scale=False,reflection=False)
 assert err<1e-8
 return tr.load_mesh(p),X

def guards(s):
 q=json.loads((D.parent/'struct/mounts.json').read_text())[s]
 C,N,U,V=[np.array(q[k]) for k in ['center','normal','u','v']]
 def box(a,b):return md.Manifold.cube(np.subtract(b,a)).translate(a)
 keep={'mount':box([-10,-10,-.1],[10,10,4.0]).transform(np.column_stack([U,V,N,C]))}
 for i,pt in enumerate(q['holes']):keep['m3_'+str(i)]=md.Manifold.cylinder(24,5,5,48).transform(np.column_stack([U,V,N,pt-N]))
 for i,z in enumerate((369.64,392.84)):
  pt=np.array([130,(49.6 if s=='L'else -49.6),z])
  keep['face_'+str(i)]=box(pt-[8,6,6],pt+[1,6,6])
 keep['bill']=box([74,-80,320],[160,80,351])
 keep['seam']=box([-60,-4,320],[160,4,430])
 return keep

def reproduce(folder,s):
 log=json.loads((folder/f'head_{s}.json').read_text())
 a,X=layout(s)
 A=solid(a);Y=np.linalg.inv(X)
 W=windows(s,selection=log['windows'])
 cut=md.Manifold.batch_boolean(list(W.values()),md.OpType.Add).transform(Y[:3])
 B=A-cut
 assert len(B.decompose())==1
 raw=mesh(B).export(file_type='stl')
 path=folder/f'head_{s}.stl'
 if path.exists():assert path.read_bytes()==raw
 else:path.write_bytes(raw)
 b=tr.load_mesh(path)
 assert b.is_volume and b.body_count==1 and len(b.split(only_watertight=False))==1
 assert b.euler_number==a.euler_number-2*len(W)
 assert np.array_equal(b.bounds,a.bounds)
 assert (solid(b)-A).volume()<.005  # STL float32 quantization, mm^3
 assembly=solid(a.copy().apply_transform(X))
 removed={k:(assembly^part) for k,part in W.items()}
 merged=md.Manifold.batch_boolean(list(removed.values()),md.OpType.Add)
 seams=guards(s)
 nearest={k:merged.min_gap(obj,300)for k,obj in seams.items()}
 assert min(nearest.values())>=1.8
 assert all((merged^t).volume()<1e-6 for t in seams.values())
 gaps=[]
 for i,(k,m) in enumerate(removed.items()):
  assert len(m.decompose())==1
  for n,t in list(removed.items())[i+1:]:gaps.append(m.min_gap(t,300))
 assert min(gaps)>3
 # Expanding a cutter in isolation must not join any previous slot or leave a disconnected bridge.
 for k,n in windows(s,-2.6,log['windows']).items():
  broad=assembly-n
  assert broad.genus()==assembly.genus()+1 and len(broad.decompose())==1
 g=np.load(H/f'head_{s}.npz');v=g['v'][g['gap'].min(0)<=.5]
 near=tr.proximity.closest_point(mesh(merged),v)[1].min()
 transformed=b.copy().apply_transform(X)
 err=float(cKDTree(transformed.vertices).query(v)[0].max())
 assert near>5 and err<.00005
 floor0=A.slice(.1).area();floor1=solid(b).slice(.1).area()
 assert floor1>0
 report=dict(source=hashlib.sha256((K/path.name).read_bytes()).hexdigest(),sha256=hashlib.sha256(raw).hexdigest(),print_to_assembly=X.tolist(),
     windows=len(W),single_volume=True,same_print_extents=True,volume0_mm3=a.volume,volume_mm3=b.volume,removed_mm3=a.volume-b.volume,excess_mm3=(solid(b)-A).volume(),net_surface_delta_mm2=b.area-a.area,window_volume_mm3={k:t.volume() for k,t in removed.items()},
     floor_at_print_z_0p1_mm2=[floor0,floor1],protected_region_min_distance_mm=nearest,closest_pair_of_new_openings_mm=min(gaps),separate_cutter_dilation_test_mm=2.6,
     nominal_ground_vertices=len(v),nominal_ground_vertex_max_error_mm=err,closest_new_cut_to_nominal_ground_vertex_mm=near)
 (folder/f'geometry_{s}.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
 print(s,len(W),round(report['removed_mm3'],2),'closest to guard',min(nearest.values()),'closest contact vertex',near)
if __name__=='__main__':
 import sys
 folder=D/(sys.argv[1] if len(sys.argv)>1 else 'energy_1.0_0.8_5.0')
 for s in 'LR':reproduce(folder,s)
