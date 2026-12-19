from review import *
import itertools
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def mk(m):return md.Manifold(md.Mesh64(np.array(m.vertices,dtype=float),np.array(m.faces,dtype=np.uint64)))
def asmx(s):v=s.to_mesh64();return trimesh.Trimesh(v.vert_properties[:,:3],v.tri_verts)
def hull(m,r):return md.Manifold.hull_points(np.vstack([m.vertices+v for v in itertools.product([-r,r],repeat=3)]))
refs=read(BASE/'fit_42/training/cad_guard/geometry.json')
print(refs.keys())
out=D/'bridges'
def bridge(k,rad=.42):
 head=k=='head_yaw_roll';name='head_roll' if head else k.split('_')[0]+'_hip_pitch'
 if head:src=BASE/'agile_hardware/frame/cad/head_yaw_roll.stl';tf=np.array(read(src.parent.parent/'checks/head_yaw_roll_geometry.json')['assembly_to_print'])
 else:src=BASE/('fit_42/revisions/'+k+'.stl');tf=np.array(read(src.with_suffix('.json'))['local_to_print'])
 m=trimesh.load_mesh(src);raw=mk(m)
 geoms=['head_yaw/rear_plugs','head_roll/F03_drive_cheek']if head else [name+'/F03_drive_cheek',name+'/REF_SM30BL_horn']
 cuts=[];sols=[];lab={}
 for tag in geoms:
  idx=next(i for i,z in enumerate(refs['components'])if z['name']==tag)
  with np.load(BASE/'fit_42/training/cad_guard/triangles.npz') as npz:n=trimesh.Trimesh(npz['v'+str(idx)],npz['f'+str(idx)])
  sols.append(n);cc=n.split(only_watertight=False)
  print(k,tag,n.bounds,len(cc))
  cut=md.Manifold.batch_boolean([hull(g,rad)for g in cc if len(g.vertices)>=4],md.OpType.Add)
  x=raw^cut; print('loss',x.volume(),x.bounding_box(),len(x.decompose()),flush=True);cuts.append(cut)
 part=(raw-cuts[0])-cuts[1]
 pcs=sorted(part.decompose(),key=lambda t:-t.volume());print('particles',[s.volume()for s in pcs[:5]])
 f=out/'cad'/src.name;p=out/'print'/src.name
 for tol in [0,.0002,.0005,.001,.002,.005,.01]:
  q=asmx(pcs[0] if not tol else pcs[0].simplify(tol));q.export(f);cm=trimesh.load_mesh(f)
  if not cm.is_volume or cm.body_count!=1:continue
  cp=cm.copy().apply_transform(tf);shift=cp.bounds[0];tf[:3,3]-=shift;cp.apply_translation(-shift);cp.export(p);pm=trimesh.load_mesh(p)
  if not pm.is_volume or pm.body_count!=1:continue
  break
 else:raise ValueError('problem in STL')
 b=mk(cm);land=[]
 for (h,j),spec in portspec.items():
  if h!=k: continue
  for pos in spec['holes']:
   seat=pin(3.3,np.array(pos),np.array(spec['normal']),.01,3.49)
   land.append((raw^seat).volume()-(b^seat).volume())
 for tag,n in zip(geoms,sols):
  rr=fcl.DistanceResult();dist=fcl.distance(component(cm.vertices,cm.faces),component(n.vertices,n.faces),fcl.DistanceRequest(enable_nearest_points=True),rr);lab[tag]=dist
 extra=(b-raw).volume();print('summary',k,tol,cm.volume,m.volume-cm.volume,lab,extra,land,flush=True)
 props=dict(original=m.volume,removed_mm3=m.volume-cm.volume,additional_mm3=extra,land_loss_mm3=land,minimum_gap_mm=lab,local_to_print=tf.tolist(),com_cad_mm=cm.center_mass.tolist(),unit_inertia_m2=(cm.moment_inertia/cm.volume*1.e-6).tolist(),sha256=sha(p),cad_sha256=sha(f))
 (out/(k+'.json')).write_text(json.dumps(props,indent=2))
for k in sys.argv[1:]or ['left_roll_pitch','right_roll_pitch','head_yaw_roll']:bridge(k)
