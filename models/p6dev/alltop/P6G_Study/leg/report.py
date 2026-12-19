from bench import *
from inputs import parts
import shutil
raw=lambda p:json.loads(p.read_text())
def bc_signature(dom,mesh,h):
 org,inds,skip=cells(mesh,h,dom.w)
 assert not skip
 offsets,_=local_matrix(h)
 ijk=np.unique((inds[:,None]+offsets).reshape(-1,3),axis=0)
 xyz=org+ijk*h
 free,F,counts=dom.bc(xyz,h)
 constrained=np.ones(xyz.size,dtype=bool);constrained[free]=False
 relevant=constrained | np.any(F!=0,axis=1)
 assert not np.any(F[constrained]!=0)
 pin=ijk[relevant.reshape(-1,3).any(1)]
 return hashlib.sha256(pin.tobytes()+constrained[relevant].tobytes()+F[relevant].tobytes()).hexdigest()
def inspect_part(n,c,tag,mesh):
 dom=Hard(n); k=dom.kind
 m=dom.p;w=dom.w;T=dom.T
 xyz=mesh.copy().apply_transform(T)
 sigs={}
 for h in GRID[k]:
  sig=bc_signature(dom,m.copy().apply_transform(T),h)
  assert sig==bc_signature(dom,xyz,h)
  sigs[h]=sig
 chk=dict(same_load_nodes_and_vectors=True,bc_signature_by_h=sigs)
 holes=sh.union_all([Polygon(x) for x in c['cut_perimeters']])
 # Sample all original vertices, check contact/port locations and Boolean residuals
 va=cKDTree(mesh.vertices).query(m.vertices)[0]
 coords=tr.transform_points(m.vertices,T)
 protected=~contains_xy(holes.buffer(.001),*coords[:,dom.uv].T)
 assert va[protected].max()<1e-4
 chk.update(original_vertices=len(va),removed_old_vertices=int(np.sum(va>1e-4)),max_retained_vertex_shift_mm=float(va[protected].max()))
 fwd=body(mesh)-body(m)
 chk['export_extra_volume_mm3']=fwd.volume()
 assert abs(fwd.volume())<.02 and fwd.status()==md.Error.NoError
 if k=='thigh':
  plate=sheet(w,1,126.6,dom.uv)
  anchors=sheet(w,1,125.51,dom.uv)
  low=c['aabb_removed'][0][1]
  chk.update(plate_edge_clearance_mm=holes.distance(plate.boundary),anchors_clearance_mm=holes.distance(anchors),y_abs_removed_min_mm=low,connector_slots=3,inspection_ports=2)
  assert holes.distance(plate.boundary)>3.10 and holes.distance(anchors)>4.25 and low>125.59
 elif k=='shin':
  knee=min(sh.Point(x,y).distance(holes) for x in (-52.959832,-62.959832)for y in (86,98))-3.11
  ankle=min(sh.Point(y,z).distance(box(c['aabb_removed'][0][1],c['aabb_removed'][0][2],c['aabb_removed'][1][1],c['aabb_removed'][1][2]))for y in (62.9,74.9) for z in (44.048,56.048))-3.11
  chk.update(knee_counterbore_clearance_mm=knee,ankle_counterbore_clearance_bound_mm=ankle)
  assert knee>2 and ankle>2
 else:
  points=np.array(raw(D/'stock/source.json')[n]['sole_centers_cad_mm'])
  points[:,1]=abs(points[:,1])
  # Distance change of each original contact centre and removed projection.
  nearest=lambda mesh:tr.proximity.closest_point_naive(mesh,points)[1]
  dists=nearest(xyz)-nearest(m.copy().apply_transform(T))
  off=min(sh.Point(*v[:2]).distance(holes) for v in points)-.25
  boss=min(sh.Point(x,y).distance(holes)for x in (-53.959832,-43.959832)for y in (72.9,84.9))-3.30
  rim=holes.distance(Polygon(sheet(w,2,13.5,dom.uv).exterior).boundary)
  chk.update(sole_contact_count=len(points),sole_max_abs_distance_change_mm=float(abs(dists).max()),sole_sphere_clearance_bound_mm=off,counterbore_clearance_mm=boss,rim_mm=rim)
  assert len(points)==50 and max(abs(dists))<1e-4 and boss>3 and rim>5.22 and off>4.95
 return chk
def get_stats(n,tag):
 k=n.split('_')[1]
 c=raw(D/'candidates'/tag/(n+'.json'))
 vals=[]
 for h in GRID[k]:
  a=raw(D/'fea'/tag/(n+'_%g.json'%h));r=raw(D/'fea'/'RP6F'/(n+'_%g.json'%h))
  assert a['sha256']==c['sha256'] and r['sha256']==c['P6F_sha256']
  assert a['patches']==r['patches'] and a['omitted']==r['omitted']==0
  vals.append(min(a['relative_stiffness']))
 return dict(tag=tag,windows=c['windows'],removed_mm3=c['removed_mm3'],percent_removed=c['percent_removed'],min_ratio=min(vals),min_by_grid=vals,sha256=c['sha256'])
def run(selected=None):
 selected=selected or {'thigh':'R42','shin':'R60','foot':'R14'}
 records={}
 for n in parts:
  k=n.split('_')[1]; tag=selected[k]
  src=D/'candidates'/tag/(n+'.stl');dst=D/'print'/(n+'.stl')
  if not dst.exists() or src.read_bytes()!=dst.read_bytes():shutil.copyfile(src,dst)
  m=tr.load(dst);c=raw(src.with_suffix('.json'))
  sig=hashlib.sha256(dst.read_bytes()).hexdigest()
  assert sig==c['sha256'] and c['iteration']==48
  p,w,T,e=get(n)
  (D/'cad').mkdir(exist_ok=True)
  q=m.copy().apply_transform(T); q.export(D/'cad'/dst.name)
  a=tr.load(D/'cad'/dst.name)
  assert a.is_volume and a.body_count==1 and abs(a.volume-m.volume)<.04
  chk=inspect_part(n,c,tag,m)
  stat=get_stats(n,tag)
  optim=raw(D/'robust'/(n+'.json'))
  comp=raw(D/'history'/(n+'.json'))
  variants=[get_stats(n,'R'+s)for s in STEPS[k]]
  stat.update(method='SIMP 3D HEX8, filtered column densities, OC',restored=0.,restored_mm3=0.,blank_volume_mm3=p.volume,old_volume_mm3=p.volume,volume_mm3=m.volume,grids_mm=GRID[k],cases=len(optim['c0']),iterations=len(optim['history']),screening_iterations=len(comp['history']),gradient_test=optim['gradient_test'],domain_cells=optim['fe']['cells'],variables=len(np.load(D/'robust'/(n+'.npz'))['ij']),protected=chk,print_to_assembly=T.tolist(),plate_aabb_error_mm=float(abs(p.bounds-m.bounds).max()),export_check=c['export_check'],alternatives=variants,P6F_sha256=c['P6F_sha256'])
  if k=='foot':
   tests=[raw(D/'fea'/tag/(n+'_stance_%g.json'%h)) for h in GRID[k]]
   assert all(t['sha256']==sig for t in tests)
   stat['heldout_cases']=5
   stat['heldout_min_by_case']=dict(zip(tests[0]['case'],np.min([q['ratio'] for q in tests],axis=0).tolist()))
   stat['min_ratio']=min(stat['min_ratio'],min(stat['heldout_min_by_case'].values()))
  print(n,tag,round(stat['min_ratio'],6),chk,flush=True)
  records[n]=stat
 (D/'summary.json').write_text(json.dumps(records,indent=2,ensure_ascii=False,allow_nan=False)+'\n')
if __name__=='__main__':run()
