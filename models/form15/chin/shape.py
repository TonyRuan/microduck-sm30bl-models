"""Round support lip integral with upper bill. Source and CAD coordinates in mm."""
from base import *
from hashlib import sha256
C=md.CrossSection
def roundel(x,z,r):return C.circle(r,96).translate([x,z])
def ex(q,y,w):return q.extrude(w).transform([[1,0,0,0],[0,0,1,y],[0,1,0,0]])
def pad(side,x=146.5,z=336.,r=6.,lo=59.12,hi=69.12):
 a=(roundel(x,z,r)+roundel(140.90,343.83,1.0)+roundel(142.,346.80,1.50)).hull()
 b=(roundel(142.,346.80,1.50)+C.square([10.4,3.55]).translate([130.,344.75])+roundel(140.90,343.83,1.0)).hull()
 return ex(a+b,lo,hi-lo).scale([1,side,1])
def run():
 meta={}
 for side in [1,-1]:
  k='head_L' if side>0 else 'head_R'; old=solid(mesh(k));toe=pad(side)
  q=old+toe
  print(k,old.volume(),q.volume(),len(q.decompose()),flush=True)
  dst=D/'cad'/f'{k}.stl';to_mesh(q).export(dst)
  m=tr.load_mesh(dst)
  rr=solid(m)
  b=to_mesh(toe-old)
  stats=dict(raw_extra_g_127=b.volume*.00127,added_com_mm=b.center_mass.tolist(),added_unit_inertia_m2=(b.moment_inertia/b.volume*1.e-6).tolist(),overlap_mm3=(toe^old).volume(),missing_original_volume_mm3=(old-rr).volume(),mesh_volume_mm3=m.volume,sha256=sha256(dst.read_bytes()).hexdigest())
  X=np.array(read(A/'head/validation.json')[k]['assembly_to_print']);X[:3,3]=-(m.vertices@X[:3,:3].T).min(0)
  m.apply_transform(X)
  p=D/'print'/f'{k}.stl';m.export(p)
  pr=tr.load_mesh(p)
  for item in [pr,m]:assert item.is_volume and len(item.split(only_watertight=False))==1
  stats.update(print_size_mm=pr.extents.tolist(),assembly_to_print=X.tolist(),print_volume_mm3=pr.volume,print_sha256=sha256(p.read_bytes()).hexdigest())
  meta[k]=stats
  print(k,stats['raw_extra_g_127'],stats['missing_original_volume_mm3'],pr.extents.round(1))
 to_mesh(pad(1)+pad(-1)).export(D/'cad'/'contact_only.stl')
 (D/'stats/mesh.json').write_text(json.dumps(meta,indent=2))
if __name__=='__main__':run()
