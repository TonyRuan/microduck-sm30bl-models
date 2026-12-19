"""Check the newly retained material INSIDE old cutouts by solid intersection in print frame."""
from pathlib import Path
import numpy as np, manifold3d as md, trimesh as tr,json,hashlib
root=Path(__file__).resolve().parents[1]
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def solid(m):
 a=md.Manifold(md.Mesh64(np.ascontiguousarray(m.vertices,dtype='float64').copy(),np.ascontiguousarray(m.faces,dtype='uint64').copy()))
 assert a.status()==md.Error.NoError
 return a
def vol(m):assert m.status()==md.Error.NoError;return m.volume()
out={}
for name in ('head_L','head_R','face','lower_bill','body_L','body_R'):
 paths=[root/f'{d}/print/{name}.stl'for d in ('P6B_FDM','P6D_FDM','P6E_Skins','topo/strong/P6F_Skins')]
 b,d,e,f=map(lambda p:solid(tr.load_mesh(p)),paths)
 holes=b-d
 r=out[name]=dict(sha256_BDEF=[sha(p)for p in paths],P6D_windows_mm3=vol(holes),P6D_excess_mm3=vol(d-b))
 if name.startswith(('head','body','lower_bill')):
  p=tr.load(paths[0],process=False); a=tr.load(root/f'P6C/P6/simulation/assets/{name}.stl',process=False)
  assert np.array_equal(p.faces,a.faces)
  X,_,_=tr.registration.procrustes(p.vertices,a.vertices,scale=False,reflection=False)
  r['P6B_to_P6C_max_rigid_error_mm']=float(np.linalg.norm(tr.transform_points(p.vertices,X)-a.vertices,axis=1).max())
  assert r['P6B_to_P6C_max_rigid_error_mm']<1e-4
 for k,s in [('E',e),('F',f)]:
  restored=vol(holes^s);spill=vol(s-b)
  r[k]=dict(restored_mm3=restored,restored_percent=100*restored/vol(holes),excess_mm3=spill,newly_removed_mm3=vol(d-s),windows_mm3=vol(b-s))
  assert abs(restored+spill-vol(s-d))<.1 and abs(spill)<.1
 print(name,vol(holes),r['E']['restored_mm3'],r['F']['restored_mm3'],r.get('P6B_to_P6C_max_rigid_error_mm'),flush=True)
for k in 'EF':
 tot=sum(q[k]['restored_mm3']for q in out.values()); vold=sum(q['P6D_windows_mm3']for q in out.values())
 print(k,tot,vold,100*tot/vold,sum(q[k]['newly_removed_mm3']for q in out.values()))
(root/'topo/restore.json').write_text(json.dumps(out,indent=2)+'\n')
