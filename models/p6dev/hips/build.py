"""Rebuild P6 hip bridges in millimetres from the matching P5 assembly meshes.

The two split F01 and two split case envelopes represent only critical faces.
Their swept convex hulls are rounded using the vertices of a radius 0.71 mm
icosphere. The independent verifier uses the full hardware meshes, not boxes.
"""
from io import BytesIO
from zipfile import ZipFile
from pathlib import Path
import numpy as np, manifold3d as md,trimesh as tm
from scipy.spatial.transform import Rotation
from scipy.spatial import ConvexHull
center=np.array([7.438948,0,141.247952])
def roof(side,dx,dy,dz,deg1,deg2,r):
 corners=np.stack(np.meshgrid(dx,np.asarray(dy)*side,dz),axis=-1).reshape(-1,3)
 rot=Rotation.from_euler('y',np.linspace(deg1,deg2,int((deg2-deg1)*2)+1)[:,None],degrees=True).as_matrix()
 v=((rot@corners.T).transpose(0,2,1)).reshape(-1,3)+center
 v=v[ConvexHull(v).vertices]
 ball=tm.creation.icosphere(subdivisions=1,radius=r)
 return md.Manifold.hull_points((v[:,None]+ball.vertices).reshape(-1,3))
def profile(s,r=0.71,end=87):
 for _,x,y,z,lo in [('F01',(-38.2,9),(79.95,84.15),(13,19.5),75),('F01',(-21,5),(84.15,102.9),(13,19.5),75),('case',(-29,9),(69.70,71.2),(-4,9.50),81),('case',(-30,10),(71.2,79.95),(-4,14),81)]:
  yield roof(s,x,y,z,lo,end,r)
def shape(m):
 return md.Manifold(md.Mesh64(np.array(m.vertices,dtype='f8'),np.array(m.faces,dtype='u8')))
def mesh(s):
 t=s.to_mesh64()
 return tm.Trimesh(vertices=t.vert_properties[:,:3],faces=t.tri_verts)
import hashlib,json
from scipy.spatial import cKDTree
root=Path(__file__).resolve().parent
data=json.loads((root/'stock/ports.json').read_text())
def load_stock(key):
 with ZipFile(root/'stock/P5_inputs.zip') as z:
  raw=z.read(f'{key}.stl')
 assert hashlib.sha256(raw).hexdigest()==data[key]['sha256']
 return tm.load_mesh(BytesIO(raw),file_type='stl')
def pin(radius,h,n,a,b):
 t=tm.geometry.align_vectors([0,0,1],n);t[:3,3]=h+a*n
 return md.Manifold.cylinder(b-a,radius,radius,64).transform(t[:3].tolist())
def sha(p):
 return hashlib.sha256(p.read_bytes()).hexdigest()
def save(path,x):
 Path(path).write_text(json.dumps(x,indent=2,ensure_ascii=False,allow_nan=False,default=lambda a:a.tolist())+'\n')
def build(side,s):
 key=side+'_roll_pitch';cad=root/f'cad/{key}.stl';prt=root/f'print/{key}.stl'
 a=load_stock(key);ini=shape(a);b=ini
 removed=[]
 for cut in profile(s):
  before=b.volume();b=b-cut;removed.append(before-b.volume())
 m=mesh(b.simplify(.000035));m.export(cad);o=tm.load(cad)
 assert o.is_volume and o.body_count==1 and o.euler_number==a.euler_number
 b=shape(o);loss=[];entry=[]
 for v in data[key]['ports']:
  for h in v['holes']:
   h=np.array(h);n=np.array(v['normal'])
   land=pin(4.3,h,n,.01,3.49)
   loss.append(float((ini^land).volume()-(b^land).volume()))
   entry.append(float((b^pin(2.85,h,n,5.15,120)).volume()))
 ext=(b-ini).volume()
 assert abs(ext)<.01 and np.max(np.abs(loss))<.001 and np.max(np.abs(entry))<.001,(ext,loss,entry)
 t=np.array(data[key]['tf']);p=o.copy().apply_transform(t);t[:3,3]-=p.bounds[0];p.apply_translation(-p.bounds[0]);p.export(prt)
 p=tm.load(prt);assert p.is_volume and p.body_count==1 and p.euler_number==a.euler_number
 delta=cKDTree(p.vertices).query(tm.transform_points(o.vertices,t))[0].max()
 assert delta<.00005
 info=dict(key=key,cad_sha256=sha(cad),print_sha256=sha(prt),stock_sha256=data[key]["sha256"],
  stock_volume_mm3=a.volume,new_volume_mm3=o.volume,removed_mm3=a.volume-o.volume,removed_by_cut_mm3=removed,excess_mm3=ext,port_loss_mm3=loss,entry_mm3=entry,
  print_transform_mm=t,cad_to_print_error_mm=delta,com_cad_mm=o.center_mass,unit_inertia_m2=o.moment_inertia/o.volume*1.e-6,
  print_extents_mm=p.extents,genus=[(2-int(r.euler_number))//2 for r in (a,o,p)])
 save(root/f'{key}.json',info)
 print(key,info['removed_mm3'],info['cad_sha256'],info['print_sha256'])
if __name__=='__main__':
 for d in ('cad','print'):(root/d).mkdir(exist_ok=True)
 for side,s in (('left',1),('right',-1)):build(side,s)
