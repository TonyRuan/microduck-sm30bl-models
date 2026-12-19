"""Build the neck connector relief on the shell only. Units mm and degrees."""
from base import *
def shape(x):return md.Manifold(md.Mesh64(np.array(x.vertices,dtype='f8'),np.array(x.faces,dtype='u8')))
def asmesh(x):
 t=x.to_mesh64()
 return tm.Trimesh(vertices=t.vert_properties[:,:3],faces=t.tri_verts)
def cutter(deg,pad):
 q=np.zeros(15);q[5]=np.deg2rad(deg);R,t=g.fk(q)
 plug=min(body('neck_pitch/rear_plugs').split(),key=lambda a:a.centroid[0])
 trans=np.eye(4);trans[:3,:3]=R[0,6];trans[:3,3]=t[0,6]+R[0,6]@plug.centroid
 return tm.creation.box(plug.extents+2*pad,trans)
if __name__=='__main__':
 for sub in ['print','assets']:(D/sub).mkdir(exist_ok=True)
 stock=tm.load(A);bed=tm.load(B)
 assert np.max(abs(body('body_R').bounds-stock.bounds))<1e-9
 transform,_,error=tm.registration.procrustes(stock.triangles_center,bed.triangles_center,reflection=False,scale=False)
 maxdist=np.max(np.linalg.norm(tm.transform_points(stock.triangles_center,transform)-bed.triangles_center,axis=1))
 assert maxdist<.0001
 blade=shape(cutter(18,.8))
 rem=asmesh(shape(stock)^blade)
 out=asmesh(shape(stock)-blade)
 assert len(rem.split())==1 and len(out.split())==1 and out.is_volume and out.euler_number==stock.euler_number
 assert np.allclose(stock.bounds,out.bounds)
 world=D/'assets/body_R.stl';local=D/'print/body_R.stl'
 out.export(world)
 p=out.copy().apply_transform(transform)
 p.apply_translation(-p.bounds[0]);transform[:3,3]+=p.bounds[0]-tm.transform_points(out.vertices,transform).min(axis=0)
 p.export(local)
 a,b=tm.load(world),tm.load(local)
 for mesh in [a,b]:
  assert mesh.is_volume and mesh.is_watertight and mesh.euler_number==stock.euler_number and mesh.body_count==1
  assert abs(mesh.volume-out.volume)<.02
 assert np.max(abs(b.bounds-bed.bounds))<.0001
 scale=28.372/stock.volume
 summary=dict(input_asset_sha256=sha(A),input_print_sha256=sha(B),output_asset_sha256=sha(world),output_print_sha256=sha(local),added_material=False,faces_a=len(a.faces),faces_b=len(b.faces),registration_error_mm=maxdist,transform_A_to_B=transform,bed_bounds=b.bounds,volume_mm3_before=stock.volume,volume_mm3_after=a.volume,volume_mm3_cut=rem.volume,cut_bounds_mm=rem.bounds,cut_centroid_mm=rem.center_mass,cut_mesh_count=rem.body_count,asset_center_mm=a.center_mass,asset_inertia_m2=a.moment_inertia/a.volume*1e-6,geometric_estimate_g=scale*a.volume,source_euler=stock.euler_number,output_euler=a.euler_number)
 dump(D/'build.json',summary)
 print('passed',summary)
