from pathlib import Path
import numpy as np,trimesh as tm,manifold3d as md,json,hashlib
D=Path(__file__).resolve().parent
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def man(m):return md.Manifold(md.Mesh64(np.array(m.vertices,dtype=float),np.array(m.faces,dtype=np.uint64)))
for s,k in ((1,'left_shin'),(-1,'right_shin')):
 p=D.parents[1]/'fit_42/revisions';src=p/(k+'.stl');m=tm.load(src)
 tf=np.array(json.loads((p/(k+'.json')).read_text())['local_to_print'])
 out=D/'shins';a=out/'cad'/(k+'.stl');b=out/'print'/(k+'.stl');k0=D.parent/'MicroDuck_SM30BL_P1/print'/(k+'.stl')
 if not b.exists() and k0.exists():np.testing.assert_allclose(m.copy().apply_transform(tf).triangles,tm.load(k0).triangles,atol=.00003)
 x=-34.959832-.008;z=70.047952-.008;R=.50
 cut=md.Manifold.cylinder(8.,R,R,32,True).rotate([90,0,0]).translate([x,s*97.25,z])
 raw=man(m);loss=raw^cut
 print(k,loss.volume(),loss.bounding_box(),len(loss.decompose()))
 v=(raw-cut).to_mesh64();obj=tm.Trimesh(v.vert_properties[:,:3],v.tri_verts);obj.export(a);obj.copy().apply_transform(tf).export(b)
 cm=tm.load(a);pm=tm.load(b);print(cm.is_volume,pm.is_volume,cm.body_count,pm.body_count);assert cm.is_volume and pm.is_volume and cm.body_count==pm.body_count==1
 assert (man(cm)-raw).volume()<.0001
 assert (abs(m.volume-cm.volume-loss.volume())<.001)
 for p1 in (cm,pm):print('valid',p1.is_volume,p1.body_count,p1.bounds,p1.volume)
 data=dict(original=m.volume,removed_mm3=m.volume-cm.volume,cut_bbox=loss.bounding_box(),cut_axis='Y',center=[x,s*97.25,z],R=R,local_to_print=tf.tolist(),com_cad_mm=cm.center_mass.tolist(),unit_inertia_m2=(cm.moment_inertia/cm.volume*1.e-6).tolist(),sha256=sha(b),cad_sha256=sha(a))
 (out/(k+'.json')).write_text(json.dumps(data,indent=2))
