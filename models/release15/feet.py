from common import *
import trimesh as tm,numpy as np,manifold3d as md
def make(k,top=35.6):
 q=read(T/'revisions'/(k+'.json'))
 u=tm.load(T/'revisions'/(k+'.stl'))
 tf=np.array(q['local_to_print'])
 m=u.copy().apply_transform(tf)
 np.testing.assert_allclose(m.triangles,tm.load(source(k)).triangles,atol=.00003)
 z=top-tf[2,3];shape=md.Manifold(md.Mesh64(np.asarray(u.vertices,dtype=float),np.asarray(u.faces,dtype=np.uint64)))
 low=shape.trim_by_plane([0.,0.,-1.],-z)
 high=shape.trim_by_plane([0.,0.,1.],z);print([h.volume()for h in high.decompose()])
 assert len(high.decompose())==2 and max(h.volume()for h in high.decompose())<28
 a=low.to_mesh64()
 dest=D/'cad'/(k+'.stl');tm.Trimesh(a.vert_properties[:,:3],a.tri_verts).export(dest);v=tm.load(dest)
 vp=v.copy().apply_transform(tf);vp.export(out(k));w=tm.load(out(k))
 print(k,top,'vol',v.volume,'loss',u.volume-v.volume,'valid',v.is_volume,w.is_volume,v.body_count,w.body_count,flush=True)
 assert v.is_volume and w.is_volume and v.body_count==w.body_count==1
 assert abs(v.volume-u.volume+high.volume())<.002
 # identical material outside two upper outside slivers
 assert np.allclose(w.bounds[0],0,atol=.0001)
 data=dict(original=u.volume,removed_mm3=u.volume-v.volume,islands=[h.bounding_box()for h in high.decompose()],from_mm=z,local_to_print=tf,com_cad_mm=v.center_mass,unit_inertia_m2=v.moment_inertia/v.volume*1.e-6,sha256=sha(out(k)),cad_sha256=sha(dest))
 write(E/(k+'.json'),data)
 return data
if __name__=='__main__':
 for s in ['left_foot','right_foot']:make(s)
