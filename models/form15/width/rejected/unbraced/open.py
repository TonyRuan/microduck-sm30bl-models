"""Remove material occluded by the upward removal of the receiver. Do not cut the bearing seats."""
from make import *
def relieve(side,name='d4_x0'):
 p=D/name;(p/'print').mkdir(exist_ok=True,parents=True)
 base=D.parent/'boost'/name
 k=side+'_shin';sign=1 if side=='left' else -1
 meta=load(base/(k+'.json'))
 seg=np.array(meta['shift'])
 old=tm.load(base/(k+'.stl'))
 b=solid(old)
 cuts=[]
 for tag in ('F01_fixed_saddle','REF_SM30BL_case','fixed_hardware'):
  mesh=loadpart(side+'_ankle/'+tag).apply_translation(seg)
  for part in mesh.split():
   if part.bounds[1,2]<66:continue
   lo,hi=part.bounds
   block=md.Manifold.hull_points(np.vstack([part.vertices,part.vertices-[.5,0,48]]))
   carve=block.minkowski_sum(md.Manifold.sphere(.78,4))
   b=(b-carve).simplify(.011)
   cuts.append(tag)
 # Positive X attachment land should remain flush to the original shin.
 centers,norm,holes=map(np.array,meta['ports'][1])
 support=box(centers+[1.76,0,0],[3.48,19.1,19.1])
 b+=solid(old)^support
 b=b.simplify(.008)
 segs=sorted(b.decompose(),key=lambda z:-z.volume())
 m=trimesh(segs[0]);f=p/(k+'.stl');m.export(f)
 m=tm.load(f)
 assert m.is_volume and m.body_count==1
 T=np.eye(4);T[:3,:3]=np.diag([-1,1,-1]);T[:3,3]=-m.copy().apply_transform(T).bounds[0]
 m.copy().apply_transform(T).export(p/'print'/f.name)
 assert tm.load(p/'print'/f.name).is_volume
 meta.pop('slice',None)
 meta.update(shaft_clearance=cuts,old_volume_mm3=old.volume,volume_mm3=m.volume,mass_g=m.volume*meta['mass_g']/old.volume,mass_method='preliminary scaled',com_cad_mm=m.center_mass,unit_inertia_m2=m.moment_inertia/m.volume*1e-6,T=T,bounds=m.bounds,sha256=hashlib.sha256(f.read_bytes()).hexdigest())
 dump(p/(k+'.json'),meta)
 print(k,round(old.volume,2),round(m.volume,2),m.bounds,flush=True)
if __name__=='__main__':
 for side in ['left','right']:relieve(side)
