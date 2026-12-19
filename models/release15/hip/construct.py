from utils import *
import hashlib
def shape(m):
 return md.Manifold(md.Mesh64(np.asarray(m.vertices,dtype=float),np.asarray(m.faces,dtype=np.uint64)))
def mesh(m):
 q=m.to_mesh64()
 return tm.Trimesh(vertices=q.vert_properties[:,:3],faces=q.tri_verts)
def mirror(m):return m.mirror((0,1,0))
def cuts():
 cyl=md.Manifold.cylinder(6.9,13.32,13.32,112).rotate((0,90,0)).translate((35.8,27.25,141.247952))
 # tapered shoulder to avoid thin edge or notch
 lip=md.Manifold.cylinder(.1,11.8,11.8,112).rotate((0,90,0)).translate((43.8,27.25,141.247952))
 front=md.Manifold.batch_hull([cyl,lip])
 with np.load(R/'fit_42/training/cad_guard/triangles.npz')as arr:
  ip=g.names.index('left_hip_roll/rear_plugs')
  plug=arr[f'v{ip}']
 hull=tm.convex.convex_hull(np.vstack([tm.transform_points(plug,rot(0,y))for y in [-8,-7,-6,-5,-4,-3,-2,-1,0]]))
 pts=np.array(md.Manifold.sphere(1.3,32).to_mesh64().vert_properties)[:,:3]
 rear=md.Manifold.hull_points(np.array(hull.vertices[:,None,:]+pts[None,:,:]).reshape(-1,3))
 return dict(front=front,rear=rear)
def save(p,x):Path(p).write_text(json.dumps(x,indent=2,ensure_ascii=False,allow_nan=False,default=lambda v:v.tolist())+'\n')
def assemble():
 out=shape(stock);removed=[]
 for key,v in cuts().items():
  for i,part in enumerate([v,mirror(v)]):
   diff=out^part
   mx=out-part
   bits=sorted(mx.decompose(),key=lambda a:-a.volume())
   vals=[k.volume()for k in bits[1:]];b=bits[0]
   print(key,i,round(diff.volume(),4),[round(a,6)for a in vals],np.array(diff.bounding_box()).round(2),b.status(),b.genus())
   removed.append(dict(area=key,side=sides[i],volume_mm3=diff.volume(),box_mm=diff.bounding_box(),islands=vals))
   out=b
 t=mesh(out.simplify(0.000035))
 print('new',t.bounds,t.is_volume,t.body_count,t.volume,stock.volume,t.euler_number,stock.euler_number)
 tf=np.array(json.loads((R/'fit_42/revisions/trunk.json').read_text())['local_to_print'])
 for td in ['cad','print']:(D/td).mkdir(exist_ok=True)
 t.export(D/'cad/trunk.stl'); t=tm.load(D/'cad/trunk.stl')
 u=t.copy().apply_transform(tf);tf[:3,3]-=u.bounds[0];u.apply_translation(-u.bounds[0])
 u.export(D/'print/trunk.stl');u=tm.load(D/'print/trunk.stl')
 print('CAD STL',t.is_volume,t.body_count,t.euler_number,t.volume)
 print('print STL',u.is_volume,u.body_count,u.euler_number,u.volume)
 if t.body_count!=1 or not t.is_volume or u.body_count!=1 or not u.is_volume:return None
 t.convex_hull.apply_translation([0.,0.,-180.]).export(D/'cad/col_trunk.stl')
 prop=dict(name='trunk',local_to_print=tf,print_extents_mm=u.extents,stock_volume_mm3=stock.volume,new_volume_mm3=t.volume,cuts=removed,solid_delta_g=(t.volume-stock.volume)*.00127,mass_ratio=t.volume/stock.volume,com_cad_mm=t.center_mass,unit_inertia_m2=t.moment_inertia/t.volume*1e-6,sha256={f:hashlib.sha256((D/f/'trunk.stl').read_bytes()).hexdigest()for f in ['cad','print']})
 save(D/'trunk.json',prop)
 return t
if __name__=='__main__':assemble()
