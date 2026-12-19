from fem import *
root=D.parents[2]; T=P/'topo/strong'; B=T/'P6F_FDM';S=T/'P6F_Sim/P6/simulation/assets'
keys=['rear_tray','trunk','left_yaw_roll','right_yaw_roll','left_roll_pitch','right_roll_pitch']
layout=json.loads((root/'compact_small/outputs/frame/placement.json').read_text())['links']
def orig(k):return tm.load(S/f'{k}.stl')
def ports(k):return layout[k]['ports']
def align(k):
 a=tm.load(B/'print'/f'{k}.stl',process=False)
 b=tm.load(S/f'{k}.stl',process=False)
 T,z,err=tm.registration.procrustes(b.vertices,a.vertices,scale=False,reflection=False)
 assert abs(z-a.vertices).max()<.0001
 return T
def solid(m):return md.Manifold(md.Mesh64(np.ascontiguousarray(m.vertices),np.ascontiguousarray(m.faces,dtype=np.uint64)))
def mesh(o):
 q=o.to_mesh64()
 return tm.Trimesh(q.vert_properties,q.tri_verts)
if __name__=='__main__':
 for k in keys:
  a=orig(k);print(k,a.bounds.round(2).tolist(),a.euler_number,int(a.volume),align(k).round(2).tolist())
  if k!='rear_tray':
   for p in ports(k):
    print(p['joint'],np.array(p['center']).round(1),np.array(p['normal']).round(2))
  for n,v in [('p3',root/'p3dev/MicroDuck_SM30BL_P3/simulation/assets'),('p4',root/'p4dev/structure/final/cad'),('compact',root/'compact_small/outputs/frame/STL')]:
   path=v/f'{k}.stl'
   if path.exists():m=tm.load(path);print(n,m.euler_number,round(m.volume),m.bounds.round(1).tolist())
