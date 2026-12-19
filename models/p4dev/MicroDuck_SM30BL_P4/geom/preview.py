"""Whole robot GLB assembled from the FCL geometry at the XML key pose, units metres."""
from cadcheck import *
import trimesh
def build(name):
 xml=D.parent/'simulation'/(name+'.xml')
 g=Guard(xml)
 root=ET.parse(xml)
 q=vec(root.find('.//key').get('qpos'))
 R,T=g.fk(q);world=Rotation.from_quat(np.roll(q[3:7],-1)).as_matrix()
 colors={a.get('name').removeprefix('vis_').replace('__','/'):vec(a.get('rgba','.76 .77 .72 1')) for a in root.findall('.//geom[@class="art"]')}
 scene=trimesh.Scene()
 for n,i,v,f in g.raw:
  loc=((v@R[0,i].T+T[0,i]-g.origin)*.001)@world.T+q[:3]
  mesh=trimesh.Trimesh(loc[:,[0,2,1]]*[1,1,-1],f,process=False)
  col=colors.get(n,np.array([.24,.32,.34,1.]))
  mesh.visual.face_colors=(255.*col).astype(np.uint8);mesh.merge_vertices()
  scene.add_geometry(mesh,node_name=n,geom_name=n)
 path=D.parent/'media'/(name+'.glb')
 scene.export(path);loaded=trimesh.load_scene(path)
 print(path.name,len(loaded.geometry),loaded.extents)
 assert len(loaded.geometry)==g.n
if __name__=='__main__':
 for n in ('balance','trainer'):build(n)
