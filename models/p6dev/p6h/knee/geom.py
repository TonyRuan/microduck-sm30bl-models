from pathlib import Path
import sys
D=Path(__file__).resolve().parent;V=D.parents[1]/'vol3';L=V/'limbs'
sys.path.insert(0,str(V))
from place import setup,md,tr,np,Rotation,read,fcl,make,sha,save
def solid(m):
 o=md.Manifold(md.Mesh64(np.asarray(m.vertices,order='C'),np.array(m.faces,dtype=np.uint64,order='C')))
 assert o.status()==md.Error.NoError
 return o
def mesh(o):
 m=o.to_mesh64()
 return tr.Trimesh(m.vert_properties[:,:3],m.tri_verts)
sides=['left','right']
keys=[s+'_'+c for s in sides for c in ('thigh','shin')]
basefiles={k:L/f'cad/{k}.stl' for k in keys}
if __name__=='__main__':
 g=setup(basefiles)
 for side,j,sign in [('left',3,1),('right',13,-1)]:
  i,h=[g.names.index(side+'_'+k)for k in ['thigh','shin']];q=np.zeros(15);q[j]=sign*np.deg2rad(50.);rr,tt=g.fk([q]);print(g.anchors[j],g.axes[j])
  a=[]
  for z in (i,h):
   n,b,v,f=g.raw[z]
   m=tr.Trimesh(v,f)
   print(n,m.bounds, tr.load(basefiles[n]).bounds,rr[0,g.node[z]],tt[0,g.node[z]])
   a.append(solid(m).transform(np.column_stack((rr[0,b],tt[0,b]))))
  overlap=a[0]^a[1]
  print('Overlap',overlap.volume(),overlap.bounding_box())
  print('over in shin',overlap.transform(np.linalg.inv(np.vstack([np.column_stack((rr[0,g.node[h]],tt[0,g.node[h]])),[0,0,0,1]]))[:3]).bounding_box())
