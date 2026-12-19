from pathlib import Path
import numpy as np, manifold3d as md, trimesh as tr, json, hashlib
from scipy.spatial import cKDTree,ConvexHull
from io import BytesIO
D=Path(__file__).resolve().parent
P=D.parents[1];K=P/'P6B_FDM/print';V=P/'P6C/P6/simulation/assets';H=P/'head_review';O=D.parent/'models'
def solid(m):
 o=md.Manifold(md.Mesh64(np.ascontiguousarray(m.vertices,dtype='float64').copy(), np.ascontiguousarray(m.faces,dtype='uint64').copy()))
 assert o.status()==md.Error.NoError
 return o
def mesh(o):
 q=o.to_mesh64()
 return tr.Trimesh(np.asarray(q.vert_properties[:,:3]),np.asarray(q.tri_verts))
def layout(s):
 p=K/f'head_{s}.stl';v=V/p.name
 a=tr.load_mesh(p,process=False);b=tr.load_mesh(v,process=False)
 X,_,err=tr.registration.procrustes(a.vertices,b.vertices,scale=False,reflection=False)
 assert err<1e-8
 return tr.load_mesh(p),X

def guards(s):
 q=json.loads((D/'mounts.json').read_text())[s]
 C,N,U,V=[np.array(q[k]) for k in ['center','normal','u','v']]
 def box(a,b):return md.Manifold.cube(np.subtract(b,a)).translate(a)
 keep={'mount':box([-10,-10,-.1],[10,10,4.0]).transform(np.column_stack([U,V,N,C]))}
 for i,pt in enumerate(q['holes']):keep['m3_'+str(i)]=md.Manifold.cylinder(24,5,5,48).transform(np.column_stack([U,V,N,pt-N]))
 for i,z in enumerate((369.64,392.84)):
  pt=np.array([130,(49.6 if s=='L'else -49.6),z])
  keep['face_'+str(i)]=box(pt-[8,6,6],pt+[1,6,6])
 keep['bill']=box([74,-80,320],[160,80,351])
 keep['seam']=box([-60,-4,320],[160,4,430])
 return keep

