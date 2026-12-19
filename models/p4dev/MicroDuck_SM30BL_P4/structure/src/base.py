from pathlib import Path
import sys,json,numpy as np,trimesh as tm,manifold3d as md
D=Path(__file__).resolve().parent
from voxel import inside_grid
def save(path,x):Path(path).write_text(json.dumps(x,indent=2,ensure_ascii=False,allow_nan=False,default=lambda a:a.tolist())+'\n')
def read(path):return json.loads(Path(path).read_text())
layout=read(D/'ports.json')
keys=list(layout)
def source(k):return D/'raw'/f'{k}.stl'
def stock(k):return tm.load(source(k))
def grid(k,dx=1.,mesh=None):
    m=stock(k)
    origin=np.array(layout[k]['ports'][0]['center'])+dx*np.array([.231,.426,.327])
    lo=np.floor((m.bounds[0]-origin)/dx).astype(int)-1
    hi=np.ceil((m.bounds[1]-origin)/dx).astype(int)+1
    edges=[origin[i]+np.arange(lo[i],hi[i]+1)*dx for i in range(3)]
    a=inside_grid(m if mesh is None else mesh,edges)
    return origin+lo*dx,a
def print_tf(k):return np.array(layout[k]['print_tf'])
def shape(m):
 return md.Manifold(md.Mesh64(np.array(m.vertices,dtype='f8'),np.array(m.faces,dtype='u8')))
def asmesh(s):
 t=s.to_mesh64()
 return tm.Trimesh(vertices=t.vert_properties[:,:3],faces=t.tri_verts)
def pin(radius,h,n,a,b):
 t=tm.geometry.align_vectors([0,0,1],n);t[:3,3]=h+a*n
 return md.Manifold.cylinder(b-a,radius,radius,64).transform(t[:3].tolist())
