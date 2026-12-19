from pathlib import Path
import sys,json,numpy as np,trimesh as tm,manifold3d as md
D=Path(__file__).resolve().parent;R=D.parents[1];P=R/'p3dev/MicroDuck_SM30BL_P3'
sys.path.insert(0,str(R/'compact_small/frame'))
from voxel import inside_grid
def save(path,x):Path(path).write_text(json.dumps(x,indent=2,ensure_ascii=False,allow_nan=False,default=lambda a:a.tolist())+'\n')
def read(path):return json.loads(Path(path).read_text())
layout=read(R/'compact_small/outputs/frame/placement.json')['links']
keys=['trunk','left_yaw_roll','left_roll_pitch','right_yaw_roll','right_roll_pitch']
def source(k):return P/f'simulation/assets/{k}.stl'
def stock(k):return tm.load(source(k))
def grid(k,dx=1.,mesh=None):
    m=stock(k)
    origin=np.array(layout[k]['ports'][0]['center'])+dx*np.array([.231,.426,.327])
    lo=np.floor((m.bounds[0]-origin)/dx).astype(int)-1
    hi=np.ceil((m.bounds[1]-origin)/dx).astype(int)+1
    edges=[origin[i]+np.arange(lo[i],hi[i]+1)*dx for i in range(3)]
    a=inside_grid(m if mesh is None else mesh,edges)
    return origin+lo*dx,a
def transform(k):
    a=R/'release15/hip/trunk.json' if k=='trunk' else R/'release15/assembly/bridges'/f'{k}.json'
    if a.exists():return np.array(read(a)['local_to_print'])
    return np.array(read(R/'compact_small/outputs/frame/print/orientation.json')[k]['local_to_print'])
def print_tf(k):
 m=stock(k);p=tm.load(P/f'print/{k}.stl')
 a=m.triangles.reshape(-1,3);b=p.triangles.reshape(-1,3)
 u,s,v=np.linalg.svd((a-a.mean(axis=0)).T@(b-b.mean(axis=0)));Q=u@v;v=b.mean(axis=0)-a.mean(axis=0)@Q
 assert np.linalg.det(Q)>.9999 and np.max(abs(a@Q+v-b))<.00001
 t=np.eye(4);t[:3,:3]=Q.T;t[:3,3]=v;return t
def shape(m):
 return md.Manifold(md.Mesh64(np.array(m.vertices,dtype='f8'),np.array(m.faces,dtype='u8')))
def asmesh(s):
 t=s.to_mesh64()
 return tm.Trimesh(vertices=t.vert_properties[:,:3],faces=t.tri_verts)
def pin(radius,h,n,a,b):
 t=tm.geometry.align_vectors([0,0,1],n);t[:3,3]=h+a*n
 return md.Manifold.cylinder(b-a,radius,radius,64).transform(t[:3].tolist())
